//! Optional LLM strategist: every [`STRATEGY_PERIOD`] it sends the telemetry
//! window to an OpenRouter chat-completions endpoint and lets the model retune
//! the rule-based policy ([`PolicyParams`]).
//!
//! The strategist never sits on the 20 Hz decision path: handlers only read a
//! copy of the shared parameters. Every proposal is clamped to the policy's
//! safety limits ([`PolicyParams::clamped`]); `lost_line_stop_after` is never
//! changed by the model, and `derivative_gain` only when the model proposes
//! it (an answer without it keeps the current gain). On any failure (HTTP error, timeout, bad JSON,
//! missing fields) the previous parameters stay in force.
//!
//! Secrets: the API key comes only from the environment, is sent only in the
//! `Authorization` header (marked sensitive), and never appears in logs,
//! errors or `Debug` output.

use std::fmt;
use std::time::Duration;

use reqwest::header::{HeaderValue, AUTHORIZATION, CONTENT_TYPE};
use serde::Deserialize;
use serde_json::{json, Value};
use tokio::task::JoinHandle;
use tokio::time::MissedTickBehavior;

use crate::policy::PolicyParams;
use crate::telemetry::TelemetryWindow;
use crate::{SharedParams, SharedTelemetry};

/// Time between two strategist calls.
pub const STRATEGY_PERIOD: Duration = Duration::from_secs(5);
/// Timeout of one OpenRouter request (connect + response).
pub const REQUEST_TIMEOUT: Duration = Duration::from_secs(10);
/// Largest response body accepted from the endpoint. 64 KiB is far above a
/// chat completion carrying a three-field JSON object (well under 4 KiB).
pub const MAX_RESPONSE_BYTES: usize = 64 * 1024;
/// OpenRouter API root used when `OPENROUTER_BASE_URL` is not set.
pub const DEFAULT_BASE_URL: &str = "https://openrouter.ai/api/v1";
/// Perplexity Sonar on OpenRouter (listed on openrouter.ai/perplexity).
pub const DEFAULT_MODEL: &str = "perplexity/sonar";

/// Env var holding the OpenRouter API key; unset or blank disables the strategist.
pub const KEY_ENV: &str = "OPENROUTER_API_KEY";
/// Env var overriding [`DEFAULT_MODEL`].
pub const MODEL_ENV: &str = "OPENROUTER_MODEL";
/// Env var overriding [`DEFAULT_BASE_URL`] (tests point it to a mock).
pub const BASE_URL_ENV: &str = "OPENROUTER_BASE_URL";

/// Instructions for the model. It must answer with the JSON object only.
const SYSTEM_PROMPT: &str = "You tune the driving policy of an autonomous \
miniature line-following race car (Mini 4WD scale, no steering, one motor). \
A fast local rule-based policy runs 20 times per second: speed fast_speed \
while |line_position| <= center_band (line position -1000..=1000, 0 = \
centered), then falling linearly to slow_speed at |line_position| = 1000, \
minus derivative_gain per 1000 position units/s of outward line motion \
(floored at slow_speed), and 0 then STOP when the line is lost. Speeds are \
0..=1000. You receive the telemetry of the last few seconds and the current \
parameters. Goal: lap fast without losing the line. Losing the line or STOP \
commands mean too fast; a centered line and no losses allow more speed. \
Limits (keep in sync with policy::SPEED_LIMIT_MAX and \
policy::DERIVATIVE_GAIN_MAX): speeds 0..=900 with slow_speed <= fast_speed, \
center_band 50..=600, derivative_gain 0..=300. Answer ONLY with a JSON \
object {\"fast_speed\":int,\"slow_speed\":int,\"center_band\":int,\
\"derivative_gain\":int} and nothing else.";

/// Strategist settings. `Debug` redacts the API key.
#[derive(Clone)]
pub struct StrategistConfig {
    /// API root, e.g. `https://openrouter.ai/api/v1` (no trailing slash needed).
    pub base_url: String,
    /// OpenRouter model id.
    pub model: String,
    /// Timeout of one request.
    pub timeout: Duration,
    /// Time between two calls.
    pub period: Duration,
    api_key: String,
}

impl fmt::Debug for StrategistConfig {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("StrategistConfig")
            .field("base_url", &self.base_url)
            .field("model", &self.model)
            .field("timeout", &self.timeout)
            .field("period", &self.period)
            .field("api_key", &"<redacted>")
            .finish()
    }
}

impl StrategistConfig {
    /// Config with the given key and every other setting at its default.
    pub fn new(api_key: impl Into<String>) -> Self {
        Self {
            base_url: DEFAULT_BASE_URL.to_owned(),
            model: DEFAULT_MODEL.to_owned(),
            timeout: REQUEST_TIMEOUT,
            period: STRATEGY_PERIOD,
            api_key: api_key.into(),
        }
    }

    /// Read the config from the environment; `None` if [`KEY_ENV`] is unset
    /// or blank (strategist disabled).
    pub fn from_env() -> Option<Self> {
        let var = |name| std::env::var(name).ok();
        Self::from_vars(var(KEY_ENV), var(MODEL_ENV), var(BASE_URL_ENV))
    }

    /// [`Self::from_env`] on explicit values. Blank optional values select
    /// the defaults.
    pub fn from_vars(
        key: Option<String>,
        model: Option<String>,
        base_url: Option<String>,
    ) -> Option<Self> {
        let non_blank =
            |v: Option<String>| v.map(|s| s.trim().to_owned()).filter(|s| !s.is_empty());
        let mut cfg = Self::new(non_blank(key)?);
        if let Some(model) = non_blank(model) {
            cfg.model = model;
        }
        if let Some(base) = non_blank(base_url) {
            cfg.base_url = base;
        }
        Some(cfg)
    }

    fn completions_url(&self) -> String {
        format!("{}/chat/completions", self.base_url.trim_end_matches('/'))
    }
}

/// Why a strategist call kept the previous parameters. No variant ever
/// contains the API key.
#[derive(Debug)]
pub enum StrategistError {
    /// The key cannot be sent as an HTTP header (non-visible characters).
    InvalidKey,
    /// Connection failure, timeout or unreadable body.
    Transport(reqwest::Error),
    /// Non-success HTTP status.
    Status(u16),
    /// The response or the model's answer is not what we asked for.
    BadResponse(&'static str),
}

impl fmt::Display for StrategistError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidKey => write!(f, "{KEY_ENV} is not a valid header value"),
            Self::Transport(e) if e.is_timeout() => write!(f, "request timed out"),
            Self::Transport(e) => write!(f, "transport error: {e}"),
            Self::Status(code) => write!(f, "HTTP status {code}"),
            Self::BadResponse(why) => write!(f, "bad response: {why}"),
        }
    }
}

impl std::error::Error for StrategistError {}

/// Result of one strategist step.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Outcome {
    /// No RUNNING snapshots in the window: no request was made.
    Skipped,
    /// The model answered; `new` (already clamped) is now in force.
    Updated {
        /// Parameters before the call.
        old: PolicyParams,
        /// Parameters after the call.
        new: PolicyParams,
    },
}

/// The model's proposal. Numbers are read as `f64` so out-of-range or
/// fractional values are clamped instead of rejected.
#[derive(Deserialize)]
struct Proposal {
    fast_speed: f64,
    slow_speed: f64,
    center_band: f64,
    /// Optional for backward compatibility: an answer without it keeps
    /// the current gain instead of failing the whole update.
    #[serde(default)]
    derivative_gain: Option<f64>,
}

/// Build the HTTP client used by [`run_once`].
pub fn client(cfg: &StrategistConfig) -> Result<reqwest::Client, StrategistError> {
    reqwest::Client::builder()
        .timeout(cfg.timeout)
        .build()
        .map_err(StrategistError::Transport)
}

/// One strategist step: ask the model for new parameters for `window` and
/// store them (clamped) in `params`. On error `params` is left unchanged.
pub async fn run_once(
    client: &reqwest::Client,
    cfg: &StrategistConfig,
    params: &SharedParams,
    window: TelemetryWindow,
) -> Result<Outcome, StrategistError> {
    if window.running_snapshots == 0 {
        return Ok(Outcome::Skipped);
    }
    let old = *params.read().unwrap_or_else(|e| e.into_inner());
    let content = ask(client, cfg, &old, &window).await?;
    let new = proposal_to_params(&content, &old)?;
    *params.write().unwrap_or_else(|e| e.into_inner()) = new;
    tracing::info!(?old, ?new, "strategist updated policy params");
    Ok(Outcome::Updated { old, new })
}

/// POST the chat request and return `choices[0].message.content`.
async fn ask(
    client: &reqwest::Client,
    cfg: &StrategistConfig,
    current: &PolicyParams,
    window: &TelemetryWindow,
) -> Result<String, StrategistError> {
    let mut auth = HeaderValue::from_str(&format!("Bearer {}", cfg.api_key))
        .map_err(|_| StrategistError::InvalidKey)?;
    auth.set_sensitive(true);
    let user = json!({
        "telemetry": window,
        "current_params": {
            "fast_speed": current.fast_speed,
            "slow_speed": current.slow_speed,
            "center_band": current.center_band,
            "derivative_gain": current.derivative_gain,
        },
    });
    let body = json!({
        "model": cfg.model,
        "messages": [
            {"role": "system", "content": SYSTEM_PROMPT},
            {"role": "user", "content": user.to_string()},
        ],
    });
    let res = client
        .post(cfg.completions_url())
        .header(AUTHORIZATION, auth)
        .header(CONTENT_TYPE, "application/json")
        .timeout(cfg.timeout)
        .body(body.to_string())
        .send()
        .await
        .map_err(StrategistError::Transport)?;
    if !res.status().is_success() {
        return Err(StrategistError::Status(res.status().as_u16()));
    }
    let bytes = read_capped(res).await?;
    let reply: Value = serde_json::from_slice(&bytes)
        .map_err(|_| StrategistError::BadResponse("response is not JSON"))?;
    reply["choices"][0]["message"]["content"]
        .as_str()
        .map(str::to_owned)
        .ok_or(StrategistError::BadResponse(
            "no choices[0].message.content",
        ))
}

/// Read the response body, refusing more than [`MAX_RESPONSE_BYTES`] so a
/// misbehaving endpoint cannot make this process buffer an unbounded body.
async fn read_capped(mut res: reqwest::Response) -> Result<Vec<u8>, StrategistError> {
    const TOO_LARGE: StrategistError = StrategistError::BadResponse("response too large");
    if res
        .content_length()
        .is_some_and(|n| n > MAX_RESPONSE_BYTES as u64)
    {
        return Err(TOO_LARGE);
    }
    let mut body = Vec::new();
    while let Some(chunk) = res.chunk().await.map_err(StrategistError::Transport)? {
        if body.len() + chunk.len() > MAX_RESPONSE_BYTES {
            return Err(TOO_LARGE);
        }
        body.extend_from_slice(&chunk);
    }
    Ok(body)
}

/// Parse the model's answer into clamped parameters, keeping
/// `lost_line_stop_after` from `current`, and `derivative_gain` too when
/// the answer does not propose one.
fn proposal_to_params(
    content: &str,
    current: &PolicyParams,
) -> Result<PolicyParams, StrategistError> {
    let object =
        first_json_object(content).ok_or(StrategistError::BadResponse("no JSON object"))?;
    let p: Proposal = serde_json::from_str(object)
        .map_err(|_| StrategistError::BadResponse("missing or non-numeric fields"))?;
    // `as` from f64 saturates at the integer bounds; clamped() does the rest.
    Ok(PolicyParams {
        fast_speed: p.fast_speed.round().max(0.0) as u16,
        slow_speed: p.slow_speed.round().max(0.0) as u16,
        center_band: p.center_band.round() as i16,
        lost_line_stop_after: current.lost_line_stop_after,
        derivative_gain: p
            .derivative_gain
            .map_or(current.derivative_gain, |g| g.round().max(0.0) as u16),
    }
    .clamped())
}

/// The first balanced `{...}` in `text` (string-aware), so an answer wrapped
/// in prose or code fences still parses.
fn first_json_object(text: &str) -> Option<&str> {
    let start = text.find('{')?;
    let (mut depth, mut in_string, mut escaped) = (0u32, false, false);
    for (i, c) in text[start..].char_indices() {
        if in_string {
            match c {
                _ if escaped => escaped = false,
                '\\' => escaped = true,
                '"' => in_string = false,
                _ => {}
            }
            continue;
        }
        match c {
            '"' => in_string = true,
            '{' => depth += 1,
            '}' => {
                depth -= 1;
                if depth == 0 {
                    return Some(&text[start..=start + i]);
                }
            }
            _ => {}
        }
    }
    None
}

/// Start the strategist loop. The first call happens one period after start.
pub fn spawn(
    cfg: StrategistConfig,
    params: SharedParams,
    telemetry: SharedTelemetry,
) -> Result<JoinHandle<()>, StrategistError> {
    let client = client(&cfg)?;
    Ok(tokio::spawn(async move {
        let mut ticker = tokio::time::interval(cfg.period);
        ticker.set_missed_tick_behavior(MissedTickBehavior::Delay);
        ticker.tick().await; // the first tick is immediate
        loop {
            ticker.tick().await;
            let window = telemetry.lock().unwrap_or_else(|e| e.into_inner()).take();
            match run_once(&client, &cfg, &params, window).await {
                Ok(Outcome::Skipped) => {
                    tracing::debug!("strategist: no RUNNING snapshots, call skipped");
                }
                Ok(Outcome::Updated { .. }) => {}
                Err(err) => {
                    tracing::warn!(%err, "strategist call failed; keeping previous params");
                }
            }
        }
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn extracts_object_from_prose_and_fences() {
        let text = "Sure!\n```json\n{\"a\": {\"b\": \"}\"}, \"c\": 1}\n```\nbye {x}";
        assert_eq!(
            first_json_object(text),
            Some("{\"a\": {\"b\": \"}\"}, \"c\": 1}")
        );
        assert_eq!(first_json_object("no object"), None);
        assert_eq!(first_json_object("{\"open\": 1"), None);
    }

    #[test]
    fn proposal_is_clamped_and_keeps_stop_threshold() {
        let current = PolicyParams {
            lost_line_stop_after: 4,
            ..PolicyParams::default()
        };
        let p = proposal_to_params(
            r#"{"fast_speed": 5000, "slow_speed": -20, "center_band": 900.6, "derivative_gain": 9999}"#,
            &current,
        )
        .unwrap();
        assert_eq!(
            p,
            PolicyParams {
                fast_speed: 900,
                slow_speed: 0,
                center_band: 600,
                lost_line_stop_after: 4,
                derivative_gain: crate::policy::DERIVATIVE_GAIN_MAX,
            }
        );
        // An answer without derivative_gain keeps the current gain.
        let p = proposal_to_params(
            r#"{"fast_speed": 700, "slow_speed": 350, "center_band": 200}"#,
            &current,
        )
        .unwrap();
        assert_eq!(p.derivative_gain, current.derivative_gain);
    }

    #[test]
    fn missing_field_is_an_error() {
        let err = proposal_to_params(r#"{"fast_speed": 700}"#, &PolicyParams::default());
        assert!(matches!(err, Err(StrategistError::BadResponse(_))));
    }

    #[test]
    fn config_from_vars_needs_a_key_and_trims() {
        assert!(StrategistConfig::from_vars(None, None, None).is_none());
        assert!(StrategistConfig::from_vars(Some("  ".into()), None, None).is_none());
        let cfg = StrategistConfig::from_vars(Some(" k ".into()), Some("".into()), None).unwrap();
        assert_eq!(cfg.model, DEFAULT_MODEL);
        assert_eq!(cfg.base_url, DEFAULT_BASE_URL);
        assert_eq!(cfg.api_key, "k");
        let cfg = StrategistConfig::from_vars(
            Some("k".into()),
            Some("m/x".into()),
            Some("http://h/".into()),
        )
        .unwrap();
        assert_eq!(cfg.model, "m/x");
        assert_eq!(cfg.completions_url(), "http://h/chat/completions");
    }

    #[test]
    fn debug_redacts_key() {
        let cfg = StrategistConfig::new("sk-or-SECRET-123");
        let dbg = format!("{cfg:?}");
        assert!(!dbg.contains("SECRET"), "{dbg}");
        assert!(dbg.contains("<redacted>"));
    }
}
