//! Decision API server binary.
//!
//! Bind address comes from `DECISION_API_ADDR` (default loopback `127.0.0.1:8080`,
//! so the API is not exposed on the LAN unless explicitly configured; to accept the
//! car over WiFi set e.g. `0.0.0.0:8080`). Log filter comes from `RUST_LOG`
//! (default `info`).
//!
//! Optional LLM strategist: started only when `OPENROUTER_API_KEY` is set and
//! not blank (see [`decision_api::strategist`]); `OPENROUTER_MODEL` and
//! `OPENROUTER_BASE_URL` override the model and the API root.
//! `OPENROUTER_STRATEGIST=decisions` selects the opt-in alpha Decisions
//! backend instead of the default chat backend, with
//! `OPENROUTER_DECISIONS_MODEL` for its model. The key is read
//! from the environment only and never logged.
//!
//! Optional car token: when `DECISION_API_TOKEN` is set and not blank,
//! `POST /v1/decide` requires `Authorization: Bearer <token>` (see
//! [`decision_api::AppConfig`]). A token shorter than
//! [`decision_api::MIN_TOKEN_BYTES`] bytes, or not valid UTF-8, refuses to
//! start instead of silently running with a guessable secret or with the
//! check disabled. The token is never logged; only "enabled" or
//! "disabled" is.
//!
//! Optional session log: when `DECISION_API_SESSION_LOG` names a path,
//! every decision is appended to it as one JSON Lines record for offline
//! tuning and replay (`session-replay` binary). Unset or blank disables it
//! (no file created). Fail-open: if the path cannot be opened the server
//! logs an error and runs without recording, because the log is a tuning
//! aid, not part of the safety path.

use std::net::SocketAddr;
use std::sync::Arc;

use decision_api::strategist::{self, StrategistConfig};

/// Default bind address: loopback only, port 8080.
const DEFAULT_ADDR: &str = "127.0.0.1:8080";

/// Environment variable that overrides the bind address.
const ADDR_ENV: &str = "DECISION_API_ADDR";

/// Resolves the bind address from the raw env value.
///
/// `None`, an empty string or a whitespace-only string select [`DEFAULT_ADDR`].
/// Otherwise the trimmed value must parse as `IP:PORT`. The error message names
/// the env var and the offending value so misconfiguration is easy to spot.
fn bind_addr(raw: Option<&str>) -> Result<SocketAddr, String> {
    let value = match raw.map(str::trim) {
        None | Some("") => DEFAULT_ADDR,
        Some(trimmed) => trimmed,
    };
    value
        .parse()
        .map_err(|err| format!("invalid {ADDR_ENV} value {value:?}: {err}"))
}

/// Environment variable holding the optional car token.
const TOKEN_ENV: &str = "DECISION_API_TOKEN";

/// The car token from the raw env value: `None` if unset or blank (spaces
/// around a real token are trimmed). A set but too short token is an error
/// (the server refuses to start): running with a guessable secret would be
/// worse than not running, because it looks protected. A set but
/// non-UTF-8 token is an error too: `env::var` would report it as unset
/// and silently disable the check the operator meant to enable. The error
/// never contains the token itself.
fn token_from_env(raw: Option<std::ffi::OsString>) -> Result<Option<String>, String> {
    let raw = raw
        .map(|t| {
            t.into_string().map_err(|_| {
                format!(
                    "{TOKEN_ENV} is set but not valid UTF-8;                      use a UTF-8 token or unset it"
                )
            })
        })
        .transpose()?;
    let token = raw.map(|t| t.trim().to_owned()).filter(|t| !t.is_empty());
    if token
        .as_ref()
        .is_some_and(|t| t.len() < decision_api::MIN_TOKEN_BYTES)
    {
        return Err(format!(
            "{TOKEN_ENV} is set but shorter than {} bytes; \
             use a longer random token or unset it",
            decision_api::MIN_TOKEN_BYTES
        ));
    }
    Ok(token)
}

/// Opens the session log named by the raw env value. `None` (unset or
/// blank) disables it. A path that cannot be opened is an error log and
/// `None`, not a startup failure: see the module docs (fail-open).
fn session_log_from_env(raw: Option<String>) -> Option<Arc<decision_api::SessionLog>> {
    let path = raw.map(|p| p.trim().to_owned()).filter(|p| !p.is_empty())?;
    match decision_api::SessionLog::open(&path) {
        Ok(log) => {
            tracing::info!(path = %path, "session log enabled");
            Some(Arc::new(log))
        }
        Err(err) => {
            tracing::error!(
                %err,
                path = %path,
                "cannot open session log; continuing without recording"
            );
            None
        }
    }
}

/// Resolves when Ctrl+C is pressed, so `axum::serve` can finish in-flight requests.
///
/// If the signal handler cannot be installed, the server keeps running and this
/// future never resolves; the failure is logged instead of panicking.
async fn shutdown_signal() {
    if let Err(err) = tokio::signal::ctrl_c().await {
        tracing::error!(%err, "failed to install Ctrl+C handler; shutdown by signal disabled");
        std::future::pending::<()>().await;
    }
    tracing::info!("shutdown signal received");
}

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| tracing_subscriber::EnvFilter::new("info")),
        )
        .init();

    let addr = bind_addr(std::env::var(ADDR_ENV).ok().as_deref())?;
    // Validate the token before binding: a too-short token must refuse to
    // start, not start and then fail.
    let token = token_from_env(std::env::var_os(TOKEN_ENV))?;
    let listener = tokio::net::TcpListener::bind(addr).await?;
    let bound = listener.local_addr()?;
    tracing::info!(%bound, "decision-api listening");
    if token.is_some() {
        tracing::info!("car token check enabled ({TOKEN_ENV} set)");
    } else {
        tracing::info!("car token check disabled ({TOKEN_ENV} not set)");
    }
    let session_log = session_log_from_env(std::env::var(decision_api::SESSION_LOG_ENV).ok());
    if session_log.is_none() {
        tracing::info!(
            "session log disabled ({} not set or not openable)",
            decision_api::SESSION_LOG_ENV
        );
    }
    let shutdown_log = session_log.clone();
    let (router, params, telemetry) =
        decision_api::app_with_config(decision_api::AppConfig { token, session_log });
    match StrategistConfig::from_env() {
        Some(cfg) => {
            tracing::info!(
                backend = cfg.backend.as_str(),
                model = %cfg.active_model(),
                period = ?cfg.period,
                "LLM strategist enabled"
            );
            strategist::spawn(cfg, params, telemetry)?;
        }
        None => tracing::info!("LLM strategist disabled ({} not set)", strategist::KEY_ENV),
    }
    axum::serve(listener, router)
        .with_graceful_shutdown(shutdown_signal())
        .await?;
    // Write the records still queued for the session-log thread before exit.
    if let Some(log) = shutdown_log {
        log.flush();
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn default_addr() -> SocketAddr {
        DEFAULT_ADDR
            .parse()
            .expect("DEFAULT_ADDR is a valid address")
    }

    #[test]
    fn missing_env_uses_loopback_default() {
        assert_eq!(bind_addr(None), Ok(default_addr()));
        assert_eq!(bind_addr(None), Ok("127.0.0.1:8080".parse().unwrap()));
    }

    #[test]
    fn empty_or_blank_env_uses_default() {
        assert_eq!(bind_addr(Some("")), Ok(default_addr()));
        assert_eq!(bind_addr(Some("   ")), Ok(default_addr()));
    }

    #[test]
    fn explicit_address_is_used() {
        assert_eq!(
            bind_addr(Some("0.0.0.0:9000")),
            Ok("0.0.0.0:9000".parse().unwrap())
        );
    }

    #[test]
    fn surrounding_whitespace_is_trimmed() {
        assert_eq!(
            bind_addr(Some(" 127.0.0.1:1234 ")),
            Ok("127.0.0.1:1234".parse().unwrap())
        );
    }

    #[test]
    fn garbage_is_rejected_with_env_name_and_value() {
        let err = bind_addr(Some("not-an-addr")).unwrap_err();
        assert!(
            err.contains(ADDR_ENV),
            "error should name the env var: {err}"
        );
        assert!(
            err.contains("not-an-addr"),
            "error should show the value: {err}"
        );
    }

    #[test]
    fn blank_token_disables_the_check() {
        assert_eq!(token_from_env(None), Ok(None));
        assert_eq!(token_from_env(Some(std::ffi::OsString::new())), Ok(None));
        assert_eq!(token_from_env(Some("  \t ".into())), Ok(None));
        assert_eq!(
            token_from_env(Some(" a-long-enough-token ".into())),
            Ok(Some("a-long-enough-token".into()))
        );
    }

    #[test]
    fn short_token_is_rejected_without_leaking_it() {
        let err = token_from_env(Some("abc123".into())).unwrap_err();
        assert!(err.contains(TOKEN_ENV), "{err}");
        assert!(
            !err.contains("abc123"),
            "error must not echo the token: {err}"
        );
        // Exactly at the minimum is accepted.
        let at_min = "x".repeat(decision_api::MIN_TOKEN_BYTES);
        assert_eq!(
            token_from_env(Some(at_min.clone().into())),
            Ok(Some(at_min))
        );
    }

    #[cfg(unix)]
    #[test]
    fn non_utf8_token_is_rejected_not_silently_disabled() {
        use std::os::unix::ffi::OsStringExt;
        // A long-enough but non-UTF-8 value: env::var would call this
        // "unset" and disable auth; it must be a startup error instead,
        // and the error must not echo the bytes.
        let raw = std::ffi::OsString::from_vec(vec![0xff; 32]);
        let err = token_from_env(Some(raw)).unwrap_err();
        assert!(err.contains(TOKEN_ENV), "{err}");
        assert!(err.contains("UTF-8"), "{err}");
    }

    #[test]
    fn blank_session_log_env_disables_the_log() {
        assert!(session_log_from_env(None).is_none());
        assert!(session_log_from_env(Some(String::new())).is_none());
        assert!(session_log_from_env(Some("   ".into())).is_none());
    }

    #[test]
    fn unopenable_session_log_path_is_fail_open() {
        // Parent directory does not exist: no log, but no startup failure.
        let path = std::env::temp_dir()
            .join("circuit-race-no-such-dir-xyz")
            .join("session.jsonl");
        assert!(session_log_from_env(Some(path.display().to_string())).is_none());
    }

    #[test]
    fn missing_port_is_rejected() {
        assert!(bind_addr(Some("127.0.0.1")).is_err());
    }
}
