//! Decision API: receives a [`CarState`] and returns a [`Command`].
//!
//! Routes:
//! - `POST /v1/decide`: body `CarState` JSON, response `Command` JSON.
//! - `GET /health`: liveness probe, returns `{"status":"ok",...}` JSON.
//!
//! Optional car token: when the router is built with a token
//! ([`AppConfig::token`], from `DECISION_API_TOKEN` in the binary), every
//! `POST /v1/decide` must carry `Authorization: Bearer <token>`; otherwise
//! the answer is `401` before the body is even parsed. The comparison is
//! constant-time and the token is never logged. `/health` stays open. It is
//! one shared secret for all cars, sent in plain HTTP: it keeps casual LAN
//! devices out, but it does not authenticate the API to the car and does not
//! resist sniffing or a man-in-the-middle on the same network. The binary
//! refuses to start with a token shorter than [`MIN_TOKEN_BYTES`].
//!
//! Status codes:
//! - `200`: decision returned.
//! - `401`: a token is configured and the `Authorization` header is missing
//!   or wrong.
//! - `400`: `version` differs from [`PROTOCOL_VERSION`] (plain-text body), or
//!   a JSON syntax error reported by axum's `Json` extractor.
//! - `404`: unknown path.
//! - `405`: wrong HTTP method for a known path.
//! - `413`: request body larger than [`MAX_BODY_BYTES`].
//! - `415`: missing or non-JSON `content-type`.
//! - `422`: valid JSON that does not match the `CarState` shape, or a field
//!   out of range or incoherent with the others (`sensor_count` >
//!   `MAX_SENSORS`, `line_position` outside -1000..=1000, `speed` > 1000,
//!   a calibrated/line-seen state without sensors, non-zero sensors past
//!   `sensor_count`, or a line position that disagrees with the sensor
//!   readings around the core's line-detect threshold).
//!
//! Version rule: the car and the API must speak the same protocol version.
//! A request whose `version` is not exactly [`PROTOCOL_VERSION`] is rejected
//! rather than guessed at, so a firmware/API mismatch is loud, not silent.
//! A mismatch is logged as a warning at most once per minute (others at
//! debug level), so cars sending 20 requests per second do not flood the log.
//!
//! Line-lost streak: the router keeps one counter of consecutive RUNNING
//! snapshots without the line per `car_id` (protocol v2), reset when the line
//! is seen or the car is not RUNNING. See [`policy::LOST_LINE_STOP_AFTER`].
//! The same per-car entry remembers the last seen line position (and its
//! car uptime) so the policy can penalize fast outward motion; that history
//! is dropped on line loss, reboot and non-RUNNING snapshots, and retries
//! never advance it. See [`policy::outward_rate_per_sec`].
//!
//! Policy parameters live in a shared [`SharedParams`] (defaults unless the
//! optional [`strategist`] changes them) and every decision is recorded in a
//! shared [`SharedTelemetry`] window. Handlers copy the parameters out and
//! release the lock at once, so the 20 Hz path never waits on the strategist.
//!
//! Optional session log: when [`AppConfig::session_log`] is set (from
//! `DECISION_API_SESSION_LOG` in the binary), every decision is also
//! appended as one JSON Lines record for offline tuning and replay
//! ([`session_log`]). It is fail-open and never records the token.

use std::collections::HashMap;
use std::sync::{Arc, Mutex, RwLock};
use std::time::{Duration, Instant};

use axum::{
    extract::{DefaultBodyLimit, Request, State},
    http::{header::AUTHORIZATION, StatusCode},
    middleware::{self, Next},
    response::{IntoResponse, Response},
    routing::get,
    routing::post,
    Json, Router,
};
use circuit_race_core::line::{LINE_DETECT_THRESHOLD, NORMALIZED_MAX, POSITION_MAX, POSITION_MIN};
use circuit_race_core::motor::SPEED_MAX;
use circuit_race_core::protocol::{
    CarState, Command, RunState, MAX_SENSORS, MAX_STATE_JSON_LEN, PROTOCOL_VERSION,
};

pub mod policy;
pub mod session_log;
pub mod strategist;
pub mod telemetry;

use policy::PolicyParams;
use telemetry::Telemetry;

pub use session_log::{SessionLog, SESSION_LOG_ENV};

/// Policy parameters shared between the router and the strategist.
pub type SharedParams = Arc<RwLock<PolicyParams>>;
/// Telemetry window shared between the router and the strategist.
pub type SharedTelemetry = Arc<Mutex<Telemetry>>;

/// Maximum accepted request body, in bytes. The car never sends more than
/// `MAX_STATE_JSON_LEN` (384) bytes; 1024 leaves headroom for formatting
/// differences while still rejecting abusive payloads.
const MAX_BODY_BYTES: usize = 1024;

// Compile-time guard: the largest state the car can send must always fit.
const _: () = assert!(MAX_STATE_JSON_LEN <= MAX_BODY_BYTES);

/// Minimum accepted length of the car token, in bytes. Enforced by the
/// binary at startup (a shorter `DECISION_API_TOKEN` refuses to start, so a
/// guessable secret is never silently in force); the router itself accepts
/// whatever [`AppConfig::token`] it is given, for tests.
pub const MIN_TOKEN_BYTES: usize = 16;

/// Minimum time between two repeated warnings of the same kind (others go
/// to debug), so a car at 20 requests per second cannot flood the log.
const WARN_INTERVAL: Duration = Duration::from_secs(60);

/// When the last version-mismatch / unauthorized warning was logged.
static LAST_VERSION_WARN: Mutex<Option<Instant>> = Mutex::new(None);
static LAST_UNAUTHORIZED_WARN: Mutex<Option<Instant>> = Mutex::new(None);

/// `true` if a warning tracked by `last` may be logged now (rate limit).
fn warn_due(last: &Mutex<Option<Instant>>) -> bool {
    let mut last = last.lock().unwrap_or_else(|e| e.into_inner());
    let now = Instant::now();
    if last.is_some_and(|t| now.duration_since(t) < WARN_INTERVAL) {
        return false;
    }
    *last = Some(now);
    true
}

/// Per-car tracking: the line-lost streak, the seq and uptime of the last
/// accepted snapshot, when it arrived, and the last seen line position
/// with its car uptime (the derivative history; `None` after line loss,
/// reboot or a non-RUNNING snapshot) plus the outward rate computed for
/// the last accepted snapshot, so a retry gets the same command.
#[derive(Debug)]
struct LostStreak {
    count: u16,
    last_seq: Option<u32>,
    last_uptime_ms: Option<u32>,
    updated: Instant,
    last_line_position: Option<i16>,
    last_line_uptime_ms: Option<u32>,
    last_outward_rate: u32,
}

impl LostStreak {
    fn new(now: Instant) -> Self {
        Self {
            count: 0,
            last_seq: None,
            last_uptime_ms: None,
            updated: now,
            last_line_position: None,
            last_line_uptime_ms: None,
            last_outward_rate: 0,
        }
    }
}

/// What one snapshot contributed: the streak and outward rate to decide
/// with. Retries and late snapshots repeat the previous values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct SnapshotUpdate {
    lost_streak: u16,
    outward_rate_per_sec: u32,
}

/// An older non-RUNNING snapshot arriving this long after the last accepted
/// one means the car rebooted (seq restarts at 0); a boot plus the IR sweep
/// takes well over a second. Within it, it is a late retry and is ignored.
const REBOOT_GAP: Duration = Duration::from_secs(1);

/// A non-RUNNING snapshot with a seq below this, while the last accepted seq
/// is at least this much higher, is a rebooted car (seq restarts at 0 at
/// boot; 100 snapshots = 5 s) even if it comes back within [`REBOOT_GAP`].
const REBOOT_SEQ_WINDOW: u32 = 100;

/// Minimum silence before a restarted seq counts as a reboot. A racing car
/// updates every 50 ms, so a late retry arrives with a recent `updated`; a
/// reboot (panic or hardware watchdog) leaves at least ~300 ms of silence.
const REBOOT_MIN_SILENCE: Duration = Duration::from_millis(200);

/// Line-lost streaks per `car_id`.
type Streaks = HashMap<u32, LostStreak>;

/// Bound on tracked clients: a LAN with a few cars never gets near it. Past
/// it a new client evicts only an entry not updated for [`REBOOT_GAP`] (a
/// client that went away), the stalest first. An entry updated recently is
/// never evicted, streak or not: an active car between line losses has
/// `count == 0` and evicting it would silently reset its tracking. If
/// nothing is evictable the new client is served fail-safe (STOP as soon
/// as the line is lost).
const MAX_TRACKED_CLIENTS: usize = 64;

/// State shared by the request handlers of one router.
#[derive(Clone)]
struct AppState {
    streaks: Arc<Mutex<Streaks>>,
    params: SharedParams,
    telemetry: SharedTelemetry,
    session_log: Option<Arc<SessionLog>>,
}

/// Router options.
#[derive(Clone, Default)]
pub struct AppConfig {
    /// Car token: when `Some`, `POST /v1/decide` requires
    /// `Authorization: Bearer <token>` and answers `401` otherwise. One
    /// shared secret for all cars; use at least [`MIN_TOKEN_BYTES`] bytes
    /// (the binary enforces this for `DECISION_API_TOKEN`).
    pub token: Option<String>,
    /// Session log: when `Some`, every decision is appended to it as one
    /// JSON Lines record (fail-open, token never recorded). `None` (the
    /// default) creates no file and changes nothing.
    pub session_log: Option<Arc<SessionLog>>,
}

impl std::fmt::Debug for AppConfig {
    /// Never prints the token itself.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("AppConfig")
            .field("token", &self.token.as_ref().map(|_| "<redacted>"))
            .field(
                "session_log",
                &self
                    .session_log
                    .as_ref()
                    .and_then(|log| log.path().map(|p| p.display().to_string())),
            )
            .finish()
    }
}

/// Build the HTTP router with default policy parameters and no token check.
/// Each router has its own line-lost streak counters, parameters and
/// telemetry.
pub fn app() -> Router {
    app_with_handles().0
}

/// Like [`app`], but also return the shared parameters and telemetry so a
/// strategist can read the telemetry and update the parameters.
pub fn app_with_handles() -> (Router, SharedParams, SharedTelemetry) {
    app_with_config(AppConfig::default())
}

/// Like [`app_with_handles`], with explicit [`AppConfig`] (e.g. a token).
pub fn app_with_config(config: AppConfig) -> (Router, SharedParams, SharedTelemetry) {
    let params: SharedParams = Arc::new(RwLock::new(PolicyParams::default()));
    let telemetry: SharedTelemetry = Arc::new(Mutex::new(Telemetry::default()));
    let state = AppState {
        streaks: Arc::new(Mutex::new(Streaks::new())),
        params: Arc::clone(&params),
        telemetry: Arc::clone(&telemetry),
        session_log: config.session_log,
    };
    let mut decide_route = post(decide);
    if let Some(token) = config.token {
        // route_layer: runs only for a matched route and method, before the
        // body extractors, so a request without the token never reaches the
        // JSON parser (401, not 400/415/422).
        let expected: Arc<[u8]> = Arc::from(token.into_bytes());
        decide_route =
            decide_route.route_layer(middleware::from_fn_with_state(expected, require_token));
    }
    let router = Router::new()
        .route("/health", get(health))
        .route("/v1/decide", decide_route)
        .layer(DefaultBodyLimit::max(MAX_BODY_BYTES))
        .with_state(state);
    (router, params, telemetry)
}

/// Reject a request whose `Authorization` header is not `Bearer <expected>`.
async fn require_token(
    State(expected): State<Arc<[u8]>>,
    request: Request,
    next: Next,
) -> Response {
    let presented = request
        .headers()
        .get(AUTHORIZATION)
        .and_then(|v| v.as_bytes().strip_prefix(b"Bearer "));
    match presented {
        Some(token) if constant_time_eq(token, &expected) => next.run(request).await,
        _ => {
            // Never log the presented or expected token. Rate-limited: a
            // misconfigured car retries at 20 Hz, a guessing attacker much
            // faster; either way one warning per minute leaves a trace.
            if warn_due(&LAST_UNAUTHORIZED_WARN) {
                tracing::warn!(
                    "rejected POST /v1/decide: missing or invalid car token \
                     (repeats within 60 s logged at debug)"
                );
            } else {
                tracing::debug!("rejected POST /v1/decide: missing or invalid car token");
            }
            (StatusCode::UNAUTHORIZED, "missing or invalid token").into_response()
        }
    }
}

/// Compare `presented` with `expected` in a time that depends only on the
/// length of `expected` (not on where the first difference is).
fn constant_time_eq(presented: &[u8], expected: &[u8]) -> bool {
    let mut diff = presented.len() ^ expected.len();
    for (i, &e) in expected.iter().enumerate() {
        let p = presented.get(i).copied().unwrap_or(0);
        diff |= usize::from(p ^ e);
    }
    std::hint::black_box(diff) == 0
}

/// `true` if every field is inside the range the car can produce and the
/// fields agree with each other the way the core produces them:
///
/// - a stop reason only while stopped;
/// - while uncalibrated, no line and no sensor data (the core zeroes both;
///   `sensor_count` may still report the fitted array, or 0 for a car
///   configured without sensors, which the core now refuses to START);
/// - calibrated or line-seen requires at least one sensor;
/// - entries at index `>= sensor_count` are 0 (protocol);
/// - the line is seen exactly when some active sensor reaches
///   [`LINE_DETECT_THRESHOLD`]: the core's `line_position` returns `Some`
///   iff that holds, so a calibrated snapshot claiming one without the
///   other cannot come from the firmware.
fn in_range(state: &CarState) -> bool {
    let count = usize::from(state.sensor_count);
    if count > MAX_SENSORS
        || state
            .line_position
            .is_some_and(|p| !(POSITION_MIN..=POSITION_MAX).contains(&p))
        || state.speed > SPEED_MAX
        || state.sensors.iter().any(|&v| v > NORMALIZED_MAX)
        || (state.stop_reason.is_some() && state.state != RunState::Stopped)
        || state.sensors[count..].iter().any(|&v| v != 0)
    {
        return false;
    }
    if !state.calibrated {
        return state.line_position.is_none() && state.sensors == [0; MAX_SENSORS];
    }
    if count == 0 {
        return false;
    }
    let max_active = state.sensors[..count].iter().copied().max().unwrap_or(0);
    (max_active >= LINE_DETECT_THRESHOLD) == state.line_position.is_some()
}

/// Evict the stalest entry not updated for at least [`REBOOT_GAP`], if any.
/// Recently updated entries are never evicted (see [`MAX_TRACKED_CLIENTS`]).
/// Returns `true` if an entry was removed.
fn evict_stale(streaks: &mut Streaks, now: Instant) -> bool {
    let evictable = streaks
        .iter()
        .filter(|(_, s)| now.saturating_duration_since(s.updated) >= REBOOT_GAP)
        .min_by_key(|(_, s)| s.updated)
        .map(|(k, _)| *k);
    match evictable {
        Some(key) => {
            streaks.remove(&key);
            true
        }
        None => false,
    }
}

/// Apply one snapshot, received at `now`, to `lost` and return the streak
/// and outward line rate to decide with.
///
/// Only snapshots newer than the last accepted one count (serial arithmetic,
/// as on the car): retries and late out-of-order snapshots leave the streak
/// and the derivative history unchanged and repeat the previous rate, so a
/// retry is answered with the same command. A newer RUNNING snapshot
/// without the line adds one to the streak, any other newer snapshot resets
/// it. Exception: a rebooted car resets the streak, the seq baseline and
/// the derivative history even when first seen already RUNNING again (its
/// seq restarted far below the last accepted one, so without this the
/// streak would stay frozen until the new seq caught up). A non-RUNNING
/// snapshot counts as a reboot after [`REBOOT_GAP`] of silence, with a seq
/// that has clearly restarted (see [`REBOOT_SEQ_WINDOW`]), or with the
/// uptime back by [`REBOOT_GAP`]. A RUNNING snapshot needs combined
/// evidence, so a late retry is not mistaken for one: at least
/// [`REBOOT_MIN_SILENCE`] since the last accepted snapshot (a car still
/// sending updates every 50 ms, so a retry arrives with a recent baseline)
/// and either the uptime back by [`REBOOT_GAP`] or a clearly restarted
/// seq.
///
/// The outward rate compares the seen position with the previous accepted
/// RUNNING one over the car-uptime gap between them (the car's own clock,
/// so network jitter does not distort it; dropped snapshots simply make a
/// longer, averaged gap). It is 0 for the first seen position, after line
/// loss or a non-RUNNING snapshot, and when the gap is stale (see
/// [`policy::DERIVATIVE_MAX_GAP_MS`], which also covers an uptime that went
/// backwards without a detected reboot).
fn update_streak(lost: &mut LostStreak, state: &CarState, now: Instant) -> SnapshotUpdate {
    let newer = lost
        .last_seq
        .is_none_or(|last| (1..=u32::MAX / 2).contains(&state.seq.wrapping_sub(last)));
    let silence = now.saturating_duration_since(lost.updated);
    let restarted_seq = silence >= REBOOT_MIN_SILENCE
        && lost.last_seq.is_some_and(|last| {
            state.seq < REBOOT_SEQ_WINDOW && last >= state.seq.saturating_add(REBOOT_SEQ_WINDOW)
        });
    // Protocol v2: the car's uptime going back by more than REBOOT_GAP means
    // it rebooted (a late retry is older by a few cycles at most). The seq and
    // silence rules stay as a fallback.
    let uptime_went_back = lost.last_uptime_ms.is_some_and(|last| {
        u64::from(last) >= u64::from(state.uptime_ms) + REBOOT_GAP.as_millis() as u64
    });
    let rebooted = if state.state == RunState::Running {
        silence >= REBOOT_MIN_SILENCE && (uptime_went_back || restarted_seq)
    } else {
        uptime_went_back || restarted_seq || silence >= REBOOT_GAP
    };
    if !newer && !rebooted {
        return SnapshotUpdate {
            lost_streak: lost.count,
            outward_rate_per_sec: lost.last_outward_rate,
        };
    }
    if rebooted {
        // The streak of the previous boot must not carry over, even when
        // the rebooted car is first seen RUNNING without the line.
        lost.count = 0;
    }
    lost.count = if state.state == RunState::Running && state.line_position.is_none() {
        lost.count.saturating_add(1)
    } else {
        0
    };
    // Derivative history: only a calibrated RUNNING snapshot with the line
    // seen extends it; anything else (line lost, idle/stopped, reboot,
    // uncalibrated) clears it, so reappearing positions start fresh.
    let seen = if state.state == RunState::Running && state.calibrated {
        state.line_position
    } else {
        None
    };
    lost.last_outward_rate = match (seen, lost.last_line_position, lost.last_line_uptime_ms) {
        (Some(position), Some(previous), Some(previous_uptime_ms)) if !rebooted => {
            policy::outward_rate_per_sec(
                previous,
                position,
                state.uptime_ms.wrapping_sub(previous_uptime_ms),
            )
        }
        _ => 0,
    };
    lost.last_line_position = seen;
    lost.last_line_uptime_ms = seen.map(|_| state.uptime_ms);
    lost.last_seq = Some(state.seq);
    lost.last_uptime_ms = Some(state.uptime_ms);
    lost.updated = now;
    SnapshotUpdate {
        lost_streak: lost.count,
        outward_rate_per_sec: lost.last_outward_rate,
    }
}

/// Liveness probe. Also reports the session-log records not written so far
/// (0 when the log is off), so silent log loss shows up in monitoring.
async fn health(State(app): State<AppState>) -> Json<serde_json::Value> {
    let session_log_dropped = app
        .session_log
        .as_ref()
        .map_or(0, |log| log.dropped_records());
    Json(serde_json::json!({
        "status": "ok",
        "session_log_dropped": session_log_dropped,
    }))
}

async fn decide(
    State(app): State<AppState>,
    Json(state): Json<CarState>,
) -> Result<Json<Command>, (StatusCode, &'static str)> {
    if state.version != PROTOCOL_VERSION {
        if warn_due(&LAST_VERSION_WARN) {
            tracing::warn!(
                version = state.version,
                expected = PROTOCOL_VERSION,
                "unsupported protocol version (repeats within 60 s logged at debug)"
            );
        } else {
            tracing::debug!(version = state.version, "unsupported protocol version");
        }
        return Err((StatusCode::BAD_REQUEST, "unsupported protocol version"));
    }
    if !in_range(&state) {
        return Err((StatusCode::UNPROCESSABLE_ENTITY, "field out of range"));
    }
    // Copy the parameters out; the guard is dropped at the end of the line.
    // Clamped on the way out as well as on the way in (the strategist), so
    // no writer of the shared params can put an out-of-limits speed in
    // force, even by mistake.
    let params = (*app.params.read().unwrap_or_else(|e| e.into_inner())).clamped();
    let update = {
        let client = state.car_id;
        // A poisoned lock only means another request panicked; the counters
        // are still plain numbers, so keep using them.
        let mut streaks = app.streaks.lock().unwrap_or_else(|e| e.into_inner());
        let now = Instant::now();
        if streaks.len() >= MAX_TRACKED_CLIENTS && !streaks.contains_key(&client) {
            evict_stale(&mut streaks, now);
        }
        if streaks.len() < MAX_TRACKED_CLIENTS || streaks.contains_key(&client) {
            let lost = streaks
                .entry(client)
                .or_insert_with(|| LostStreak::new(now));
            update_streak(lost, &state, now)
        } else if state.state == RunState::Running && state.line_position.is_none() {
            // Untracked (table full of racing cars): fail safe, stop at once
            // whatever the current threshold, and no derivative history.
            SnapshotUpdate {
                lost_streak: u16::MAX,
                outward_rate_per_sec: 0,
            }
        } else {
            SnapshotUpdate {
                lost_streak: 0,
                outward_rate_per_sec: 0,
            }
        }
    };
    let streak = update.lost_streak;
    let cmd =
        policy::decide_with_outward_rate(&state, streak, &params, update.outward_rate_per_sec);
    app.telemetry
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .record(&state, &cmd);
    if let Some(log) = &app.session_log {
        // Fail-open: a log error never changes the answer (see session_log).
        log.record(&state, &cmd, &params, streak);
    }
    tracing::debug!(
        seq = state.seq,
        line_position = ?state.line_position,
        speed = cmd.speed,
        "decision"
    );
    Ok(Json(cmd))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn running(seq: u32) -> CarState {
        CarState {
            seq,
            line_position: None,
            state: RunState::Running,
            ..CarState::default()
        }
    }

    fn idle(seq: u32) -> CarState {
        CarState {
            seq,
            ..CarState::default()
        }
    }

    /// RUNNING snapshot with the line seen at `position`, car uptime
    /// advancing one nominal cycle per seq.
    fn seen(seq: u32, position: i16) -> CarState {
        CarState {
            seq,
            uptime_ms: seq * 50,
            line_position: Some(position),
            state: RunState::Running,
            calibrated: true,
            ..CarState::default()
        }
    }

    #[test]
    fn constant_time_eq_matches_only_equal_slices() {
        assert!(constant_time_eq(b"abc", b"abc"));
        assert!(!constant_time_eq(b"abd", b"abc"));
        assert!(!constant_time_eq(b"ab", b"abc"));
        assert!(!constant_time_eq(b"abcd", b"abc"));
        assert!(!constant_time_eq(b"", b"abc"));
        assert!(constant_time_eq(b"", b""));
    }

    #[test]
    fn app_config_debug_redacts_token() {
        let cfg = AppConfig {
            token: Some("s3cret-value".into()),
            ..AppConfig::default()
        };
        let shown = format!("{cfg:?}");
        assert!(!shown.contains("s3cret"), "{shown}");
    }

    #[test]
    fn late_older_snapshot_does_not_advance_streak() {
        let t = Instant::now();
        let mut lost = LostStreak::new(t);
        assert_eq!(update_streak(&mut lost, &running(10), t).lost_streak, 1);
        assert_eq!(update_streak(&mut lost, &running(11), t).lost_streak, 2);
        assert_eq!(update_streak(&mut lost, &running(10), t).lost_streak, 2);
        assert_eq!(update_streak(&mut lost, &running(12), t).lost_streak, 3);
    }

    #[test]
    fn late_idle_retry_does_not_reset_running_streak() {
        let t = Instant::now();
        let mut lost = LostStreak::new(t);
        update_streak(&mut lost, &idle(9), t);
        update_streak(&mut lost, &running(10), t);
        update_streak(&mut lost, &running(11), t);
        let soon = t + Duration::from_millis(100);
        assert_eq!(update_streak(&mut lost, &idle(9), soon).lost_streak, 2);
        assert_eq!(update_streak(&mut lost, &running(12), soon).lost_streak, 3);
    }

    #[test]
    fn quick_reboot_is_detected_by_restarted_seq() {
        let t = Instant::now();
        let mut lost = LostStreak::new(t);
        update_streak(&mut lost, &running(5000), t);
        let soon = t + Duration::from_millis(300);
        assert_eq!(update_streak(&mut lost, &idle(0), soon).lost_streak, 0);
        assert_eq!(update_streak(&mut lost, &running(1), soon).lost_streak, 1);
    }

    #[test]
    fn uptime_going_back_is_a_reboot_even_with_quick_restart() {
        let t = Instant::now();
        let mut lost = LostStreak::new(t);
        let before = CarState {
            uptime_ms: 7_500,
            ..running(150)
        };
        assert_eq!(update_streak(&mut lost, &before, t).lost_streak, 1);
        // 150 ms later, seq 120 (older, not < 100): only the uptime tells.
        let after = CarState {
            uptime_ms: 100,
            ..idle(120)
        };
        let soon = t + Duration::from_millis(150);
        assert_eq!(update_streak(&mut lost, &after, soon).lost_streak, 0);
        assert_eq!(lost.last_seq, Some(120));
    }

    #[test]
    fn very_late_early_idle_retry_is_not_a_reboot() {
        let t = Instant::now();
        let mut lost = LostStreak::new(t);
        update_streak(&mut lost, &running(199), t);
        update_streak(&mut lost, &running(200), t);
        let soon = t + Duration::from_millis(50);
        assert_eq!(update_streak(&mut lost, &idle(50), soon).lost_streak, 2);
    }

    #[test]
    fn idle_snapshot_resets_seq_baseline_after_reboot() {
        let t = Instant::now();
        let mut lost = LostStreak::new(t);
        update_streak(&mut lost, &running(500), t);
        let later = t + REBOOT_GAP;
        assert_eq!(update_streak(&mut lost, &idle(0), later).lost_streak, 0);
        assert_eq!(update_streak(&mut lost, &running(1), later).lost_streak, 1);
    }

    #[test]
    fn outward_rate_tracks_seen_positions_per_snapshot() {
        let t = Instant::now();
        let mut lost = LostStreak::new(t);
        // First seen position: no history, no penalty.
        assert_eq!(
            update_streak(&mut lost, &seen(0, 250), t).outward_rate_per_sec,
            0
        );
        // 250 -> 500 in one cycle: fast outward motion.
        assert_eq!(
            update_streak(&mut lost, &seen(1, 500), t).outward_rate_per_sec,
            5000
        );
        // Returning toward the center: never penalized.
        assert_eq!(
            update_streak(&mut lost, &seen(2, 250), t).outward_rate_per_sec,
            0
        );
        // A retry repeats the previous rate instead of recomputing it.
        let outward = update_streak(&mut lost, &seen(3, 500), t);
        assert_eq!(outward.outward_rate_per_sec, 5000);
        assert_eq!(update_streak(&mut lost, &seen(3, 500), t), outward);
    }

    #[test]
    fn line_loss_and_non_running_clear_derivative_history() {
        let t = Instant::now();
        let mut lost = LostStreak::new(t);
        update_streak(&mut lost, &seen(0, 0), t);
        // Line lost, then reappearing far out: fresh start, no penalty for
        // the jump across the lost episode.
        let lost_snap = CarState {
            uptime_ms: 50,
            ..running(1)
        };
        update_streak(&mut lost, &lost_snap, t);
        assert_eq!(
            update_streak(&mut lost, &seen(2, 900), t).outward_rate_per_sec,
            0
        );
        // Same after a non-RUNNING snapshot.
        update_streak(&mut lost, &seen(3, 0), t);
        update_streak(&mut lost, &idle(4), t);
        assert_eq!(
            update_streak(&mut lost, &seen(5, 900), t).outward_rate_per_sec,
            0
        );
    }

    #[test]
    fn stale_gap_and_reboot_clear_derivative_history() {
        let t = Instant::now();
        let mut lost = LostStreak::new(t);
        update_streak(&mut lost, &seen(0, 0), t);
        // 1 s of car uptime later (dropped snapshots / long silence): the
        // history is stale, so no penalty however far out the line is.
        let mut late = seen(1, 900);
        late.uptime_ms = 1000;
        assert_eq!(update_streak(&mut lost, &late, t).outward_rate_per_sec, 0);
        // Reboot: uptime back near zero on a non-RUNNING snapshot, then the
        // first RUNNING position starts fresh.
        let mut rebooted = idle(0);
        rebooted.uptime_ms = 10;
        let later = t + Duration::from_millis(300);
        update_streak(&mut lost, &rebooted, later);
        let mut first = seen(1, 900);
        first.uptime_ms = 60;
        assert_eq!(
            update_streak(&mut lost, &first, later).outward_rate_per_sec,
            0
        );
    }

    #[test]
    fn reboot_first_seen_running_resets_streak_and_baseline() {
        // Regression: seq 5000 -> 20 already RUNNING (the API missed the
        // whole reboot + calibration). Without reboot detection in RUNNING
        // the streak froze at its old value for ~250 s of snapshots and a
        // lost line might never reach the STOP threshold.
        let t = Instant::now();
        let mut lost = LostStreak::new(t);
        let before = CarState {
            uptime_ms: 250_000,
            ..running(5000)
        };
        assert_eq!(update_streak(&mut lost, &before, t).lost_streak, 1);
        let before = CarState {
            uptime_ms: 250_050,
            ..running(5001)
        };
        assert_eq!(update_streak(&mut lost, &before, t).lost_streak, 2);
        // 300 ms of silence, then RUNNING again with restarted seq/uptime,
        // line still lost: streak restarts from this snapshot.
        let after = CarState {
            uptime_ms: 1_000,
            ..running(20)
        };
        let later = t + Duration::from_millis(300);
        assert_eq!(update_streak(&mut lost, &after, later).lost_streak, 1);
        assert_eq!(lost.last_seq, Some(20));
        let next = CarState {
            uptime_ms: 1_050,
            ..running(21)
        };
        assert_eq!(update_streak(&mut lost, &next, later).lost_streak, 2);
    }

    #[test]
    fn reboot_running_with_seq_past_window_detected_by_uptime() {
        // Seq already past REBOOT_SEQ_WINDOW (long calibration sweep the
        // API never saw): only the uptime going back tells.
        let t = Instant::now();
        let mut lost = LostStreak::new(t);
        let before = CarState {
            uptime_ms: 250_000,
            ..running(5000)
        };
        update_streak(&mut lost, &before, t);
        let after = CarState {
            uptime_ms: 8_000,
            ..running(160)
        };
        let later = t + Duration::from_secs(10);
        assert_eq!(update_streak(&mut lost, &after, later).lost_streak, 1);
        assert_eq!(lost.last_seq, Some(160));
    }

    #[test]
    fn late_running_retry_is_not_a_reboot() {
        // An older RUNNING snapshot arriving while the car is still
        // sending (recent baseline, uptime only slightly back) is a retry:
        // streak and baseline unchanged.
        let t = Instant::now();
        let mut lost = LostStreak::new(t);
        let current = CarState {
            uptime_ms: 250_000,
            ..running(5000)
        };
        assert_eq!(update_streak(&mut lost, &current, t).lost_streak, 1);
        let retry = CarState {
            uptime_ms: 249_500,
            ..running(4990)
        };
        let soon = t + Duration::from_millis(50);
        assert_eq!(update_streak(&mut lost, &retry, soon).lost_streak, 1);
        assert_eq!(lost.last_seq, Some(5000));
        // Even with the uptime far back, no silence means no reboot: the
        // car just sent a newer snapshot, so this is a delayed packet.
        let old_retry = CarState {
            uptime_ms: 1_000,
            ..running(20)
        };
        assert_eq!(update_streak(&mut lost, &old_retry, soon).lost_streak, 1);
        assert_eq!(lost.last_seq, Some(5000));
    }

    #[test]
    fn eviction_only_takes_stale_entries_oldest_first() {
        // Regression: an active car with count == 0 (line seen recently)
        // used to be evicted before a stale entry carrying a streak.
        let t = Instant::now();
        let mut streaks = Streaks::new();
        let now = t + REBOOT_GAP * 3;
        let mut active = LostStreak::new(now);
        active.count = 0;
        streaks.insert(1, active);
        let mut stale_streak = LostStreak::new(t + REBOOT_GAP * 2);
        stale_streak.count = 2;
        streaks.insert(2, stale_streak);
        let mut stalest = LostStreak::new(t);
        stalest.count = 1;
        streaks.insert(3, stalest);
        assert!(evict_stale(&mut streaks, now));
        assert!(streaks.contains_key(&1), "active entry kept");
        assert!(streaks.contains_key(&2));
        assert!(!streaks.contains_key(&3), "stalest evicted first");
        assert!(evict_stale(&mut streaks, now));
        assert!(!streaks.contains_key(&2));
        // Nothing stale left: the active entry is never evicted, so a new
        // client is served untracked fail-safe instead.
        assert!(!evict_stale(&mut streaks, now));
        assert!(streaks.contains_key(&1));
    }

    #[test]
    fn in_range_sensor_coherence() {
        let coherent = |mutate: &dyn Fn(&mut CarState)| {
            let mut state = CarState {
                calibrated: true,
                sensor_count: 3,
                sensors: [0, 900, 0, 0, 0],
                line_position: Some(0),
                state: RunState::Running,
                ..CarState::default()
            };
            mutate(&mut state);
            in_range(&state)
        };
        assert!(coherent(&|_| {}));
        // Calibrated with no sensors, and line seen with no sensors.
        assert!(!coherent(&|s| {
            s.sensor_count = 0;
            s.sensors = [0; MAX_SENSORS];
            s.line_position = None;
        }));
        // Non-zero past sensor_count.
        assert!(!coherent(&|s| s.sensors[3] = 1));
        // Line seen but no sensor reaches the detect threshold.
        assert!(!coherent(
            &|s| s.sensors = [0, LINE_DETECT_THRESHOLD - 1, 0, 0, 0]
        ));
        // Sensor over threshold but line reported lost.
        assert!(!coherent(&|s| s.line_position = None));
        // Boundary and lost-line states the firmware really produces.
        assert!(coherent(
            &|s| s.sensors = [0, LINE_DETECT_THRESHOLD, 0, 0, 0]
        ));
        assert!(coherent(&|s| {
            s.sensors = [0, LINE_DETECT_THRESHOLD - 1, 0, 0, 0];
            s.line_position = None;
        }));
        // Uncalibrated (incl. a sensorless car): no data, accepted.
        assert!(coherent(&|s| {
            s.calibrated = false;
            s.sensor_count = 0;
            s.sensors = [0; MAX_SENSORS];
            s.line_position = None;
        }));
        assert!(!coherent(&|s| {
            s.calibrated = false;
            s.line_position = None;
        }));
    }
}
