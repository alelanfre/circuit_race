//! Decision API: receives a [`CarState`] and returns a [`Command`].
//!
//! Routes:
//! - `POST /v1/decide`: body `CarState` JSON, response `Command` JSON.
//! - `GET /health`: liveness probe, returns `ok`.
//!
//! Status codes:
//! - `200`: decision returned.
//! - `400`: `version` differs from [`PROTOCOL_VERSION`] (plain-text body), or
//!   a JSON syntax error reported by axum's `Json` extractor.
//! - `404`: unknown path.
//! - `405`: wrong HTTP method for a known path.
//! - `413`: request body larger than [`MAX_BODY_BYTES`].
//! - `415`: missing or non-JSON `content-type`.
//! - `422`: valid JSON that does not match the `CarState` shape, or a field
//!   out of range (`sensor_count` > `MAX_SENSORS`, `line_position` outside
//!   -1000..=1000, `speed` > 1000).
//!
//! Version rule: the car and the API must speak the same protocol version.
//! A request whose `version` is not exactly [`PROTOCOL_VERSION`] is rejected
//! rather than guessed at, so a firmware/API mismatch is loud, not silent.
//! The first mismatch is logged as a warning, later ones at debug level so a
//! car sending 20 requests per second does not flood the log.
//!
//! Line-lost streak: the router keeps one counter of consecutive RUNNING
//! snapshots without the line (v0 drives a single car), reset when the line
//! is seen or the car is not RUNNING. See [`policy::LOST_LINE_STOP_AFTER`].

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

use axum::{
    extract::{DefaultBodyLimit, State},
    http::StatusCode,
    routing::get,
    routing::post,
    Json, Router,
};
use circuit_race_core::line::{POSITION_MAX, POSITION_MIN};
use circuit_race_core::motor::SPEED_MAX;
use circuit_race_core::protocol::{
    CarState, Command, RunState, MAX_SENSORS, MAX_STATE_JSON_LEN, PROTOCOL_VERSION,
};

pub mod policy;

/// Maximum accepted request body, in bytes. The car never sends more than
/// `MAX_STATE_JSON_LEN` (256) bytes; 1024 is 4x headroom for formatting
/// differences while still rejecting abusive payloads.
const MAX_BODY_BYTES: usize = 1024;

// Compile-time guard: the largest state the car can send must always fit.
const _: () = assert!(MAX_STATE_JSON_LEN <= MAX_BODY_BYTES);

/// Set after the first version mismatch has been logged as a warning.
static VERSION_MISMATCH_WARNED: AtomicBool = AtomicBool::new(false);

/// Build the HTTP router. Each router has its own line-lost streak counter.
pub fn app() -> Router {
    Router::new()
        .route("/health", get(health))
        .route("/v1/decide", post(decide))
        .layer(DefaultBodyLimit::max(MAX_BODY_BYTES))
        .with_state(Arc::new(Mutex::new(0u16)))
}

/// `true` if every field is inside the range the car can produce.
fn in_range(state: &CarState) -> bool {
    usize::from(state.sensor_count) <= MAX_SENSORS
        && state
            .line_position
            .is_none_or(|p| (POSITION_MIN..=POSITION_MAX).contains(&p))
        && state.speed <= SPEED_MAX
}

async fn health() -> &'static str {
    "ok"
}

async fn decide(
    State(lost_streak): State<Arc<Mutex<u16>>>,
    Json(state): Json<CarState>,
) -> Result<Json<Command>, (StatusCode, &'static str)> {
    if state.version != PROTOCOL_VERSION {
        if VERSION_MISMATCH_WARNED.swap(true, Ordering::Relaxed) {
            tracing::debug!(version = state.version, "unsupported protocol version");
        } else {
            tracing::warn!(
                version = state.version,
                expected = PROTOCOL_VERSION,
                "unsupported protocol version (further mismatches logged at debug)"
            );
        }
        return Err((StatusCode::BAD_REQUEST, "unsupported protocol version"));
    }
    if !in_range(&state) {
        return Err((StatusCode::UNPROCESSABLE_ENTITY, "field out of range"));
    }
    let streak = {
        // A poisoned lock only means another request panicked; the counter is
        // still a plain number, so keep using it.
        let mut lost = lost_streak.lock().unwrap_or_else(|e| e.into_inner());
        *lost = if state.line_position.is_none() && state.state == RunState::Running {
            lost.saturating_add(1)
        } else {
            0
        };
        *lost
    };
    let cmd = policy::decide(&state, streak);
    tracing::debug!(
        seq = state.seq,
        line_position = ?state.line_position,
        speed = cmd.speed,
        "decision"
    );
    Ok(Json(cmd))
}
