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
//! snapshots without the line per client IP address (one car per IP), reset
//! when the line is seen or the car is not RUNNING. The server must be run
//! with `into_make_service_with_connect_info::<SocketAddr>()` (see main.rs);
//! without it every client shares one counter. See [`policy::LOST_LINE_STOP_AFTER`].

use std::collections::HashMap;
use std::net::{IpAddr, SocketAddr};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

use axum::{
    extract::{ConnectInfo, DefaultBodyLimit, State},
    http::Extensions,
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

/// Set after a version mismatch has been logged as a warning; cleared by the
/// next request with the right version, so a later mismatch warns again.
static VERSION_MISMATCH_WARNED: AtomicBool = AtomicBool::new(false);

/// Line-lost streak and the seq of the last snapshot that changed it.
#[derive(Debug, Default)]
struct LostStreak {
    count: u16,
    last_seq: Option<u32>,
}

/// Line-lost streaks per client IP (`None` = client address unknown).
type Streaks = HashMap<Option<IpAddr>, LostStreak>;

/// Bound on tracked clients: a LAN with a few cars never gets near it; past
/// it the map is cleared rather than grown without limit.
const MAX_TRACKED_CLIENTS: usize = 64;

/// Build the HTTP router. Each router has its own line-lost streak counters.
pub fn app() -> Router {
    Router::new()
        .route("/health", get(health))
        .route("/v1/decide", post(decide))
        .layer(DefaultBodyLimit::max(MAX_BODY_BYTES))
        .with_state(Arc::new(Mutex::new(Streaks::new())))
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
    State(streaks): State<Arc<Mutex<Streaks>>>,
    extensions: Extensions,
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
    VERSION_MISMATCH_WARNED.store(false, Ordering::Relaxed);
    if !in_range(&state) {
        return Err((StatusCode::UNPROCESSABLE_ENTITY, "field out of range"));
    }
    let streak = {
        // A poisoned lock only means another request panicked; the counter is
        // still a plain number, so keep using it.
        let client = extensions
            .get::<ConnectInfo<SocketAddr>>()
            .map(|ConnectInfo(addr)| addr.ip());
        let mut streaks = streaks.lock().unwrap_or_else(|e| e.into_inner());
        if streaks.len() >= MAX_TRACKED_CLIENTS && !streaks.contains_key(&client) {
            streaks.clear();
        }
        let lost = streaks.entry(client).or_default();
        if state.line_position.is_none() && state.state == RunState::Running {
            // A retried snapshot (same seq) must not count twice.
            if lost.last_seq != Some(state.seq) {
                lost.count = lost.count.saturating_add(1);
            }
        } else {
            lost.count = 0;
        }
        lost.last_seq = Some(state.seq);
        lost.count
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
