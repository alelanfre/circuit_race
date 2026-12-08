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
//! - `422`: valid JSON that does not match the `CarState` shape.
//!
//! Version rule: the car and the API must speak the same protocol version.
//! A request whose `version` is not exactly [`PROTOCOL_VERSION`] is rejected
//! rather than guessed at, so a firmware/API mismatch is loud, not silent.

use axum::{
    extract::DefaultBodyLimit, http::StatusCode, routing::get, routing::post, Json, Router,
};
use circuit_race_core::protocol::{CarState, Command, MAX_STATE_JSON_LEN, PROTOCOL_VERSION};

pub mod policy;

/// Maximum accepted request body, in bytes. The car never sends more than
/// `MAX_STATE_JSON_LEN` (256) bytes; 1024 is 4x headroom for formatting
/// differences while still rejecting abusive payloads.
const MAX_BODY_BYTES: usize = 1024;

// Compile-time guard: the largest state the car can send must always fit.
const _: () = assert!(MAX_STATE_JSON_LEN <= MAX_BODY_BYTES);

/// Build the HTTP router.
pub fn app() -> Router {
    Router::new()
        .route("/health", get(health))
        .route("/v1/decide", post(decide))
        .layer(DefaultBodyLimit::max(MAX_BODY_BYTES))
}

async fn health() -> &'static str {
    "ok"
}

async fn decide(Json(state): Json<CarState>) -> Result<Json<Command>, (StatusCode, &'static str)> {
    if state.version != PROTOCOL_VERSION {
        tracing::warn!(
            version = state.version,
            expected = PROTOCOL_VERSION,
            "unsupported protocol version"
        );
        return Err((StatusCode::BAD_REQUEST, "unsupported protocol version"));
    }
    let cmd = policy::decide(&state);
    tracing::debug!(
        seq = state.seq,
        line_position = ?state.line_position,
        speed = cmd.speed,
        "decision"
    );
    Ok(Json(cmd))
}
