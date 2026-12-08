//! Decision API server binary.
//!
//! Bind address comes from `DECISION_API_ADDR` (default loopback `127.0.0.1:8080`,
//! so the API is not exposed on the LAN unless explicitly configured; to accept the
//! car over WiFi set e.g. `0.0.0.0:8080`). Log filter comes from `RUST_LOG`
//! (default `info`).
//!
//! Optional LLM strategist: started only when `OPENROUTER_API_KEY` is set and
//! not blank (see [`decision_api::strategist`]); `OPENROUTER_MODEL` and
//! `OPENROUTER_BASE_URL` override the model and the API root. The key is read
//! from the environment only and never logged.

use std::net::SocketAddr;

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
    let listener = tokio::net::TcpListener::bind(addr).await?;
    let bound = listener.local_addr()?;
    tracing::info!(%bound, "decision-api listening");
    let (router, params, telemetry) = decision_api::app_with_handles();
    match StrategistConfig::from_env() {
        Some(cfg) => {
            tracing::info!(model = %cfg.model, period = ?cfg.period, "LLM strategist enabled");
            strategist::spawn(cfg, params, telemetry)?;
        }
        None => tracing::info!("LLM strategist disabled ({} not set)", strategist::KEY_ENV),
    }
    axum::serve(listener, router)
        .with_graceful_shutdown(shutdown_signal())
        .await?;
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
    fn missing_port_is_rejected() {
        assert!(bind_addr(Some("127.0.0.1")).is_err());
    }
}
