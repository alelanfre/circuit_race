//! The bridge's HTTP client against the real Decision API router.

use std::net::SocketAddr;
use std::time::Duration;

use circuit_race_core::protocol::{decode_command, encode_state, CarState, MAX_STATE_JSON_LEN};
use serial_bridge::{http_post_json, validate_command_body};

/// Start the Decision API on a free local port in a background runtime.
fn start_api(token: Option<String>) -> SocketAddr {
    let (tx, rx) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        let rt = tokio::runtime::Runtime::new().unwrap();
        rt.block_on(async move {
            let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
            tx.send(listener.local_addr().unwrap()).unwrap();
            let config = decision_api::AppConfig {
                token,
                ..Default::default()
            };
            axum::serve(listener, decision_api::app_with_config(config).0)
                .await
                .unwrap();
        });
    });
    rx.recv().unwrap()
}

fn encoded_state(seq: u32) -> Vec<u8> {
    let state = CarState {
        seq,
        calibrated: true,
        line_position: Some(0),
        sensors: [0, 900, 0, 0, 0],
        sensor_count: 3,
        ..CarState::default()
    };
    let mut buf = [0u8; MAX_STATE_JSON_LEN];
    let n = encode_state(&state, &mut buf).unwrap();
    buf[..n].to_vec()
}

#[test]
fn device_encoded_state_gets_a_device_decodable_command() {
    let addr = start_api(None);
    let reply = http_post_json(
        addr,
        "/v1/decide",
        &encoded_state(9),
        None,
        Duration::from_secs(2),
    )
    .unwrap();
    assert_eq!(
        reply.status,
        200,
        "{}",
        String::from_utf8_lossy(&reply.body)
    );
    let cmd = decode_command(&reply.body).unwrap();
    assert_eq!(cmd.seq, 9);
    // The bridge's own validation accepts the real API reply...
    assert_eq!(validate_command_body(&reply.body, 9).unwrap(), cmd);
    // ...and rejects the same body as an answer to a different state.
    assert!(validate_command_body(&reply.body, 10).is_err());
}

#[test]
fn token_is_sent_as_bearer_and_required_by_the_api() {
    let token = "0123456789abcdef-bridge-test";
    let addr = start_api(Some(token.to_owned()));
    let state = encoded_state(3);
    let without = http_post_json(addr, "/v1/decide", &state, None, Duration::from_secs(2)).unwrap();
    assert_eq!(without.status, 401);
    let with = http_post_json(
        addr,
        "/v1/decide",
        &state,
        Some(token),
        Duration::from_secs(2),
    )
    .unwrap();
    assert_eq!(with.status, 200, "{}", String::from_utf8_lossy(&with.body));
    assert_eq!(validate_command_body(&with.body, 3).unwrap().seq, 3);
}

#[test]
fn invalid_state_is_reported_as_client_error() {
    let addr = start_api(None);
    let reply = http_post_json(
        addr,
        "/v1/decide",
        b"{not json",
        None,
        Duration::from_secs(2),
    )
    .unwrap();
    assert!((400..500).contains(&reply.status), "{}", reply.status);
}
