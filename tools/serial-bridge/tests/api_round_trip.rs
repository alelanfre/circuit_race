//! The bridge's HTTP client against the real Decision API router.

use std::net::SocketAddr;
use std::time::Duration;

use circuit_race_core::protocol::{decode_command, encode_state, CarState, MAX_STATE_JSON_LEN};
use serial_bridge::http_post_json;

/// Start the Decision API on a free local port in a background runtime.
fn start_api() -> SocketAddr {
    let (tx, rx) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        let rt = tokio::runtime::Runtime::new().unwrap();
        rt.block_on(async move {
            let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
            tx.send(listener.local_addr().unwrap()).unwrap();
            axum::serve(listener, decision_api::app()).await.unwrap();
        });
    });
    rx.recv().unwrap()
}

#[test]
fn device_encoded_state_gets_a_device_decodable_command() {
    let addr = start_api();
    let state = CarState {
        seq: 9,
        calibrated: true,
        line_position: Some(0),
        ..CarState::default()
    };
    let mut buf = [0u8; MAX_STATE_JSON_LEN];
    let n = encode_state(&state, &mut buf).unwrap();
    let reply = http_post_json(addr, "/v1/decide", &buf[..n], Duration::from_secs(2)).unwrap();
    assert_eq!(
        reply.status,
        200,
        "{}",
        String::from_utf8_lossy(&reply.body)
    );
    let cmd = decode_command(&reply.body).unwrap();
    assert_eq!(cmd.seq, 9);
}

#[test]
fn invalid_state_is_reported_as_client_error() {
    let addr = start_api();
    let reply = http_post_json(addr, "/v1/decide", b"{not json", Duration::from_secs(2)).unwrap();
    assert!((400..500).contains(&reply.status), "{}", reply.status);
}
