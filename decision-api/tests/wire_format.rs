//! Wire-format end-to-end test: the exact bytes the WiFi firmware sends
//! (`encode_state` + `write_decide_request` from `circuit-race-core`) go
//! over a real TCP loopback connection to the real axum router, and the
//! reply is parsed with the firmware's `parse_response` / `decode_command`.
//!
//! This closes the host-checkable part of the WiFi connect path (request
//! framing, headers, token check, response framing) without radio hardware:
//! what remains unproven is association, DHCP and timing on the bench.

use std::io::{Read, Write};
use std::net::TcpStream;
use std::time::Duration;

use circuit_race_core::http::{parse_response, write_decide_request};
use circuit_race_core::protocol::{
    decode_command, encode_state, CarState, RunState, MAX_STATE_JSON_LEN,
};
use decision_api::policy::FAST_SPEED;

/// At least `decision_api::MIN_TOKEN_BYTES` long, like a real token.
const WIRE_TOKEN: &str = "wire-format-test-token";

/// Start the router (with the token check on) on an ephemeral loopback
/// port; returns the `ip:port` host string the firmware would use.
async fn start_api() -> (String, tokio::task::JoinHandle<()>) {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let (router, _, _) = decision_api::app_with_config(decision_api::AppConfig {
        token: Some(WIRE_TOKEN.into()),
        ..decision_api::AppConfig::default()
    });
    let server = tokio::spawn(async move {
        axum::serve(listener, router).await.unwrap();
    });
    (addr.to_string(), server)
}

/// Send one firmware-built request for `state` with `token` and return the
/// raw reply bytes, stopping as soon as `parse_response` sees a complete
/// response (the connection is keep-alive, so there is no EOF to wait for).
fn exchange(host: &str, token: Option<&str>, state: &CarState) -> Vec<u8> {
    let mut body = [0u8; MAX_STATE_JSON_LEN];
    let body_len = encode_state(state, &mut body).unwrap();
    // Same request buffer size as the firmware (REQUEST_BYTES).
    let mut req = [0u8; 384 + MAX_STATE_JSON_LEN];
    let req_len = write_decide_request(&mut req, host, token, &body[..body_len]).unwrap();

    let mut stream = TcpStream::connect(host).unwrap();
    stream
        .set_read_timeout(Some(Duration::from_secs(5)))
        .unwrap();
    stream.write_all(&req[..req_len]).unwrap();

    let mut reply = Vec::new();
    let mut chunk = [0u8; 512];
    loop {
        match parse_response(&reply) {
            Ok(Some(_)) => return reply,
            Ok(None) => {}
            Err(e) => panic!("firmware parser rejected the real reply: {e:?}"),
        }
        let n = stream.read(&mut chunk).unwrap();
        assert!(n > 0, "server closed before a complete reply");
        reply.extend_from_slice(&chunk[..n]);
    }
}

fn running_state() -> CarState {
    CarState {
        seq: 42,
        calibrated: true,
        line_position: Some(0),
        sensors: [0, 900, 0, 0, 0],
        sensor_count: 3,
        state: RunState::Running,
        ..CarState::default()
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn firmware_request_gets_a_parseable_command_over_tcp() {
    let (host, server) = start_api().await;
    // Blocking std socket I/O on a worker thread; the server runs on the
    // other one.
    let reply =
        tokio::task::spawn_blocking(move || exchange(&host, Some(WIRE_TOKEN), &running_state()))
            .await
            .unwrap();
    server.abort();

    let response = parse_response(&reply).unwrap().unwrap();
    assert_eq!(response.status, 200);
    let cmd = decode_command(response.body(&reply)).unwrap();
    assert_eq!(cmd.seq, 42);
    assert_eq!(cmd.speed, FAST_SPEED);
    assert!(!cmd.is_stop());
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn firmware_request_with_wrong_token_gets_a_parseable_401_over_tcp() {
    let (host, server) = start_api().await;
    let reply = tokio::task::spawn_blocking(move || {
        exchange(&host, Some("wrong-wire-format-token"), &running_state())
    })
    .await
    .unwrap();
    server.abort();

    let response = parse_response(&reply).unwrap().unwrap();
    assert_eq!(response.status, 401);
}
