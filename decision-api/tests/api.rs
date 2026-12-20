//! HTTP-level tests using `tower::ServiceExt::oneshot` (no network socket).

use axum::body::Body;
use axum::http::{Request, StatusCode};
use circuit_race_core::protocol::{
    decode_command, encode_state, CarState, Command, RunState, StopReason, MAX_COMMAND_JSON_LEN,
    MAX_SENSORS, MAX_STATE_JSON_LEN, PROTOCOL_VERSION,
};
use decision_api::policy::{FAST_SPEED, LOST_LINE_STOP_AFTER, SLOW_SPEED};
use http_body_util::BodyExt;
use tower::ServiceExt;

/// Wire example from the protocol docs (line slightly left of center).
const WIRE_EXAMPLE: &str = r#"{"version":3,"car_id":7,"seq":42,"uptime_ms":12345,"state":"running","stop_reason":null,"watchdog":"fresh","calibrated":true,"line_position":-250,"sensors":[0,120,900,40,0],"sensor_count":5,"speed":600,"last_cmd_seq":41,"battery_mv":3900,"distance_mm":1250}"#;

/// Send a request and return status plus collected body bytes.
async fn send(req: Request<Body>) -> (StatusCode, Vec<u8>) {
    send_to(decision_api::app(), req).await
}

/// Send a request to a given router (keeps its line-lost streak).
async fn send_to(app: axum::Router, req: Request<Body>) -> (StatusCode, Vec<u8>) {
    let res = app.oneshot(req).await.unwrap();
    let status = res.status();
    let bytes = res.into_body().collect().await.unwrap().to_bytes();
    (status, bytes.to_vec())
}

/// POST a raw string to /v1/decide with a JSON content type.
async fn post_json(body: impl Into<String>) -> (StatusCode, Vec<u8>) {
    post_json_to(decision_api::app(), body).await
}

async fn post_json_to(app: axum::Router, body: impl Into<String>) -> (StatusCode, Vec<u8>) {
    let req = Request::post("/v1/decide")
        .header("content-type", "application/json")
        .body(Body::from(body.into()))
        .unwrap();
    send_to(app, req).await
}

/// POST `n` RUNNING snapshots without the line to one router, with seqs
/// starting at `first_seq`, and return the last command.
async fn post_lost_running(app: &axum::Router, first_seq: u32, n: u16) -> Command {
    let mut last = None;
    for seq in first_seq..first_seq + u32::from(n) {
        let json = state_json(|s| {
            s.seq = seq;
            s.line_position = None;
            s.state = RunState::Running;
        });
        let (status, body) = post_json_to(app.clone(), json).await;
        assert_eq!(status, StatusCode::OK);
        last = Some(serde_json::from_slice(&body).unwrap());
    }
    last.unwrap()
}

fn state_json(mutate: impl FnOnce(&mut CarState)) -> String {
    // Calibrated by default: the policy answers 0 to uncalibrated cars.
    // Coherent lost-line state: 3 sensors, none over the detect threshold.
    // A mutation that reports the line seen must also raise a sensor.
    let mut state = CarState {
        calibrated: true,
        sensor_count: 3,
        ..CarState::default()
    };
    mutate(&mut state);
    serde_json::to_string(&state).unwrap()
}

#[tokio::test]
async fn health_is_ok() {
    let (status, body) = send(Request::get("/health").body(Body::empty()).unwrap()).await;
    assert_eq!(status, StatusCode::OK);
    let health: serde_json::Value = serde_json::from_slice(&body).unwrap();
    assert_eq!(health["status"], "ok");
    assert_eq!(health["session_log_dropped"], 0);
}

#[tokio::test]
async fn decide_echoes_seq() {
    let json = state_json(|s| {
        s.seq = 9;
        s.line_position = Some(0);
        s.sensors[1] = 900;
    });
    let (status, body) = post_json(json).await;
    assert_eq!(status, StatusCode::OK);
    let cmd: Command = serde_json::from_slice(&body).unwrap();
    assert_eq!(cmd.seq, 9);
    assert_eq!(cmd.speed, FAST_SPEED);
}

#[tokio::test]
async fn decide_accepts_wire_example() {
    let (status, body) = post_json(WIRE_EXAMPLE).await;
    assert_eq!(status, StatusCode::OK);
    let cmd: Command = serde_json::from_slice(&body).unwrap();
    assert_eq!(cmd.seq, 42);
    assert_eq!(cmd.speed, FAST_SPEED);
    assert_eq!(cmd.flags, 0);
}

#[tokio::test]
async fn decide_line_lost_stops_after_streak() {
    let app = decision_api::app();
    let cmd = post_lost_running(&app, 0, LOST_LINE_STOP_AFTER - 1).await;
    assert_eq!(cmd.speed, 0);
    assert!(!cmd.is_stop());
    let cmd = post_lost_running(&app, u32::from(LOST_LINE_STOP_AFTER), 1).await;
    assert_eq!(cmd.speed, 0);
    assert!(cmd.is_stop());
}

#[tokio::test]
async fn line_seen_resets_lost_streak() {
    let app = decision_api::app();
    post_lost_running(&app, 0, LOST_LINE_STOP_AFTER - 1).await;
    let seen = state_json(|s| {
        s.seq = 50;
        s.line_position = Some(0);
        s.sensors[1] = 900;
        s.state = RunState::Running;
    });
    assert_eq!(post_json_to(app.clone(), seen).await.0, StatusCode::OK);
    let cmd = post_lost_running(&app, 51, 1).await;
    assert!(!cmd.is_stop());
}

#[tokio::test]
async fn retried_snapshot_does_not_advance_lost_streak() {
    let app = decision_api::app();
    let lost = state_json(|s| {
        s.seq = 5;
        s.line_position = None;
        s.state = RunState::Running;
    });
    for _ in 0..LOST_LINE_STOP_AFTER + 2 {
        let (status, body) = post_json_to(app.clone(), lost.clone()).await;
        assert_eq!(status, StatusCode::OK);
        let cmd: Command = serde_json::from_slice(&body).unwrap();
        assert!(!cmd.is_stop());
    }
}

#[tokio::test]
async fn non_running_snapshots_do_not_charge_lost_streak() {
    let app = decision_api::app();
    for seq in 0..u32::from(LOST_LINE_STOP_AFTER) {
        let idle = state_json(|s| {
            s.seq = seq;
            s.line_position = None;
            s.state = RunState::Idle;
        });
        assert_eq!(post_json_to(app.clone(), idle).await.0, StatusCode::OK);
    }
    let running = state_json(|s| {
        s.seq = 100;
        s.line_position = None;
        s.state = RunState::Running;
    });
    let (_, body) = post_json_to(app.clone(), running).await;
    let cmd: Command = serde_json::from_slice(&body).unwrap();
    assert!(!cmd.is_stop());
}

#[tokio::test]
async fn each_car_id_has_its_own_lost_streak() {
    let app = decision_api::app();
    let post_from = |car_id: u32, seq: u32, state: RunState| {
        let app = app.clone();
        async move {
            let json = state_json(|s| {
                s.car_id = car_id;
                s.seq = seq;
                s.line_position = None;
                s.state = state;
            });
            let req = Request::post("/v1/decide")
                .header("content-type", "application/json")
                .body(Body::from(json))
                .unwrap();
            let (_, body) = send_to(app, req).await;
            serde_json::from_slice::<Command>(&body).unwrap()
        }
    };
    let car_a = 10;
    let car_b = 11;
    for seq in 0..u32::from(LOST_LINE_STOP_AFTER) - 1 {
        assert!(!post_from(car_a, seq, RunState::Running).await.is_stop());
        // Car B idling without the line must not reset car A's streak.
        post_from(car_b, seq, RunState::Idle).await;
    }
    let seq = u32::from(LOST_LINE_STOP_AFTER) - 1;
    assert!(post_from(car_a, seq, RunState::Running).await.is_stop());
    assert!(!post_from(car_b, 100, RunState::Running).await.is_stop());
}

#[tokio::test]
async fn client_overflow_keeps_active_streaks() {
    let app = decision_api::app();
    let post_from = |car_id: u32, seq: u32, state: RunState| {
        let app = app.clone();
        async move {
            let json = state_json(|s| {
                s.car_id = car_id;
                s.seq = seq;
                s.line_position = None;
                s.state = state;
            });
            let req = Request::post("/v1/decide")
                .header("content-type", "application/json")
                .body(Body::from(json))
                .unwrap();
            let (_, body) = send_to(app, req).await;
            serde_json::from_slice::<Command>(&body).unwrap()
        }
    };
    let car = 1;
    for seq in 0..u32::from(LOST_LINE_STOP_AFTER) - 1 {
        post_from(car, seq, RunState::Running).await;
    }
    // Far more new clients than the tracking limit (a LAN scan).
    for i in 0..100u8 {
        post_from(1000 + u32::from(i), 0, RunState::Idle).await;
    }
    let seq = u32::from(LOST_LINE_STOP_AFTER) - 1;
    assert!(post_from(car, seq, RunState::Running).await.is_stop());
}

#[tokio::test]
async fn untracked_car_is_stopped_fail_safe_when_table_is_full() {
    let app = decision_api::app();
    let post_from = |car_id: u32, seq: u32| {
        let app = app.clone();
        async move {
            let json = state_json(|s| {
                s.car_id = car_id;
                s.seq = seq;
                s.line_position = None;
                s.state = RunState::Running;
            });
            let req = Request::post("/v1/decide")
                .header("content-type", "application/json")
                .body(Body::from(json))
                .unwrap();
            let (_, body) = send_to(app, req).await;
            serde_json::from_slice::<Command>(&body).unwrap()
        }
    };
    // Fill the table: 64 clients racing with the line lost right now (none
    // can be evicted).
    for i in 0..64u8 {
        post_from(2000 + u32::from(i), 0).await;
    }
    // The new car is served fail-safe: STOP on its first lost snapshot.
    assert!(post_from(3001, 0).await.is_stop());
}

#[tokio::test]
async fn out_of_range_fields_are_422() {
    let bad = [
        state_json(|s| s.sensor_count = MAX_SENSORS as u8 + 1),
        state_json(|s| s.line_position = Some(1001)),
        state_json(|s| s.line_position = Some(-1001)),
        state_json(|s| s.speed = 1001),
        state_json(|s| s.sensors[0] = 1001),
        // v2 consistency: stop reason only while stopped, no data uncalibrated.
        state_json(|s| s.stop_reason = Some(StopReason::Button)),
        state_json(|s| {
            s.calibrated = false;
            s.line_position = Some(0);
        }),
        state_json(|s| {
            s.calibrated = false;
            s.line_position = None;
            s.sensors[2] = 500;
        }),
        // Sensor coherence: calibrated with no sensors at all.
        state_json(|s| s.sensor_count = 0),
        // Non-zero sensor past sensor_count.
        state_json(|s| s.sensors[3] = 1),
        // Line seen but no sensor reaches the detect threshold (300).
        state_json(|s| {
            s.line_position = Some(0);
            s.sensors[1] = 299;
        }),
        // Sensor over threshold but line reported lost.
        state_json(|s| s.sensors[1] = 900),
    ];
    for json in bad {
        let (status, _) = post_json(json.clone()).await;
        assert_eq!(status, StatusCode::UNPROCESSABLE_ENTITY, "{json}");
    }
}

#[tokio::test]
async fn decide_off_center_interpolates_toward_slow() {
    // Continuous policy: at 900 (650/750 of the way from the band edge to
    // the scale edge) the speed is 453, between fast and slow; exactly at
    // the edge it is slow_speed, as before.
    let (status, body) = post_json(state_json(|s| {
        s.line_position = Some(900);
        s.sensors[2] = 900;
    }))
    .await;
    assert_eq!(status, StatusCode::OK);
    let cmd: Command = serde_json::from_slice(&body).unwrap();
    assert_eq!(cmd.speed, 453);
    let (status, body) = post_json(state_json(|s| {
        s.line_position = Some(1000);
        s.sensors[2] = 900;
    }))
    .await;
    assert_eq!(status, StatusCode::OK);
    let cmd: Command = serde_json::from_slice(&body).unwrap();
    assert_eq!(cmd.speed, SLOW_SPEED);
}

#[tokio::test]
async fn decide_penalizes_fast_outward_motion_not_return() {
    let app = decision_api::app();
    let post_at = |seq: u32, position: i16| {
        let app = app.clone();
        async move {
            let json = state_json(|s| {
                s.seq = seq;
                s.uptime_ms = seq * 50;
                s.state = RunState::Running;
                s.line_position = Some(position);
                s.sensors[1] = 900;
            });
            let (status, body) = post_json_to(app, json).await;
            assert_eq!(status, StatusCode::OK);
            serde_json::from_slice::<Command>(&body).unwrap()
        }
    };
    // Centered, then 250 -> 500 in one cycle: base 667 minus a derivative
    // penalty floored at slow_speed. Coming back to 500 from further out
    // is not penalized and gets the full base speed.
    assert_eq!(post_at(0, 250).await.speed, FAST_SPEED);
    assert_eq!(post_at(1, 500).await.speed, SLOW_SPEED);
    assert_eq!(post_at(2, 900).await.speed, SLOW_SPEED);
    assert_eq!(post_at(3, 500).await.speed, 667);
    // Line lost and reappearing far out starts fresh: base speed at 900.
    let lost = state_json(|s| {
        s.seq = 4;
        s.uptime_ms = 200;
        s.state = RunState::Running;
        s.line_position = None;
    });
    assert_eq!(post_json_to(app.clone(), lost).await.0, StatusCode::OK);
    assert_eq!(post_at(5, 900).await.speed, 453);
}

#[tokio::test]
async fn response_has_exactly_the_command_keys() {
    let (_, body) = post_json(WIRE_EXAMPLE).await;
    let value: serde_json::Value = serde_json::from_slice(&body).unwrap();
    let mut keys: Vec<&str> = value
        .as_object()
        .unwrap()
        .keys()
        .map(String::as_str)
        .collect();
    keys.sort_unstable();
    assert_eq!(keys, ["flags", "seq", "speed"]);
}

#[tokio::test]
async fn wrong_protocol_version_is_rejected() {
    for version in [1, PROTOCOL_VERSION + 1] {
        let (status, body) = post_json(state_json(|s| s.version = version)).await;
        assert_eq!(status, StatusCode::BAD_REQUEST, "version {version}");
        assert_eq!(body, b"unsupported protocol version");
    }
}

#[tokio::test]
async fn malformed_json_is_client_error() {
    let (status, _) = post_json("{not json").await;
    assert!(status.is_client_error(), "got {status}");
}

#[tokio::test]
async fn missing_content_type_is_415() {
    let req = Request::post("/v1/decide")
        .body(Body::from(WIRE_EXAMPLE))
        .unwrap();
    let (status, _) = send(req).await;
    assert_eq!(status, StatusCode::UNSUPPORTED_MEDIA_TYPE);
}

#[tokio::test]
async fn oversized_body_is_413() {
    // Valid JSON padded with trailing whitespace, well over the 1024-byte limit.
    let padded = format!("{WIRE_EXAMPLE}{}", " ".repeat(2048));
    let (status, _) = post_json(padded).await;
    assert_eq!(status, StatusCode::PAYLOAD_TOO_LARGE);
}

#[tokio::test]
async fn get_on_decide_is_405() {
    let (status, _) = send(Request::get("/v1/decide").body(Body::empty()).unwrap()).await;
    assert_eq!(status, StatusCode::METHOD_NOT_ALLOWED);
}

#[tokio::test]
async fn unknown_path_is_404() {
    let (status, _) = send(Request::get("/nope").body(Body::empty()).unwrap()).await;
    assert_eq!(status, StatusCode::NOT_FOUND);
}

/// End-to-end seam check with the device codec: a worst-case state encoded by
/// the firmware's `encode_state` (serde-json-core) is accepted by the API, and
/// the reply decodes with the firmware's `decode_command` and fits the
/// firmware's receive buffer.
#[tokio::test]
async fn device_codec_round_trip_worst_case() {
    // Largest JSON the device can produce must fit its buffer.
    let widest = CarState {
        car_id: u32::MAX,
        seq: u32::MAX,
        uptime_ms: u32::MAX,
        stop_reason: Some(StopReason::AgentTimeout),
        line_position: Some(i16::MIN),
        sensors: [u16::MAX; MAX_SENSORS],
        sensor_count: u8::MAX,
        speed: u16::MAX,
        last_cmd_seq: Some(u32::MAX),
        battery_mv: Some(u16::MAX),
        state: RunState::Stopped,
        ..CarState::default()
    };
    let mut wide_buf = [0u8; MAX_STATE_JSON_LEN];
    encode_state(&widest, &mut wide_buf).expect("worst-case state fits device buffer");
    // Widest state the API accepts (all fields at the edge of their range).
    let state = CarState {
        car_id: u32::MAX,
        seq: u32::MAX,
        uptime_ms: u32::MAX,
        stop_reason: Some(StopReason::AgentTimeout),
        calibrated: true,
        line_position: Some(-1000),
        sensors: [1000; MAX_SENSORS],
        sensor_count: MAX_SENSORS as u8,
        speed: 1000,
        last_cmd_seq: Some(u32::MAX),
        battery_mv: Some(u16::MAX),
        state: RunState::Stopped,
        ..CarState::default()
    };
    let mut buf = [0u8; MAX_STATE_JSON_LEN];
    let len = encode_state(&state, &mut buf).expect("state fits device buffer");
    let req = Request::post("/v1/decide")
        .header("content-type", "application/json")
        .body(Body::from(buf[..len].to_vec()))
        .unwrap();
    let (status, body) = send(req).await;
    assert_eq!(status, StatusCode::OK);
    assert!(
        body.len() <= MAX_COMMAND_JSON_LEN,
        "reply {} bytes exceeds device buffer",
        body.len()
    );
    let cmd = decode_command(&body).expect("device can decode the reply");
    assert_eq!(cmd.seq, u32::MAX);
    assert_eq!(cmd.speed, SLOW_SPEED);
    assert!(!cmd.is_stop());
}

/// Lost line (`null` position) encoded by the device codec: speed 0, and the
/// STOP flag once the streak reaches the threshold.
#[tokio::test]
async fn device_codec_lost_line_stops() {
    let app = decision_api::app();
    let mut cmd = None;
    for seq in 5..5 + u32::from(LOST_LINE_STOP_AFTER) {
        let state = CarState {
            seq,
            line_position: None,
            calibrated: true,
            sensor_count: 3,
            state: RunState::Running,
            ..CarState::default()
        };
        let mut buf = [0u8; MAX_STATE_JSON_LEN];
        let len = encode_state(&state, &mut buf).unwrap();
        let json = String::from_utf8(buf[..len].to_vec()).unwrap();
        let (status, body) = post_json_to(app.clone(), json).await;
        assert_eq!(status, StatusCode::OK);
        cmd = Some(decode_command(&body).unwrap());
    }
    let cmd = cmd.unwrap();
    assert_eq!((cmd.seq, cmd.speed), (7, 0));
    assert!(cmd.is_stop());
}

#[tokio::test]
async fn coherent_sensor_boundary_states_are_accepted() {
    // States the firmware really produces at the edges of the coherence
    // rules must not be rejected: exactly at the detect threshold with
    // the line seen, just below it with the line lost, and an
    // uncalibrated sensorless car (refused START on board, answered 0).
    let seen_at_threshold = state_json(|s| {
        s.line_position = Some(0);
        s.sensors[1] = 300;
    });
    assert_eq!(post_json(seen_at_threshold).await.0, StatusCode::OK);
    let lost_below_threshold = state_json(|s| s.sensors[1] = 299);
    assert_eq!(post_json(lost_below_threshold).await.0, StatusCode::OK);
    let sensorless = state_json(|s| {
        s.calibrated = false;
        s.sensor_count = 0;
    });
    let (status, body) = post_json(sensorless).await;
    assert_eq!(status, StatusCode::OK);
    let cmd: Command = serde_json::from_slice(&body).unwrap();
    assert_eq!((cmd.speed, cmd.flags), (0, 0));
}

#[tokio::test]
async fn wild_shared_params_are_clamped_in_the_handler() {
    // Even if something writes out-of-limits params into the shared cell,
    // the handler clamps its copy: the car never gets more than 900.
    let (app, params, _telemetry) = decision_api::app_with_handles();
    *params.write().unwrap() = decision_api::policy::PolicyParams {
        fast_speed: 5000,
        slow_speed: 4000,
        center_band: 10,
        lost_line_stop_after: 0,
        derivative_gain: 5000,
    };
    let json = state_json(|s| {
        s.line_position = Some(0);
        s.sensors[1] = 900;
        s.state = RunState::Running;
    });
    let (status, body) = post_json_to(app, json).await;
    assert_eq!(status, StatusCode::OK);
    let cmd: Command = serde_json::from_slice(&body).unwrap();
    assert!(cmd.speed <= 900, "speed {}", cmd.speed);
    assert_eq!(cmd.speed, 900);
}

// ---------------------------------------------------------------------------
// Optional car token (AppConfig::token / DECISION_API_TOKEN).
// ---------------------------------------------------------------------------

const TEST_TOKEN: &str = "test-token-1234567890";

fn app_with_token() -> axum::Router {
    decision_api::app_with_config(decision_api::AppConfig {
        token: Some(TEST_TOKEN.into()),
        ..decision_api::AppConfig::default()
    })
    .0
}

/// POST a valid state with an optional `Authorization` header value.
async fn post_with_auth(app: axum::Router, auth: Option<&str>) -> (StatusCode, Vec<u8>) {
    let mut req = Request::post("/v1/decide").header("content-type", "application/json");
    if let Some(auth) = auth {
        req = req.header("authorization", auth);
    }
    send_to(app, req.body(Body::from(state_json(|_| {}))).unwrap()).await
}

#[tokio::test]
async fn token_configured_and_missing_header_is_401() {
    let (status, _) = post_with_auth(app_with_token(), None).await;
    assert_eq!(status, StatusCode::UNAUTHORIZED);
}

#[tokio::test]
async fn token_configured_and_wrong_token_is_401() {
    for auth in [
        "Bearer wrong",
        "Bearer test-token-123456789",
        "Bearer test-token-12345678901",
        "bearer test-token-1234567890",
        "test-token-1234567890",
        "Basic dGVzdA==",
    ] {
        let (status, _) = post_with_auth(app_with_token(), Some(auth)).await;
        assert_eq!(status, StatusCode::UNAUTHORIZED, "{auth}");
    }
}

#[tokio::test]
async fn token_configured_and_right_token_is_200() {
    let (status, body) =
        post_with_auth(app_with_token(), Some(&format!("Bearer {TEST_TOKEN}"))).await;
    assert_eq!(status, StatusCode::OK);
    let cmd: Command = serde_json::from_slice(&body).unwrap();
    assert_eq!(cmd.seq, 0);
}

#[tokio::test]
async fn token_is_checked_before_the_body() {
    // No token and an invalid body: 401, not 400/415/422.
    let req = Request::post("/v1/decide")
        .header("content-type", "text/plain")
        .body(Body::from("not json"))
        .unwrap();
    let (status, _) = send_to(app_with_token(), req).await;
    assert_eq!(status, StatusCode::UNAUTHORIZED);
}

#[tokio::test]
async fn token_configured_health_stays_open() {
    let req = Request::get("/health").body(Body::empty()).unwrap();
    let (status, body) = send_to(app_with_token(), req).await;
    assert_eq!(status, StatusCode::OK);
    let health: serde_json::Value = serde_json::from_slice(&body).unwrap();
    assert_eq!(health["status"], "ok");
}

#[tokio::test]
async fn no_token_configured_needs_no_header() {
    let app = decision_api::app_with_config(decision_api::AppConfig::default()).0;
    let (status, _) = post_with_auth(app, None).await;
    assert_eq!(status, StatusCode::OK);
    // A header sent anyway is ignored.
    let app = decision_api::app_with_config(decision_api::AppConfig::default()).0;
    let (status, _) = post_with_auth(app, Some("Bearer anything")).await;
    assert_eq!(status, StatusCode::OK);
}
