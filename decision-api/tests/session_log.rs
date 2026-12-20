//! Session log tests: opt-in JSON Lines recording of decisions and the
//! offline replay summary over a synthetic log.

use std::io::Cursor;
use std::path::PathBuf;
use std::sync::Arc;

use axum::body::Body;
use axum::http::{Request, StatusCode};
use circuit_race_core::protocol::{CarState, Command, RunState};
use decision_api::session_log::{format_summary, summarize, SessionLog, SessionRecord};
use http_body_util::BodyExt;
use tower::ServiceExt;

/// At least `decision_api::MIN_TOKEN_BYTES` long, like a real token. The
/// session log must never contain it.
const TEST_TOKEN: &str = "session-log-test-token-0123456789";

/// Unique temp path for one test; removed by the caller.
fn temp_log_path(name: &str) -> PathBuf {
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    std::env::temp_dir().join(format!(
        "circuit-race-session-log-{name}-{}-{nanos}.jsonl",
        std::process::id()
    ))
}

fn state_json(mutate: impl FnOnce(&mut CarState)) -> String {
    let mut state = CarState {
        car_id: 7,
        calibrated: true,
        state: RunState::Running,
        line_position: Some(0),
        sensors: [0, 900, 0, 0, 0],
        sensor_count: 3,
        ..CarState::default()
    };
    mutate(&mut state);
    serde_json::to_string(&state).unwrap()
}

async fn post(app: axum::Router, body: String, auth: Option<&str>) -> (StatusCode, Vec<u8>) {
    let mut req = Request::post("/v1/decide").header("content-type", "application/json");
    if let Some(auth) = auth {
        req = req.header("authorization", auth);
    }
    let res = app
        .oneshot(req.body(Body::from(body)).unwrap())
        .await
        .unwrap();
    let status = res.status();
    let bytes = res.into_body().collect().await.unwrap().to_bytes();
    (status, bytes.to_vec())
}

#[test]
fn session_log_is_off_by_default() {
    let config = decision_api::AppConfig::default();
    assert!(config.session_log.is_none());
}

#[tokio::test]
async fn enabled_log_writes_valid_json_without_the_token() {
    let path = temp_log_path("enabled");
    let log = Arc::new(SessionLog::open(&path).unwrap());
    let app = decision_api::app_with_config(decision_api::AppConfig {
        token: Some(TEST_TOKEN.into()),
        session_log: Some(Arc::clone(&log)),
    })
    .0;
    let auth = format!("Bearer {TEST_TOKEN}");
    for seq in [1, 2] {
        let json = state_json(|s| s.seq = seq);
        let (status, body) = post(app.clone(), json, Some(&auth)).await;
        assert_eq!(status, StatusCode::OK);
        let cmd: Command = serde_json::from_slice(&body).unwrap();
        assert_eq!(cmd.seq, seq);
        assert_eq!(cmd.speed, 800);
    }

    log.flush();
    let text = std::fs::read_to_string(&path).unwrap();
    let _ = std::fs::remove_file(&path);
    assert!(
        !text.contains(TEST_TOKEN),
        "session log must never contain the token: {text}"
    );
    let lines: Vec<&str> = text.lines().collect();
    assert_eq!(lines.len(), 2);
    for (line, seq) in lines.iter().zip([1, 2]) {
        let value: serde_json::Value = serde_json::from_str(line).unwrap();
        assert_eq!(value["car_id"], 7);
        assert_eq!(value["seq"], seq);
        assert_eq!(value["state"], "running");
        assert_eq!(value["line_position"], 0);
        assert_eq!(value["command"]["speed"], 800);
        assert_eq!(value["params"]["fast_speed"], 800);
        assert_eq!(value["params"]["lost_line_stop_after"], 3);
        assert_eq!(value["params"]["derivative_gain"], 100);
        assert!(value["ts_unix_ms"].as_u64().is_some_and(|ts| ts > 0));
        // And the line round-trips as a typed record for the replay.
        let record: SessionRecord = serde_json::from_str(line).unwrap();
        assert_eq!(record.seq, seq);
    }
}

#[tokio::test]
async fn unopenable_log_path_does_not_break_decide() {
    // Startup fail-open: opening fails, the server runs without a log
    // (main.rs logs the error and passes `None`), decisions still work.
    let bad = std::env::temp_dir()
        .join("circuit-race-no-such-dir-xyz")
        .join("session.jsonl");
    assert!(SessionLog::open(&bad).is_err());
    let app = decision_api::app_with_config(decision_api::AppConfig::default()).0;
    let (status, _) = post(app, state_json(|_| {}), None).await;
    assert_eq!(status, StatusCode::OK);
}

#[test]
fn replay_summarizes_a_synthetic_log_with_a_malformed_line() {
    // Two cars, known speeds/gaps/stops, one malformed line in the middle.
    // The records deliberately omit params.derivative_gain: logs written
    // before the continuous policy must still replay (gain defaulted).
    let record = |ts: u64,
                  car_id: u32,
                  seq: u32,
                  line: Option<i16>,
                  speed: u16,
                  flags: u8,
                  stop_reason: Option<&str>| {
        let state = if stop_reason.is_some() {
            "stopped"
        } else {
            "running"
        };
        serde_json::json!({
            "log_version": 1,
            "ts_unix_ms": ts,
            "car_id": car_id,
            "seq": seq,
            "uptime_ms": seq * 50,
            "state": state,
            "stop_reason": stop_reason,
            "watchdog": "fresh",
            "calibrated": true,
            "line_position": line,
            "sensors": [0, 0, 900, 0, 0],
            "sensor_count": 3,
            "speed": speed,
            "last_cmd_seq": null,
            "battery_mv": null,
            "lost_streak": 0,
            "command": {"seq": seq, "speed": speed, "flags": flags},
            "params": {
                "fast_speed": 800,
                "slow_speed": 400,
                "center_band": 250,
                "lost_line_stop_after": 3
            }
        })
        .to_string()
    };
    let text = [
        record(1_000, 7, 1, Some(0), 800, 0, None),
        record(1_050, 7, 2, None, 0, 0, None),
        record(1_100, 7, 3, None, 0, 0, None),
        record(1_150, 7, 4, None, 0, 1, None),
        "this is not a record".to_owned(),
        record(1_200, 7, 5, None, 0, 0, Some("agent_stop")),
        record(1_200, 7, 6, None, 0, 0, Some("agent_stop")),
        record(2_000, 9, 1, Some(-900), 400, 0, None),
        record(2_050, 9, 2, Some(0), 800, 0, None),
    ]
    .join("\n");

    let summary = summarize(Cursor::new(text)).unwrap();
    assert_eq!(summary.records, 8);
    assert_eq!(summary.malformed_lines, 1);
    assert_eq!(summary.malformed_line_numbers, vec![5]);

    let car7 = &summary.cars[&7];
    assert_eq!(car7.records, 6);
    assert_eq!(car7.duration_ms(), 200);
    assert_eq!(car7.running_snapshots, 4);
    assert_eq!(car7.line_lost_snapshots, 3);
    assert_eq!(car7.line_lost_episodes, 1);
    assert_eq!(car7.stop_commands, 1);
    // Two stopped snapshots with the same reason are one episode.
    assert_eq!(car7.stop_episodes.get("agent_stop"), Some(&1));
    assert_eq!(car7.commanded_speed_counts.get(&800), Some(&1));
    assert_eq!(car7.commanded_speed_counts.get(&0), Some(&5));
    assert_eq!(car7.gaps.count, 5);
    assert_eq!(car7.gaps.min_ms, Some(0));
    assert_eq!(car7.gaps.max_ms, 50);
    assert_eq!(car7.gaps.over_threshold, 0);

    let car9 = &summary.cars[&9];
    assert_eq!(car9.records, 2);
    assert_eq!(car9.mean_commanded_speed(), Some(600.0));

    let rendered = format_summary(&summary);
    assert!(rendered.contains("car 7:"), "{rendered}");
    assert!(rendered.contains("car 9:"), "{rendered}");
    assert!(rendered.contains("malformed at line(s): 5"), "{rendered}");
    assert!(rendered.contains("agent_stopx1"), "{rendered}");
}
