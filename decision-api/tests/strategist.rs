//! Strategist tests against a mock OpenRouter server (axum on 127.0.0.1:0).
//! No request ever leaves the machine.

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, RwLock};
use std::time::{Duration, Instant};

use axum::extract::State;
use axum::http::{HeaderMap, StatusCode};
use axum::response::{IntoResponse, Response};
use axum::routing::post;
use axum::{Json, Router};
use decision_api::policy::PolicyParams;
use decision_api::strategist::{self, Outcome, StrategistConfig, StrategistError, WindowBuffer};
use decision_api::telemetry::TelemetryWindow;
use decision_api::SharedParams;
use serde_json::{json, Value};

/// Distinctive fake key: must reach the header and nothing else.
const KEY: &str = "sk-or-test-SECRET-4242";

/// What the mock answers.
#[derive(Clone)]
enum Reply {
    /// HTTP 200 with this `message.content`.
    Content(String),
    /// HTTP 200 with this Decisions response body (raw, may be malformed).
    Decisions(String),
    /// HTTP 500.
    ServerError,
    /// Sleep this long, then answer a valid proposal.
    Slow(Duration),
}

#[derive(Clone)]
struct Mock {
    reply: Reply,
    hits: Arc<AtomicUsize>,
    decisions_hits: Arc<AtomicUsize>,
    auth: Arc<Mutex<Option<String>>>,
    body: Arc<Mutex<Option<Value>>>,
}

async fn completions(
    State(mock): State<Mock>,
    headers: HeaderMap,
    Json(body): Json<Value>,
) -> Response {
    mock.hits.fetch_add(1, Ordering::SeqCst);
    *mock.auth.lock().unwrap() = headers
        .get("authorization")
        .map(|v| v.to_str().unwrap().to_owned());
    *mock.body.lock().unwrap() = Some(body);
    let content = match mock.reply {
        Reply::Content(c) => c,
        Reply::Decisions(_) => return StatusCode::NOT_FOUND.into_response(),
        Reply::ServerError => return StatusCode::INTERNAL_SERVER_ERROR.into_response(),
        Reply::Slow(d) => {
            tokio::time::sleep(d).await;
            r#"{"fast_speed":900,"slow_speed":500,"center_band":300}"#.to_owned()
        }
    };
    Json(json!({"choices": [{"message": {"role": "assistant", "content": content}}]}))
        .into_response()
}

async fn decisions(
    State(mock): State<Mock>,
    headers: HeaderMap,
    Json(body): Json<Value>,
) -> Response {
    mock.decisions_hits.fetch_add(1, Ordering::SeqCst);
    *mock.auth.lock().unwrap() = headers
        .get("authorization")
        .map(|v| v.to_str().unwrap().to_owned());
    *mock.body.lock().unwrap() = Some(body);
    match mock.reply {
        Reply::Decisions(raw) => {
            (StatusCode::OK, [("content-type", "application/json")], raw).into_response()
        }
        Reply::ServerError => StatusCode::INTERNAL_SERVER_ERROR.into_response(),
        Reply::Slow(d) => {
            tokio::time::sleep(d).await;
            (
                StatusCode::OK,
                [("content-type", "application/json")],
                valid_decisions_body(),
            )
                .into_response()
        }
        Reply::Content(_) => StatusCode::NOT_FOUND.into_response(),
    }
}

/// A fully stable, low-risk Decisions response with usage cost.
fn valid_decisions_body() -> String {
    json!({
        "id": "gen-dec-test",
        "model": "typesafe/jev-1.14",
        "provider": "TypeSafe",
        "answers": {
            "stability": {"type": "score", "score": 2.0, "confidence": 0.95,
                "probabilities": {"0": 0.0, "1": 0.0, "2": 1.0}},
            "caution": {"type": "score", "score": 0.0, "confidence": 0.95,
                "probabilities": {"0": 1.0, "1": 0.0, "2": 0.0}},
            "regime": {"type": "choice", "choice": "stable_fast", "confidence": 0.95,
                "probabilities": {"stable_fast": 0.95, "balanced": 0.05,
                    "unstable_slow": 0.0, "line_losing": 0.0}},
            "line_loss_risk": {"type": "noul", "noul": 0.05, "confidence": 0.95}
        },
        "usage": {"input_tokens": 200, "output_tokens": 0, "cost": 0.00004}
    })
    .to_string()
}

/// Start the mock and return it with a config pointing to it.
async fn start(reply: Reply) -> (Mock, StrategistConfig) {
    let mock = Mock {
        reply,
        hits: Arc::default(),
        decisions_hits: Arc::default(),
        auth: Arc::default(),
        body: Arc::default(),
    };
    let app = Router::new()
        .route("/api/v1/chat/completions", post(completions))
        .route("/api/alpha/decisions", post(decisions))
        .with_state(mock.clone());
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    tokio::spawn(async move { axum::serve(listener, app).await.unwrap() });
    let mut cfg = StrategistConfig::new(KEY);
    cfg.base_url = format!("http://{addr}/api/v1");
    cfg.timeout = Duration::from_millis(300);
    (mock, cfg)
}

/// Like [`start`], with the Decisions backend selected.
async fn start_decisions(reply: Reply) -> (Mock, StrategistConfig) {
    let (mock, mut cfg) = start(reply).await;
    cfg.backend = strategist::StrategistBackend::Decisions;
    (mock, cfg)
}

fn window(running: u64) -> TelemetryWindow {
    TelemetryWindow {
        decisions: running + 5,
        running_snapshots: running,
        line_lost_snapshots: 2,
        stop_commands: 0,
        mean_abs_line_position: Some(180),
        mean_speed: Some(640),
    }
}

fn shared() -> SharedParams {
    Arc::new(RwLock::new(PolicyParams::default()))
}

async fn run(cfg: &StrategistConfig, params: &SharedParams) -> Result<Outcome, StrategistError> {
    let client = strategist::client(cfg).unwrap();
    strategist::run_once(&client, cfg, params, window(100)).await
}

fn current(params: &SharedParams) -> PolicyParams {
    *params.read().unwrap()
}

/// The key must not appear in any text we produce about an error.
fn assert_no_key(err: &StrategistError) {
    for text in [err.to_string(), format!("{err:?}")] {
        assert!(!text.contains(KEY), "key leaked: {text}");
        assert!(!text.contains("SECRET"), "key leaked: {text}");
    }
}

#[tokio::test]
async fn success_updates_params_and_sends_key_and_model() {
    let (mock, cfg) = start(Reply::Content(
        r#"{"fast_speed":900,"slow_speed":450,"center_band":300,"derivative_gain":150}"#.into(),
    ))
    .await;
    let params = shared();
    let outcome = run(&cfg, &params).await.unwrap();
    let expected = PolicyParams {
        fast_speed: 900,
        slow_speed: 450,
        center_band: 300,
        lost_line_stop_after: 3,
        derivative_gain: 150,
    };
    assert_eq!(
        outcome,
        Outcome::Updated {
            old: PolicyParams::default(),
            new: expected
        }
    );
    assert_eq!(current(&params), expected);
    assert_eq!(
        mock.auth.lock().unwrap().as_deref(),
        Some(format!("Bearer {KEY}").as_str())
    );
    let body = mock.body.lock().unwrap().clone().unwrap();
    assert_eq!(body["model"], strategist::DEFAULT_MODEL);
    assert_eq!(body["messages"][0]["role"], "system");
    let user = body["messages"][1]["content"].as_str().unwrap();
    assert!(user.contains("running_snapshots"), "{user}");
    assert!(!body.to_string().contains(KEY), "key in body");
}

#[tokio::test]
async fn out_of_range_values_are_clamped() {
    let (_mock, cfg) = start(Reply::Content(
        r#"{"fast_speed":2500,"slow_speed":3000,"center_band":5,"derivative_gain":9999}"#.into(),
    ))
    .await;
    let params = shared();
    run(&cfg, &params).await.unwrap();
    let p = current(&params);
    assert_eq!(
        (p.fast_speed, p.slow_speed, p.center_band, p.derivative_gain),
        (900, 900, 50, 300)
    );
    assert!(p.is_valid());
}

#[tokio::test]
async fn json_wrapped_in_text_still_parses() {
    let (_mock, cfg) = start(Reply::Content(
        "Here you go:\n```json\n{\"fast_speed\": 700, \"slow_speed\": 350, \"center_band\": 200}\n```".into(),
    ))
    .await;
    let params = shared();
    run(&cfg, &params).await.unwrap();
    let p = current(&params);
    assert_eq!((p.fast_speed, p.slow_speed, p.center_band), (700, 350, 200));
    // No derivative_gain in the answer: the current (default) gain stays.
    assert_eq!(p.derivative_gain, PolicyParams::default().derivative_gain);
}

#[tokio::test]
async fn invalid_json_keeps_old_params() {
    for content in ["I think you should go faster.", r#"{"fast_speed": 900}"#] {
        let (_mock, cfg) = start(Reply::Content(content.into())).await;
        let params = shared();
        let err = run(&cfg, &params).await.unwrap_err();
        assert!(matches!(err, StrategistError::BadResponse(_)), "{err}");
        assert_no_key(&err);
        assert_eq!(current(&params), PolicyParams::default());
    }
}

#[tokio::test]
async fn http_500_keeps_old_params() {
    let (_mock, cfg) = start(Reply::ServerError).await;
    let params = shared();
    let err = run(&cfg, &params).await.unwrap_err();
    assert!(matches!(err, StrategistError::Status(500)), "{err}");
    assert_no_key(&err);
    assert_eq!(current(&params), PolicyParams::default());
}

#[tokio::test]
async fn timeout_keeps_old_params() {
    let (_mock, cfg) = start(Reply::Slow(Duration::from_secs(3))).await;
    let params = shared();
    let err = run(&cfg, &params).await.unwrap_err();
    assert!(
        matches!(&err, StrategistError::Transport(e) if e.is_timeout()),
        "{err}"
    );
    assert_no_key(&err);
    assert_eq!(current(&params), PolicyParams::default());
}

#[tokio::test]
async fn unreachable_server_error_has_no_key() {
    let mut cfg = StrategistConfig::new(KEY);
    // Port 9 on loopback: nothing listens there, the connection is refused.
    cfg.base_url = "http://127.0.0.1:9/api/v1".into();
    cfg.timeout = Duration::from_millis(500);
    let params = shared();
    let err = run(&cfg, &params).await.unwrap_err();
    assert_no_key(&err);
    assert_eq!(current(&params), PolicyParams::default());
}

#[tokio::test]
async fn oversized_response_with_length_is_rejected() {
    // Valid JSON, but the body (with its Content-Length) exceeds the cap.
    let padding = " ".repeat(strategist::MAX_RESPONSE_BYTES);
    let content = format!(r#"{{"fast_speed":850,"slow_speed":400,"center_band":250}}{padding}"#);
    let (_mock, cfg) = start(Reply::Content(content)).await;
    let params = shared();
    let err = run(&cfg, &params).await.unwrap_err();
    assert!(
        matches!(err, StrategistError::BadResponse("response too large")),
        "{err}"
    );
    assert_eq!(current(&params), PolicyParams::default());
}

#[tokio::test]
async fn oversized_chunked_response_is_rejected() {
    use tokio::io::{AsyncReadExt, AsyncWriteExt};

    // Raw HTTP/1.1 server: chunked body, no Content-Length, 128 x 1 KiB.
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    tokio::spawn(async move {
        let (mut sock, _) = listener.accept().await.unwrap();
        let mut buf = vec![0u8; 16 * 1024];
        let _ = sock.read(&mut buf).await;
        let head = "HTTP/1.1 200 OK\r\ncontent-type: application/json\r\ntransfer-encoding: chunked\r\n\r\n";
        if sock.write_all(head.as_bytes()).await.is_err() {
            return;
        }
        let chunk = format!("400\r\n{}\r\n", " ".repeat(1024));
        for _ in 0..128 {
            if sock.write_all(chunk.as_bytes()).await.is_err() {
                return; // client gave up: expected
            }
        }
        let _ = sock.write_all(b"0\r\n\r\n").await;
    });
    let mut cfg = StrategistConfig::new(KEY);
    cfg.base_url = format!("http://{addr}/api/v1");
    cfg.timeout = Duration::from_secs(2);
    let params = shared();
    let err = run(&cfg, &params).await.unwrap_err();
    assert!(
        matches!(err, StrategistError::BadResponse("response too large")),
        "{err}"
    );
    assert_no_key(&err);
    assert_eq!(current(&params), PolicyParams::default());
}

#[tokio::test]
async fn window_without_running_makes_no_request() {
    let (mock, cfg) = start(Reply::Content("{}".into())).await;
    let params = shared();
    let client = strategist::client(&cfg).unwrap();
    let outcome = strategist::run_once(&client, &cfg, &params, window(0))
        .await
        .unwrap();
    assert_eq!(outcome, Outcome::Skipped);
    assert_eq!(mock.hits.load(Ordering::SeqCst), 0);
    assert_eq!(current(&params), PolicyParams::default());
}

#[tokio::test]
async fn updated_params_drive_the_router() {
    use axum::body::Body;
    use axum::http::Request;
    use http_body_util::BodyExt;
    use tower::ServiceExt;

    let (router, params, telemetry) = decision_api::app_with_handles();
    *params.write().unwrap() = PolicyParams {
        fast_speed: 850,
        ..PolicyParams::default()
    };
    let state = r#"{"version":3,"car_id":7,"seq":1,"uptime_ms":1,"state":"running","stop_reason":null,"watchdog":"fresh","calibrated":true,"line_position":0,"sensors":[0,0,900,0,0],"sensor_count":5,"speed":600,"last_cmd_seq":null,"battery_mv":null}"#;
    let req = Request::post("/v1/decide")
        .header("content-type", "application/json")
        .body(Body::from(state))
        .unwrap();
    let res = router.oneshot(req).await.unwrap();
    assert_eq!(res.status(), StatusCode::OK);
    let body = res.into_body().collect().await.unwrap().to_bytes();
    let cmd: Value = serde_json::from_slice(&body).unwrap();
    assert_eq!(cmd["speed"], 850);
    let w = telemetry.lock().unwrap().take();
    assert_eq!((w.decisions, w.running_snapshots), (1, 1));
    assert_eq!(w.mean_speed, Some(600));
}

#[tokio::test]
async fn single_running_snapshot_makes_no_request() {
    // Below MIN_RUNNING_SNAPSHOTS the window is buffered, not sent: one
    // snapshot must not retune the policy.
    let (mock, cfg) = start(Reply::Content("{}".into())).await;
    let params = shared();
    let client = strategist::client(&cfg).unwrap();
    let mut buffer = WindowBuffer::new();
    let outcome = strategist::run_buffered(
        &client,
        &cfg,
        &params,
        &mut buffer,
        window(1),
        Instant::now(),
    )
    .await
    .unwrap();
    assert_eq!(outcome, Outcome::Skipped);
    assert_eq!(mock.hits.load(Ordering::SeqCst), 0);
    assert_eq!(current(&params), PolicyParams::default());
    // run_once alone enforces the same threshold.
    let outcome = strategist::run_once(&client, &cfg, &params, window(1))
        .await
        .unwrap();
    assert_eq!(outcome, Outcome::Skipped);
    assert_eq!(mock.hits.load(Ordering::SeqCst), 0);
}

#[tokio::test]
async fn failed_call_window_is_included_in_next_attempt() {
    // HTTP 500 must not consume the window: the next successful call's
    // telemetry includes the failed attempt's counts.
    let (_mock, cfg) = start(Reply::ServerError).await;
    let params = shared();
    let client = strategist::client(&cfg).unwrap();
    let mut buffer = WindowBuffer::new();
    let err = strategist::run_buffered(
        &client,
        &cfg,
        &params,
        &mut buffer,
        window(50),
        Instant::now(),
    )
    .await
    .unwrap_err();
    assert!(matches!(err, StrategistError::Status(500)), "{err}");
    assert_eq!(current(&params), PolicyParams::default());

    let (mock, cfg) = start(Reply::Content(
        r#"{"fast_speed":850,"slow_speed":450,"center_band":300}"#.into(),
    ))
    .await;
    let client = strategist::client(&cfg).unwrap();
    let outcome = strategist::run_buffered(
        &client,
        &cfg,
        &params,
        &mut buffer,
        window(50),
        Instant::now(),
    )
    .await
    .unwrap();
    assert!(matches!(outcome, Outcome::Updated { .. }));
    let body = mock.body.lock().unwrap().clone().unwrap();
    let user: Value =
        serde_json::from_str(body["messages"][1]["content"].as_str().unwrap()).unwrap();
    assert_eq!(user["telemetry"]["running_snapshots"], 100);
    assert_eq!(user["telemetry"]["decisions"], 110);
}

#[tokio::test]
async fn decisions_success_maps_judgments_and_sends_typed_questions() {
    let (mock, cfg) = start_decisions(Reply::Decisions(valid_decisions_body())).await;
    let params = shared();
    let outcome = run(&cfg, &params).await.unwrap();
    // Stable/low-risk targets 900/450/400/100, one call steps <= 50.
    let expected = PolicyParams {
        fast_speed: 850,
        slow_speed: 450,
        center_band: 300,
        lost_line_stop_after: 3,
        derivative_gain: 100,
    };
    assert_eq!(
        outcome,
        Outcome::Updated {
            old: PolicyParams::default(),
            new: expected
        }
    );
    assert_eq!(current(&params), expected);
    assert_eq!(
        mock.hits.load(Ordering::SeqCst),
        0,
        "chat endpoint untouched"
    );
    assert_eq!(mock.decisions_hits.load(Ordering::SeqCst), 1);
    assert_eq!(
        mock.auth.lock().unwrap().as_deref(),
        Some(format!("Bearer {KEY}").as_str())
    );
    let body = mock.body.lock().unwrap().clone().unwrap();
    assert_eq!(body["model"], strategist::DEFAULT_DECISIONS_MODEL);
    assert_eq!(body["questions"]["stability"]["type"], "score");
    assert_eq!(body["questions"]["caution"]["type"], "score");
    assert_eq!(body["questions"]["regime"]["type"], "choice");
    assert_eq!(body["questions"]["line_loss_risk"]["type"], "noul");
    let state = body["state"].as_str().unwrap();
    assert!(state.contains("running_snapshots=100"), "{state}");
    assert!(!body.to_string().contains(KEY), "key in body");
}

#[tokio::test]
async fn decisions_default_backend_is_still_chat() {
    // No backend selection: the chat endpoint is used, Decisions is not.
    let (mock, cfg) = start(Reply::Content(
        r#"{"fast_speed":850,"slow_speed":450,"center_band":300}"#.into(),
    ))
    .await;
    assert_eq!(cfg.backend, strategist::StrategistBackend::Chat);
    let params = shared();
    run(&cfg, &params).await.unwrap();
    assert_eq!(mock.hits.load(Ordering::SeqCst), 1);
    assert_eq!(mock.decisions_hits.load(Ordering::SeqCst), 0);
}

#[tokio::test]
async fn decisions_refusal_and_missing_answer_keep_old_params() {
    for mutate in ["refusal", "missing"] {
        let mut body: Value = serde_json::from_str(&valid_decisions_body()).unwrap();
        if mutate == "refusal" {
            body["answers"]["stability"] = json!({"type": "refusal"});
        } else {
            body["answers"].as_object_mut().unwrap().remove("regime");
        }
        let (_mock, cfg) = start_decisions(Reply::Decisions(body.to_string())).await;
        let params = shared();
        let err = run(&cfg, &params).await.unwrap_err();
        assert!(matches!(err, StrategistError::BadResponse(_)), "{err}");
        assert_no_key(&err);
        assert_eq!(current(&params), PolicyParams::default(), "{mutate}");
    }
}

#[tokio::test]
async fn decisions_out_of_range_score_is_clamped() {
    let mut body: Value = serde_json::from_str(&valid_decisions_body()).unwrap();
    body["answers"]["stability"]["score"] = json!(99.0);
    body["answers"]["caution"]["score"] = json!(-3.0);
    let (_mock, cfg) = start_decisions(Reply::Decisions(body.to_string())).await;
    let params = shared();
    run(&cfg, &params).await.unwrap();
    // Clamped to the scale, so the same step as the valid stable case.
    assert_eq!(current(&params).fast_speed, 850);
    assert!(current(&params).is_valid());
}

#[tokio::test]
async fn decisions_http_500_and_malformed_json_keep_old_params() {
    let (_mock, cfg) = start_decisions(Reply::ServerError).await;
    let params = shared();
    let err = run(&cfg, &params).await.unwrap_err();
    assert!(matches!(err, StrategistError::Status(500)), "{err}");
    assert_no_key(&err);
    assert_eq!(current(&params), PolicyParams::default());

    let (_mock, cfg) = start_decisions(Reply::Decisions("not json {".into())).await;
    let params = shared();
    let err = run(&cfg, &params).await.unwrap_err();
    assert!(matches!(err, StrategistError::BadResponse(_)), "{err}");
    assert_no_key(&err);
    assert_eq!(current(&params), PolicyParams::default());
}

#[tokio::test]
async fn decisions_timeout_keeps_old_params() {
    let (_mock, cfg) = start_decisions(Reply::Slow(Duration::from_secs(3))).await;
    let params = shared();
    let err = run(&cfg, &params).await.unwrap_err();
    assert!(
        matches!(&err, StrategistError::Transport(e) if e.is_timeout()),
        "{err}"
    );
    assert_no_key(&err);
    assert_eq!(current(&params), PolicyParams::default());
}
