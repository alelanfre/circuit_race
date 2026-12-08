//! Serial bridge: car (USB serial) <-> Decision API (HTTP), for bench tests
//! before the WiFi client exists.
//!
//! Reads `S {CarState}` lines from the car's serial port, POSTs the newest
//! one of each batch to `/v1/decide`, and writes the reply back as
//! `C {Command}`. Every other line is a human log line and is printed as
//! `[car] ...`. Every 5 s it prints how many states were relayed, how many
//! were superseded/stale/rejected, HTTP errors and the round-trip latency.
//!
//! A reply is written to the car only if it echoes the sent state's `seq`,
//! is a valid single-line command within the car's line buffer, is at most
//! `MAX_REPLY_AGE` old, and no newer state arrived while it was fetched
//! (the port is drained once after each exchange to check). Stale replies
//! are discarded, never relayed late: the car's watchdog handles a missed
//! cycle fail-safe.
//!
//! If `DECISION_API_TOKEN` is set (the same variable the Decision API
//! reads), it is sent as `Authorization: Bearer <token>`; it is never
//! printed.
//!
//! Usage (flash the firmware with `--features serial-agent` first):
//!
//! ```text
//! cargo run -p serial-bridge --release -- --port COM4 --api 127.0.0.1:8080 [--seconds 60]
//! ```

use std::io::{Read, Write};
use std::process::ExitCode;
use std::time::{Duration, Instant};

use serial_bridge::{
    coalesce_batch, http_post_json, parse_args, reply_still_fresh, token_from_env_value,
    validate_command_body, Batch, LatencyStats, LineSplitter, StateLine, COMMAND_PREFIX,
    MAX_REPLY_AGE, TOKEN_ENV,
};

/// HTTP exchange deadline: a reply older than `MAX_REPLY_AGE` is discarded
/// anyway, so the exchange gets exactly that budget, no more.
const HTTP_TIMEOUT: Duration = MAX_REPLY_AGE;
/// Longest serial line accepted (a v2 CarState is at most 308 bytes).
const LINE_MAX: usize = 1024;
/// Statistics period.
const REPORT_EVERY: Duration = Duration::from_secs(5);

/// Counters for the periodic report.
#[derive(Default)]
struct Stats {
    relayed: u64,
    rejected: u64,
    http_errors: u64,
    /// States superseded by a newer one before being relayed.
    superseded: u64,
    /// Replies discarded for age or because a newer state arrived.
    stale: u64,
}

fn main() -> ExitCode {
    let args = match parse_args(std::env::args().skip(1)) {
        Ok(a) => a,
        Err(e) => {
            eprintln!("error: {e}\nusage: serial-bridge --port COM4 [--baud 115200] [--api 127.0.0.1:8080] [--seconds N]");
            return ExitCode::from(2);
        }
    };
    let token = match std::env::var_os(TOKEN_ENV) {
        Some(raw) => match raw.into_string() {
            Ok(raw) => match token_from_env_value(Some(raw)) {
                Ok(token) => token,
                Err(e) => {
                    eprintln!("error: {e}");
                    return ExitCode::from(2);
                }
            },
            Err(_) => {
                eprintln!("error: {TOKEN_ENV} is set but not valid UTF-8");
                return ExitCode::from(2);
            }
        },
        None => None,
    };
    if token.as_ref().is_some_and(|t| t.len() < 16) {
        eprintln!(
            "warning: {TOKEN_ENV} is shorter than 16 bytes; the Decision API refuses to start with such a token"
        );
    }
    let mut port = match serialport::new(&args.port, args.baud)
        .timeout(Duration::from_millis(5))
        .open()
    {
        Ok(p) => p,
        Err(e) => {
            eprintln!("error: cannot open {}: {e}", args.port);
            return ExitCode::from(1);
        }
    };
    // Keep DTR/RTS released: on the DevKit they drive EN/BOOT (reset).
    // A failure is logged, not swallowed: if the lines stay asserted the
    // board may be held in reset and the bridge would look merely silent.
    if let Err(e) = port.write_data_terminal_ready(false) {
        eprintln!("warning: cannot release DTR on {}: {e}", args.port);
    }
    if let Err(e) = port.write_request_to_send(false) {
        eprintln!("warning: cannot release RTS on {}: {e}", args.port);
    }
    println!(
        "bridge: {} @ {} baud <-> http://{}/v1/decide token={}",
        args.port,
        args.baud,
        args.api,
        if token.is_some() { "set" } else { "unset" }
    );

    let start = Instant::now();
    let mut last_report = Instant::now();
    let mut splitter = LineSplitter::new(LINE_MAX);
    let mut latency = LatencyStats::default();
    let mut stats = Stats::default();
    // A state that arrived while the previous reply was being fetched: it
    // superseded that reply and is relayed next, without waiting for more
    // serial input first.
    let mut pending: Option<(StateLine, Instant)> = None;
    let mut buf = [0u8; 512];

    loop {
        if args
            .seconds
            .is_some_and(|s| start.elapsed() >= Duration::from_secs(s))
        {
            break;
        }
        let (state, received_at) = match pending.take() {
            Some(pending) => pending,
            None => match read_batch(&mut port, &mut splitter, &mut buf, &mut stats) {
                Ok(Some(state)) => state,
                Ok(None) => {
                    if last_report.elapsed() >= REPORT_EVERY {
                        report(&latency, &stats, splitter.dropped_overlong());
                        latency.clear();
                        last_report = Instant::now();
                    }
                    continue;
                }
                Err(code) => return code,
            },
        };

        // Already too old to relay (e.g. it waited behind a slow batch):
        // do not even ask the API about it.
        if received_at.elapsed() > MAX_REPLY_AGE {
            stats.stale += 1;
            continue;
        }
        let t0 = Instant::now();
        let budget = HTTP_TIMEOUT.saturating_sub(received_at.elapsed());
        let reply = http_post_json(
            args.api,
            "/v1/decide",
            state.json.as_bytes(),
            token.as_deref(),
            budget,
        );
        // Drain the port once before deciding: a state that arrived during
        // the exchange supersedes this reply. The drain batch's own newest
        // state becomes pending; its logs are printed now.
        let newer = match read_batch(&mut port, &mut splitter, &mut buf, &mut stats) {
            Ok(newer) => newer,
            Err(code) => return code,
        };
        let newer_arrived = newer.is_some();
        if newer_arrived {
            pending = newer;
        }

        match reply {
            Ok(reply) if reply.status == 200 => {
                if !reply_still_fresh(received_at.elapsed(), newer_arrived) {
                    stats.stale += 1;
                    continue;
                }
                match validate_command_body(&reply.body, state.seq) {
                    Ok(_) => {
                        latency.record(t0.elapsed().as_micros() as u64);
                        let mut out = Vec::with_capacity(reply.body.len() + 3);
                        out.extend_from_slice(COMMAND_PREFIX.as_bytes());
                        out.extend_from_slice(&reply.body);
                        out.push(b'\n');
                        if let Err(e) = port.write_all(&out) {
                            eprintln!("error: serial write: {e}");
                            return ExitCode::from(1);
                        }
                        stats.relayed += 1;
                    }
                    Err(e) => {
                        stats.rejected += 1;
                        eprintln!("api reply rejected: {e}");
                    }
                }
            }
            Ok(reply) => {
                stats.rejected += 1;
                eprintln!(
                    "api {}: {}",
                    reply.status,
                    String::from_utf8_lossy(&reply.body)
                );
            }
            Err(e) => {
                stats.http_errors += 1;
                eprintln!("api error: {e}");
            }
        }
        if last_report.elapsed() >= REPORT_EVERY {
            report(&latency, &stats, splitter.dropped_overlong());
            latency.clear();
            last_report = Instant::now();
        }
    }
    report(&latency, &stats, splitter.dropped_overlong());
    ExitCode::SUCCESS
}

/// Read one chunk from the port, print its log lines, fold its counters
/// into `stats`, and return the batch's newest state with its arrival
/// time. `Ok(None)` means the read timed out or the batch held no usable
/// state. A partial state line split across reads is not visible yet: the
/// reply to the previous state may still be relayed, which the car's own
/// seq/age rules bound.
fn read_batch(
    port: &mut Box<dyn serialport::SerialPort>,
    splitter: &mut LineSplitter,
    buf: &mut [u8],
    stats: &mut Stats,
) -> Result<Option<(StateLine, Instant)>, ExitCode> {
    let n = match port.read(buf) {
        Ok(n) => n,
        Err(e) if e.kind() == std::io::ErrorKind::TimedOut => 0,
        Err(e) => {
            eprintln!("error: serial read: {e}");
            return Err(ExitCode::from(1));
        }
    };
    let received_at = Instant::now();
    let Batch {
        logs,
        latest_state,
        superseded,
        invalid_states,
    } = coalesce_batch(splitter.push(&buf[..n]));
    for line in logs {
        println!("[car] {line}");
    }
    stats.superseded += superseded;
    stats.rejected += invalid_states;
    Ok(latest_state.map(|state| (state, received_at)))
}

fn report(latency: &LatencyStats, stats: &Stats, dropped_overlong: u64) {
    let counters = format!(
        "relayed={} rejected={} http_errors={} superseded={} stale={} overlong_dropped={}",
        stats.relayed,
        stats.rejected,
        stats.http_errors,
        stats.superseded,
        stats.stale,
        dropped_overlong
    );
    match latency.summary() {
        Some((mean, p95, max)) => println!(
            "stats: {counters} window={} latency_us mean={mean} p95={p95} max={max}",
            latency.count()
        ),
        None => println!("stats: {counters} window=0 (no states received)"),
    }
}
