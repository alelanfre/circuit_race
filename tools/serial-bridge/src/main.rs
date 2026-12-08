//! Serial bridge: car (USB serial) <-> Decision API (HTTP), for bench tests
//! before the WiFi client exists.
//!
//! Reads `S {CarState}` lines from the car's serial port, POSTs each one to
//! `/v1/decide`, and writes the reply back as `C {Command}`. Every other line
//! is a human log line and is printed as `[car] ...`. Every 5 s it prints how
//! many states were relayed, HTTP errors and the round-trip latency.
//!
//! Usage (flash the firmware with `--features serial-agent` first):
//!
//! ```text
//! cargo run -p serial-bridge --release -- --port COM4 --api 127.0.0.1:8080 [--seconds 60]
//! ```

use std::io::{Read, Write};
use std::net::SocketAddr;
use std::process::ExitCode;
use std::time::{Duration, Instant};

use serial_bridge::{http_post_json, LatencyStats, LineSplitter, COMMAND_PREFIX, STATE_PREFIX};

/// Serial speed: the firmware logs at 115200 8N1 (esp-println default).
const DEFAULT_BAUD: u32 = 115_200;
/// HTTP timeout: a reply later than this is useless to a 50 ms control loop.
const HTTP_TIMEOUT: Duration = Duration::from_millis(200);
/// Longest serial line accepted (a v2 CarState is at most 308 bytes).
const LINE_MAX: usize = 1024;
/// Statistics period.
const REPORT_EVERY: Duration = Duration::from_secs(5);

struct Args {
    port: String,
    baud: u32,
    api: SocketAddr,
    seconds: Option<u64>,
}

fn parse_args() -> Result<Args, String> {
    let mut port = None;
    let mut baud = DEFAULT_BAUD;
    let mut api: SocketAddr = "127.0.0.1:8080".parse().map_err(|e| format!("{e}"))?;
    let mut seconds = None;
    let mut it = std::env::args().skip(1);
    while let Some(a) = it.next() {
        let mut value = || it.next().ok_or_else(|| format!("missing value for {a}"));
        match a.as_str() {
            "--port" => port = Some(value()?),
            "--baud" => baud = value()?.parse().map_err(|e| format!("--baud: {e}"))?,
            "--api" => api = value()?.parse().map_err(|e| format!("--api: {e}"))?,
            "--seconds" => seconds = Some(value()?.parse().map_err(|e| format!("--seconds: {e}"))?),
            other => return Err(format!("unknown argument {other}")),
        }
    }
    Ok(Args {
        port: port.ok_or("--port is required (e.g. --port COM4)")?,
        baud,
        api,
        seconds,
    })
}

fn main() -> ExitCode {
    let args = match parse_args() {
        Ok(a) => a,
        Err(e) => {
            eprintln!("error: {e}\nusage: serial-bridge --port COM4 [--baud 115200] [--api 127.0.0.1:8080] [--seconds N]");
            return ExitCode::from(2);
        }
    };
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
    let _ = port.write_data_terminal_ready(false);
    let _ = port.write_request_to_send(false);
    println!(
        "bridge: {} @ {} baud <-> http://{}/v1/decide",
        args.port, args.baud, args.api
    );

    let start = Instant::now();
    let mut last_report = Instant::now();
    let mut splitter = LineSplitter::new(LINE_MAX);
    let mut latency = LatencyStats::default();
    let (mut relayed, mut http_errors, mut rejected) = (0u64, 0u64, 0u64);
    let mut buf = [0u8; 512];
    loop {
        if args
            .seconds
            .is_some_and(|s| start.elapsed() >= Duration::from_secs(s))
        {
            break;
        }
        let n = match port.read(&mut buf) {
            Ok(n) => n,
            Err(e) if e.kind() == std::io::ErrorKind::TimedOut => 0,
            Err(e) => {
                eprintln!("error: serial read: {e}");
                return ExitCode::from(1);
            }
        };
        for line in splitter.push(&buf[..n]) {
            let Some(json) = line.strip_prefix(STATE_PREFIX) else {
                println!("[car] {line}");
                continue;
            };
            let t0 = Instant::now();
            match http_post_json(args.api, "/v1/decide", json.as_bytes(), HTTP_TIMEOUT) {
                Ok(reply) if reply.status == 200 => {
                    latency.record(t0.elapsed().as_micros() as u64);
                    let mut out = Vec::with_capacity(reply.body.len() + 3);
                    out.extend_from_slice(COMMAND_PREFIX.as_bytes());
                    out.extend_from_slice(&reply.body);
                    out.push(b'\n');
                    if let Err(e) = port.write_all(&out) {
                        eprintln!("error: serial write: {e}");
                        return ExitCode::from(1);
                    }
                    relayed += 1;
                }
                Ok(reply) => {
                    rejected += 1;
                    eprintln!(
                        "api {}: {}",
                        reply.status,
                        String::from_utf8_lossy(&reply.body)
                    );
                }
                Err(e) => {
                    http_errors += 1;
                    eprintln!("api error: {e}");
                }
            }
        }
        if last_report.elapsed() >= REPORT_EVERY {
            report(&latency, relayed, rejected, http_errors);
            latency.clear();
            last_report = Instant::now();
        }
    }
    report(&latency, relayed, rejected, http_errors);
    ExitCode::SUCCESS
}

fn report(latency: &LatencyStats, relayed: u64, rejected: u64, http_errors: u64) {
    match latency.summary() {
        Some((mean, p95, max)) => println!(
            "stats: relayed={relayed} rejected={rejected} http_errors={http_errors} window={} latency_us mean={mean} p95={p95} max={max}",
            latency.count()
        ),
        None => println!(
            "stats: relayed={relayed} rejected={rejected} http_errors={http_errors} window=0 (no states received)"
        ),
    }
}
