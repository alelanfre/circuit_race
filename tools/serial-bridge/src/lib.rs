//! Building blocks of the serial bridge (see `main.rs`).
//!
//! Wire format on the car's serial port (115200 8N1), one message per line:
//! - car to PC: `S {CarState json}` (mixed with human log lines);
//! - PC to car: `C {Command json}`.
//!
//! The HTTP side is a minimal HTTP/1.1 client over `std::net::TcpStream`
//! (one connection per request, `Connection: close`): the bridge only talks
//! to the Decision API on the local machine, so no TLS or HTTP library is
//! needed.
//!
//! Safety rules enforced here, before anything is written back to the car:
//! - one exchange has a single total deadline (connect + write + read);
//! - a reply is capped at [`MAX_HTTP_RESPONSE_BYTES`], its `Content-Length`
//!   is respected exactly and chunked framing is rejected explicitly;
//! - a 200 body must be a single-line command JSON that fits the car's
//!   input line buffer and echoes the `seq` of the state that was sent
//!   ([`validate_command_body`]);
//! - within one serial batch only the newest state is relayed
//!   ([`coalesce_batch`]), and a reply older than [`MAX_REPLY_AGE`] or
//!   superseded by a newer state is discarded ([`reply_still_fresh`]).

use std::io::{Read, Write};
use std::net::{SocketAddr, TcpStream};
use std::time::{Duration, Instant};

use circuit_race_core::protocol::Command;

/// Prefix of a car state line (car to PC).
pub const STATE_PREFIX: &str = "S ";
/// Prefix of a command line (PC to car).
pub const COMMAND_PREFIX: &str = "C ";

/// Environment variable holding the optional Decision API token, the same
/// name the API itself reads. The value is sent as
/// `Authorization: Bearer <token>` and is never logged.
pub const TOKEN_ENV: &str = "DECISION_API_TOKEN";

/// Longest command line the car accepts, in bytes: `LINE_MAX` in
/// `firmware/src/agent_client.rs` is `MAX_COMMAND_JSON_LEN + 16` = 64 + 16.
/// The line stored by the car includes the `C ` prefix, so a command body
/// may be at most `AUTO_LINE_MAX - COMMAND_PREFIX.len()` bytes.
pub const AUTO_LINE_MAX: usize = 80;

/// Cap on a whole HTTP reply (head + body). A command reply is a few
/// hundred bytes; anything larger is not the Decision API answering.
pub const MAX_HTTP_RESPONSE_BYTES: usize = 4 * 1024;

/// Oldest reply still written to the car, measured from when the state
/// batch was read: two control periods (2 x 50 ms). The core accepts a
/// speed at most `MAX_CMD_AGE` (3) cycles old; the bridge is stricter so a
/// backed-up relay never feeds the car stale speeds.
pub const MAX_REPLY_AGE: Duration = Duration::from_millis(100);

/// Splits a byte stream into lines (`\n`, optional `\r`), keeping partial
/// lines across reads. Lines longer than `max_len` are dropped whole and
/// counted in [`LineSplitter::dropped_overlong`].
#[derive(Debug)]
pub struct LineSplitter {
    buf: Vec<u8>,
    max_len: usize,
    discarding: bool,
    dropped_overlong: u64,
}

impl LineSplitter {
    /// New splitter; longer lines are dropped.
    pub fn new(max_len: usize) -> Self {
        Self {
            buf: Vec::new(),
            max_len,
            discarding: false,
            dropped_overlong: 0,
        }
    }

    /// Lines dropped whole for exceeding `max_len` since creation.
    pub fn dropped_overlong(&self) -> u64 {
        self.dropped_overlong
    }

    /// Feed bytes; returns the complete lines found (lossy UTF-8).
    pub fn push(&mut self, bytes: &[u8]) -> Vec<String> {
        let mut lines = Vec::new();
        for &b in bytes {
            if b == b'\n' {
                if !self.discarding {
                    let line = self.buf.strip_suffix(b"\r").unwrap_or(&self.buf);
                    lines.push(String::from_utf8_lossy(line).into_owned());
                }
                self.buf.clear();
                self.discarding = false;
            } else if !self.discarding {
                if self.buf.len() < self.max_len {
                    self.buf.push(b);
                } else {
                    self.buf.clear();
                    self.discarding = true;
                    self.dropped_overlong += 1;
                }
            }
        }
        lines
    }
}

/// One car state line, with the `seq` the command reply must echo.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StateLine {
    /// The `CarState` JSON (without the `S ` prefix).
    pub json: String,
    /// `seq` parsed out of the JSON.
    pub seq: u32,
}

/// The result of coalescing one batch of serial lines.
#[derive(Debug, Default, PartialEq, Eq)]
pub struct Batch {
    /// Human log lines, in order.
    pub logs: Vec<String>,
    /// The newest state line of the batch, if any. Older states in the
    /// same batch are never relayed: the car has already moved on.
    pub latest_state: Option<StateLine>,
    /// State lines superseded by a newer one in the same batch.
    pub superseded: u64,
    /// State lines whose `seq` could not be parsed; never relayed, because
    /// the reply's echo could not be verified.
    pub invalid_states: u64,
}

/// Split one batch of serial lines into logs and the single newest state.
pub fn coalesce_batch(lines: Vec<String>) -> Batch {
    let mut batch = Batch::default();
    for line in lines {
        match line.strip_prefix(STATE_PREFIX) {
            Some(json) => {
                if batch.latest_state.is_some() {
                    batch.superseded += 1;
                }
                batch.latest_state = match state_seq(json.as_bytes()) {
                    Some(seq) => Some(StateLine {
                        json: json.to_owned(),
                        seq,
                    }),
                    None => {
                        batch.invalid_states += 1;
                        None
                    }
                };
            }
            None => batch.logs.push(line),
        }
    }
    batch
}

/// The `seq` of a `CarState` JSON body, if it is a JSON object carrying a
/// `seq` in `u32` range. The rest of the state is the API's business: it
/// answers 4xx for fields it rejects, which the bridge counts as rejected.
pub fn state_seq(json: &[u8]) -> Option<u32> {
    let value: serde_json::Value = serde_json::from_slice(json).ok()?;
    u32::try_from(value.get("seq")?.as_u64()?).ok()
}

/// `true` if a reply may still be written to the car: it is at most
/// [`MAX_REPLY_AGE`] old and no newer state arrived while it was fetched.
pub fn reply_still_fresh(age: Duration, newer_state_arrived: bool) -> bool {
    !newer_state_arrived && age <= MAX_REPLY_AGE
}

/// Why a 200 reply body was not relayed to the car. Never carries the body
/// itself, so it is safe to log.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CommandError {
    /// `C ` + body would overflow the car's [`AUTO_LINE_MAX`] line buffer.
    TooLong,
    /// The body contains a line break: it would reach the car as more
    /// than one line, and only the first could be the command.
    NotSingleLine,
    /// Not a command JSON object (missing/wrong-typed fields, trailing
    /// garbage, ...), as the car itself would decode it.
    InvalidJson,
    /// The command does not echo the `seq` of the state that was sent.
    SeqMismatch {
        /// `seq` of the state the bridge sent.
        expected: u32,
        /// `seq` found in the reply body.
        got: u32,
    },
}

impl std::fmt::Display for CommandError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::TooLong => write!(
                f,
                "command body exceeds the car's {AUTO_LINE_MAX}-byte line"
            ),
            Self::NotSingleLine => write!(f, "command body is not a single line"),
            Self::InvalidJson => write!(f, "command body is not valid command JSON"),
            Self::SeqMismatch { expected, got } => {
                write!(f, "command seq {got} does not echo state seq {expected}")
            }
        }
    }
}

/// Validate a 200 reply body before it is written to the car: single line,
/// fits the car's line buffer with the `C ` prefix, parses as a command
/// with nothing trailing, and echoes `expected_seq`.
pub fn validate_command_body(body: &[u8], expected_seq: u32) -> Result<Command, CommandError> {
    if COMMAND_PREFIX.len() + body.len() > AUTO_LINE_MAX {
        return Err(CommandError::TooLong);
    }
    if body.iter().any(|&b| b == b'\n' || b == b'\r') {
        return Err(CommandError::NotSingleLine);
    }
    // serde_json (unlike the car's serde-json-core decoder) rejects
    // trailing data after the object, so `{...}{...}` cannot sneak a
    // second command past the echo check.
    let cmd: Command = serde_json::from_slice(body).map_err(|_| CommandError::InvalidJson)?;
    if cmd.seq != expected_seq {
        return Err(CommandError::SeqMismatch {
            expected: expected_seq,
            got: cmd.seq,
        });
    }
    Ok(cmd)
}

/// The token from a raw [`TOKEN_ENV`] value: `None` if unset or blank
/// (spaces around a real token are trimmed, like the Decision API does).
/// A value that cannot go into an `Authorization` header (inner
/// whitespace or control characters) is an error; the error never
/// contains the token itself.
pub fn token_from_env_value(raw: Option<String>) -> Result<Option<String>, String> {
    let token = raw.map(|t| t.trim().to_owned()).filter(|t| !t.is_empty());
    if token.as_ref().is_some_and(|t| {
        t.bytes()
            .any(|b| b.is_ascii_whitespace() || b.is_ascii_control())
    }) {
        return Err(format!(
            "{TOKEN_ENV} contains whitespace or control characters and cannot be sent as a Bearer token"
        ));
    }
    Ok(token)
}

/// Build the full HTTP request (head + body). With a token, an
/// `Authorization: Bearer <token>` header is included; the token is
/// validated so it can never break out of its header line.
pub fn build_request(
    addr: SocketAddr,
    path: &str,
    body: &[u8],
    token: Option<&str>,
) -> std::io::Result<Vec<u8>> {
    let auth = match token {
        Some(token) => {
            if token.is_empty()
                || token
                    .bytes()
                    .any(|b| b.is_ascii_whitespace() || b.is_ascii_control())
            {
                return Err(std::io::Error::new(
                    std::io::ErrorKind::InvalidInput,
                    "token cannot be sent as a Bearer token",
                ));
            }
            format!("Authorization: Bearer {token}\r\n")
        }
        None => String::new(),
    };
    let head = format!(
        "POST {path} HTTP/1.1\r\nHost: {addr}\r\nContent-Type: application/json\r\nContent-Length: {}\r\n{auth}Connection: close\r\n\r\n",
        body.len()
    );
    let mut request = head.into_bytes();
    request.extend_from_slice(body);
    Ok(request)
}

/// Result of one HTTP exchange.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HttpReply {
    /// HTTP status code.
    pub status: u16,
    /// Response body (exactly `Content-Length` bytes when the header is
    /// present).
    pub body: Vec<u8>,
}

/// POST `body` as JSON to `http://{addr}{path}` and return status and body.
///
/// `timeout` is a single total deadline for connect + write + read, not a
/// per-operation timeout: a server drip-feeding bytes cannot stretch the
/// exchange past it. The reply is capped at [`MAX_HTTP_RESPONSE_BYTES`].
pub fn http_post_json(
    addr: SocketAddr,
    path: &str,
    body: &[u8],
    token: Option<&str>,
    timeout: Duration,
) -> std::io::Result<HttpReply> {
    let deadline = Instant::now() + timeout;
    let remaining = |deadline: Instant| -> std::io::Result<Duration> {
        deadline
            .checked_duration_since(Instant::now())
            .filter(|d| !d.is_zero())
            .ok_or_else(|| {
                std::io::Error::new(
                    std::io::ErrorKind::TimedOut,
                    "HTTP exchange deadline exceeded",
                )
            })
    };
    let mut stream = TcpStream::connect_timeout(&addr, remaining(deadline)?)?;
    stream.set_nodelay(true)?;
    let request = build_request(addr, path, body, token)?;
    stream.set_write_timeout(Some(remaining(deadline)?))?;
    stream.write_all(&request).map_err(|e| {
        if Instant::now() >= deadline {
            std::io::Error::new(
                std::io::ErrorKind::TimedOut,
                "HTTP exchange deadline exceeded",
            )
        } else {
            e
        }
    })?;

    let mut raw = Vec::new();
    let mut chunk = [0u8; 1024];
    loop {
        match parse_reply(&raw) {
            Parsed::Complete(reply) => return Ok(reply),
            Parsed::Invalid(why) => {
                return Err(std::io::Error::new(std::io::ErrorKind::InvalidData, why));
            }
            // Without Content-Length the body ends at EOF, so keep
            // reading until the connection closes (or the cap/deadline).
            Parsed::Incomplete | Parsed::EofTerminated(_) => {}
        }
        if raw.len() > MAX_HTTP_RESPONSE_BYTES {
            return Err(std::io::Error::new(
                std::io::ErrorKind::InvalidData,
                "HTTP reply exceeds the size cap",
            ));
        }
        stream.set_read_timeout(Some(remaining(deadline)?))?;
        match stream.read(&mut chunk) {
            Ok(0) => {
                // Connection closed: complete only if the framing allows
                // an EOF-terminated body (no Content-Length).
                return match parse_reply(&raw) {
                    Parsed::Complete(reply) => Ok(reply),
                    Parsed::EofTerminated(reply) => Ok(reply),
                    Parsed::Invalid(why) => {
                        Err(std::io::Error::new(std::io::ErrorKind::InvalidData, why))
                    }
                    Parsed::Incomplete => Err(std::io::Error::new(
                        std::io::ErrorKind::UnexpectedEof,
                        "HTTP reply ended before Content-Length bytes arrived",
                    )),
                };
            }
            Ok(n) => raw.extend_from_slice(&chunk[..n]),
            Err(e) => {
                return Err(if Instant::now() >= deadline {
                    std::io::Error::new(
                        std::io::ErrorKind::TimedOut,
                        "HTTP exchange deadline exceeded",
                    )
                } else {
                    e
                });
            }
        }
    }
}

/// Outcome of parsing the bytes received so far.
enum Parsed {
    /// Head complete and body complete per `Content-Length`.
    Complete(HttpReply),
    /// Head complete, no `Content-Length`: the body is everything after
    /// the head and is complete only at EOF (`Connection: close`).
    EofTerminated(HttpReply),
    /// More bytes could still make this a valid reply.
    Incomplete,
    /// No suffix can fix this; the message never echoes reply bytes.
    Invalid(&'static str),
}

/// Parse a (possibly partial) HTTP/1.1 response. Chunked transfer encoding
/// is rejected explicitly: the Decision API sends a fixed
/// `content-length`, and silently misreading chunk sizes as body bytes
/// could relay garbage to the car.
fn parse_reply(raw: &[u8]) -> Parsed {
    if raw.len() > MAX_HTTP_RESPONSE_BYTES {
        return Parsed::Invalid("HTTP reply exceeds the size cap");
    }
    let Some(split) = raw.windows(4).position(|w| w == b"\r\n\r\n") else {
        // No head terminator yet. A bare-LF head is malformed, not
        // incomplete: it would never gain the CRLF terminator.
        if raw.windows(2).any(|w| w == b"\n\n") {
            return Parsed::Invalid("malformed HTTP reply head");
        }
        return Parsed::Incomplete;
    };
    let Ok(head) = std::str::from_utf8(&raw[..split]) else {
        return Parsed::Invalid("malformed HTTP reply head");
    };
    let mut lines = head.split("\r\n");
    let Some(status_line) = lines.next() else {
        return Parsed::Invalid("malformed HTTP reply head");
    };
    let mut parts = status_line.split_whitespace();
    let (Some(version), Some(code)) = (parts.next(), parts.next()) else {
        return Parsed::Invalid("malformed HTTP status line");
    };
    if !version.starts_with("HTTP/1.") {
        return Parsed::Invalid("malformed HTTP status line");
    }
    let Ok(status) = code.parse::<u16>() else {
        return Parsed::Invalid("malformed HTTP status line");
    };
    if !(100..=599).contains(&status) {
        return Parsed::Invalid("malformed HTTP status line");
    }
    let mut content_length: Option<usize> = None;
    for line in lines {
        let Some((name, value)) = line.split_once(':') else {
            return Parsed::Invalid("malformed HTTP header line");
        };
        let value = value.trim();
        if name.eq_ignore_ascii_case("transfer-encoding") {
            return Parsed::Invalid("chunked HTTP replies are not supported");
        }
        if name.eq_ignore_ascii_case("content-length") {
            if content_length.is_some() {
                return Parsed::Invalid("duplicate Content-Length header");
            }
            let Ok(len) = value.parse::<usize>() else {
                return Parsed::Invalid("malformed Content-Length header");
            };
            if split + 4 + len > MAX_HTTP_RESPONSE_BYTES {
                return Parsed::Invalid("HTTP reply exceeds the size cap");
            }
            content_length = Some(len);
        }
    }
    let body = &raw[split + 4..];
    match content_length {
        Some(len) if body.len() < len => Parsed::Incomplete,
        Some(len) if body.len() > len => {
            Parsed::Invalid("HTTP reply body longer than Content-Length")
        }
        Some(_) => Parsed::Complete(HttpReply {
            status,
            body: body.to_vec(),
        }),
        None => Parsed::EofTerminated(HttpReply {
            status,
            body: body.to_vec(),
        }),
    }
}

/// Parse a complete `Connection: close` HTTP/1.1 response.
pub fn parse_http_reply(raw: &[u8]) -> Option<HttpReply> {
    match parse_reply(raw) {
        Parsed::Complete(reply) | Parsed::EofTerminated(reply) => Some(reply),
        Parsed::Incomplete | Parsed::Invalid(_) => None,
    }
}

/// Command-line arguments of the bridge.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Args {
    /// Serial port name (e.g. `COM4`).
    pub port: String,
    /// Serial baud rate (> 0).
    pub baud: u32,
    /// Decision API address.
    pub api: SocketAddr,
    /// Stop after this many seconds (> 0), if given.
    pub seconds: Option<u64>,
}

/// Default serial speed: the firmware logs at 115200 8N1 (esp-println).
pub const DEFAULT_BAUD: u32 = 115_200;

/// Parse arguments (without the program name). Every flag may appear at
/// most once; `--baud` and `--seconds` must be > 0.
pub fn parse_args<I: Iterator<Item = String>>(args: I) -> Result<Args, String> {
    let mut port: Option<String> = None;
    let mut baud: Option<u32> = None;
    let mut api: Option<SocketAddr> = None;
    let mut seconds: Option<u64> = None;
    let mut it = args;
    while let Some(a) = it.next() {
        let mut value = || it.next().ok_or_else(|| format!("missing value for {a}"));
        match a.as_str() {
            "--port" => {
                if port.is_some() {
                    return Err("duplicate argument --port".to_owned());
                }
                port = Some(value()?);
            }
            "--baud" => {
                if baud.is_some() {
                    return Err("duplicate argument --baud".to_owned());
                }
                let parsed: u32 = value()?.parse().map_err(|e| format!("--baud: {e}"))?;
                if parsed == 0 {
                    return Err("--baud must be > 0".to_owned());
                }
                baud = Some(parsed);
            }
            "--api" => {
                if api.is_some() {
                    return Err("duplicate argument --api".to_owned());
                }
                api = Some(value()?.parse().map_err(|e| format!("--api: {e}"))?);
            }
            "--seconds" => {
                if seconds.is_some() {
                    return Err("duplicate argument --seconds".to_owned());
                }
                let parsed: u64 = value()?.parse().map_err(|e| format!("--seconds: {e}"))?;
                if parsed == 0 {
                    return Err("--seconds must be > 0".to_owned());
                }
                seconds = Some(parsed);
            }
            other => return Err(format!("unknown argument {other}")),
        }
    }
    Ok(Args {
        port: port.ok_or("--port is required (e.g. --port COM4)")?,
        baud: baud.unwrap_or(DEFAULT_BAUD),
        api: api.unwrap_or_else(|| "127.0.0.1:8080".parse().expect("constant address parses")),
        seconds,
    })
}

/// Latency statistics in microseconds.
#[derive(Debug, Default, Clone)]
pub struct LatencyStats {
    samples: Vec<u64>,
}

impl LatencyStats {
    /// Record one sample.
    pub fn record(&mut self, micros: u64) {
        self.samples.push(micros);
    }

    /// Number of samples.
    pub fn count(&self) -> usize {
        self.samples.len()
    }

    /// `(mean, p95, max)` in microseconds, `None` without samples.
    pub fn summary(&self) -> Option<(u64, u64, u64)> {
        if self.samples.is_empty() {
            return None;
        }
        let mut sorted = self.samples.clone();
        sorted.sort_unstable();
        let mean = sorted.iter().sum::<u64>() / sorted.len() as u64;
        let p95 = sorted[(sorted.len() * 95).div_ceil(100) - 1];
        Some((mean, p95, *sorted.last()?))
    }

    /// Forget all samples (start a new reporting window).
    pub fn clear(&mut self) {
        self.samples.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::net::TcpListener;

    #[test]
    fn splitter_handles_partial_lines_crlf_and_overlong() {
        let mut s = LineSplitter::new(8);
        assert!(s.push(b"S {").is_empty());
        assert_eq!(s.push(b"}\r\nlog\n"), ["S {}", "log"]);
        // 9 bytes > 8: dropped whole, the next line is intact.
        assert_eq!(s.push(b"123456789\nok\n"), ["ok"]);
        assert_eq!(s.dropped_overlong(), 1);
        // One overlong line counts once, however long it runs.
        assert_eq!(s.push(b"12345678901234567890\nok\n"), ["ok"]);
        assert_eq!(s.dropped_overlong(), 2);
    }

    #[test]
    fn coalesce_keeps_only_the_newest_state() {
        let batch = coalesce_batch(vec![
            "boot log".to_owned(),
            "S {\"seq\":1}".to_owned(),
            "S {\"seq\":2}".to_owned(),
            "another log".to_owned(),
            "S {\"seq\":3}".to_owned(),
        ]);
        assert_eq!(batch.logs, ["boot log", "another log"]);
        assert_eq!(batch.latest_state.unwrap().seq, 3);
        assert_eq!(batch.superseded, 2);
        assert_eq!(batch.invalid_states, 0);
    }

    #[test]
    fn coalesce_drops_state_without_parseable_seq() {
        // The newest state is unusable: the older valid one is superseded,
        // not relayed late.
        let batch = coalesce_batch(vec!["S {\"seq\":1}".to_owned(), "S {not json".to_owned()]);
        assert!(batch.latest_state.is_none());
        assert_eq!(batch.superseded, 1);
        assert_eq!(batch.invalid_states, 1);
        assert_eq!(state_seq(br#"{"seq":4294967295}"#), Some(u32::MAX));
        assert_eq!(state_seq(br#"{"seq":4294967296}"#), None);
        assert_eq!(state_seq(br#"{"seq":-1}"#), None);
        assert_eq!(state_seq(br#"{}"#), None);
    }

    #[test]
    fn reply_freshness_boundary() {
        assert!(reply_still_fresh(MAX_REPLY_AGE, false));
        assert!(!reply_still_fresh(
            MAX_REPLY_AGE + Duration::from_millis(1),
            false
        ));
        assert!(!reply_still_fresh(Duration::ZERO, true));
    }

    #[test]
    fn parses_status_and_body() {
        let raw = b"HTTP/1.1 200 OK\r\ncontent-length: 2\r\n\r\n{}";
        let r = parse_http_reply(raw).unwrap();
        assert_eq!((r.status, r.body.as_slice()), (200, &b"{}"[..]));
        assert!(parse_http_reply(b"garbage").is_none());
        assert!(parse_http_reply(b"FTP 200\r\n\r\n").is_none());
    }

    #[test]
    fn content_length_is_respected_exactly() {
        // Shorter than declared: incomplete, not a reply.
        assert!(parse_http_reply(b"HTTP/1.1 200 OK\r\nContent-Length: 5\r\n\r\n{}").is_none());
        // Longer than declared: trailing junk is rejected, not truncated.
        assert!(parse_http_reply(b"HTTP/1.1 200 OK\r\nContent-Length: 2\r\n\r\n{}junk").is_none());
        // Duplicate or malformed Content-Length.
        assert!(parse_http_reply(
            b"HTTP/1.1 200 OK\r\nContent-Length: 2\r\nContent-Length: 2\r\n\r\n{}"
        )
        .is_none());
        assert!(parse_http_reply(b"HTTP/1.1 200 OK\r\nContent-Length: two\r\n\r\n{}").is_none());
        // No Content-Length: EOF-terminated body (Connection: close).
        let r = parse_http_reply(b"HTTP/1.1 200 OK\r\nConnection: close\r\n\r\n{}").unwrap();
        assert_eq!(r.body, b"{}");
    }

    #[test]
    fn chunked_and_oversized_replies_are_rejected() {
        assert!(parse_http_reply(
            b"HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\n\r\n2\r\n{}\r\n0\r\n\r\n"
        )
        .is_none());
        let head = format!(
            "HTTP/1.1 200 OK\r\nContent-Length: {}\r\n\r\n",
            MAX_HTTP_RESPONSE_BYTES
        );
        assert!(parse_http_reply(head.as_bytes()).is_none());
        let mut raw = b"HTTP/1.1 200 OK\r\n\r\n".to_vec();
        raw.resize(MAX_HTTP_RESPONSE_BYTES + 1, b'x');
        assert!(parse_http_reply(&raw).is_none());
    }

    #[test]
    fn command_body_validation_and_seq_echo() {
        let ok = validate_command_body(br#"{"seq":42,"speed":700,"flags":0}"#, 42).unwrap();
        assert_eq!(ok.speed, 700);
        assert_eq!(
            validate_command_body(br#"{"seq":41,"speed":700,"flags":0}"#, 42),
            Err(CommandError::SeqMismatch {
                expected: 42,
                got: 41
            })
        );
        // A second JSON object trailing the first is not a command.
        assert_eq!(
            validate_command_body(
                br#"{"seq":42,"speed":700,"flags":0}{"seq":42,"speed":0,"flags":1}"#,
                42
            ),
            Err(CommandError::InvalidJson)
        );
        assert_eq!(
            validate_command_body(b"{\"seq\":42,\"speed\":700,\"flags\":0}\n", 42),
            Err(CommandError::NotSingleLine)
        );
        assert_eq!(
            validate_command_body(br#"{"seq":42,"speed":700}"#, 42),
            Err(CommandError::InvalidJson)
        );
        // Boundary: `C ` + body == AUTO_LINE_MAX (80) fits the car buffer;
        // one byte more does not.
        let base = br#"{"seq":42,"speed":700,"flags":0,"pad":""}"#;
        let pad = AUTO_LINE_MAX - COMMAND_PREFIX.len() - base.len();
        let mut exact = br#"{"seq":42,"speed":700,"flags":0,"pad":""#.to_vec();
        exact.resize(exact.len() + pad, b'x');
        exact.extend_from_slice(br#""}"#);
        assert_eq!(exact.len() + COMMAND_PREFIX.len(), AUTO_LINE_MAX);
        assert!(validate_command_body(&exact, 42).is_ok());
        exact.insert(exact.len() - 2, b'x');
        assert_eq!(
            validate_command_body(&exact, 42),
            Err(CommandError::TooLong)
        );
    }

    #[test]
    fn request_with_and_without_token() {
        let addr: SocketAddr = "127.0.0.1:8080".parse().unwrap();
        let plain = build_request(addr, "/v1/decide", b"{}", None).unwrap();
        let plain = String::from_utf8(plain).unwrap();
        assert!(!plain.contains("Authorization"), "{plain}");
        assert!(plain.ends_with("\r\n\r\n{}"), "{plain}");

        let token = "0123456789abcdef-secret";
        let authed = build_request(addr, "/v1/decide", b"{}", Some(token)).unwrap();
        let authed = String::from_utf8(authed).unwrap();
        assert!(
            authed.contains(&format!("\r\nAuthorization: Bearer {token}\r\n")),
            "header missing"
        );
        // A token that would break the header line is refused, and the
        // error does not echo it.
        let bad = "abc\r\nInjected: 1";
        let err = build_request(addr, "/v1/decide", b"{}", Some(bad)).unwrap_err();
        assert!(!format!("{err}").contains("Injected"));
        assert!(token_from_env_value(Some(bad.to_owned())).is_err());
        assert_eq!(token_from_env_value(None).unwrap(), None);
        assert_eq!(token_from_env_value(Some("  ".to_owned())).unwrap(), None);
        assert_eq!(
            token_from_env_value(Some(format!(" {token} "))).unwrap(),
            Some(token.to_owned())
        );
        let err = token_from_env_value(Some("a b".to_owned())).unwrap_err();
        assert!(!err.contains("a b"), "{err}");
    }

    #[test]
    fn args_validation() {
        let ok = parse_args(["--port", "COM4"].map(str::to_owned).into_iter()).unwrap();
        assert_eq!(ok.baud, DEFAULT_BAUD);
        assert_eq!(ok.seconds, None);
        for bad in [
            vec!["--port", "COM4", "--baud", "0"],
            vec!["--port", "COM4", "--seconds", "0"],
            vec!["--port", "COM4", "--port", "COM5"],
            vec!["--port", "COM4", "--baud", "9600", "--baud", "115200"],
            vec![
                "--port",
                "COM4",
                "--api",
                "127.0.0.1:1",
                "--api",
                "127.0.0.1:2",
            ],
            vec!["--port", "COM4", "--seconds", "1", "--seconds", "2"],
            vec!["--baud", "115200"],
            vec!["--port"],
            vec!["--port", "COM4", "--nope", "1"],
        ] {
            assert!(
                parse_args(bad.iter().map(|s| s.to_string())).is_err(),
                "{bad:?} must be rejected"
            );
        }
    }

    /// Serve one canned reply on a local port; returns its address.
    fn serve_once(reply: Vec<u8>, delay: Duration) -> SocketAddr {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        std::thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            let mut buf = [0u8; 2048];
            let _ = stream.read(&mut buf);
            if !delay.is_zero() {
                std::thread::sleep(delay);
            }
            let _ = stream.write_all(&reply);
        });
        addr
    }

    #[test]
    fn exchange_deadline_is_total_not_per_read() {
        // Head arrives at once, body drips in after the deadline: the
        // whole exchange must fail at the deadline, not wait for the body.
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        std::thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            let mut buf = [0u8; 2048];
            let _ = stream.read(&mut buf);
            let _ = stream.write_all(b"HTTP/1.1 200 OK\r\nContent-Length: 2\r\n\r\n");
            std::thread::sleep(Duration::from_millis(600));
            let _ = stream.write_all(b"{}");
        });
        let t0 = Instant::now();
        let err = http_post_json(addr, "/v1/decide", b"{}", None, Duration::from_millis(150))
            .unwrap_err();
        assert_eq!(err.kind(), std::io::ErrorKind::TimedOut);
        assert!(
            t0.elapsed() < Duration::from_millis(500),
            "{:?}",
            t0.elapsed()
        );
    }

    #[test]
    fn exchange_rejects_chunked_and_oversized() {
        let addr = serve_once(
            b"HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\n\r\n2\r\n{}\r\n0\r\n\r\n".to_vec(),
            Duration::ZERO,
        );
        let err =
            http_post_json(addr, "/v1/decide", b"{}", None, Duration::from_secs(2)).unwrap_err();
        assert_eq!(err.kind(), std::io::ErrorKind::InvalidData);

        let mut big = format!(
            "HTTP/1.1 200 OK\r\nContent-Length: {}\r\n\r\n",
            MAX_HTTP_RESPONSE_BYTES
        )
        .into_bytes();
        big.resize(big.len() + MAX_HTTP_RESPONSE_BYTES, b'x');
        let addr = serve_once(big, Duration::ZERO);
        let err =
            http_post_json(addr, "/v1/decide", b"{}", None, Duration::from_secs(2)).unwrap_err();
        assert_eq!(err.kind(), std::io::ErrorKind::InvalidData);
    }

    #[test]
    fn latency_summary() {
        let mut l = LatencyStats::default();
        assert!(l.summary().is_none());
        for v in 1..=100 {
            l.record(v);
        }
        assert_eq!(l.summary(), Some((50, 95, 100)));
        l.clear();
        assert_eq!(l.count(), 0);
    }
}
