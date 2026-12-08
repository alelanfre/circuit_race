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

use std::io::{Read, Write};
use std::net::{SocketAddr, TcpStream};
use std::time::Duration;

/// Prefix of a car state line (car to PC).
pub const STATE_PREFIX: &str = "S ";
/// Prefix of a command line (PC to car).
pub const COMMAND_PREFIX: &str = "C ";

/// Splits a byte stream into lines (`\n`, optional `\r`), keeping partial
/// lines across reads. Lines longer than `max_len` are dropped whole.
#[derive(Debug)]
pub struct LineSplitter {
    buf: Vec<u8>,
    max_len: usize,
    discarding: bool,
}

impl LineSplitter {
    /// New splitter; longer lines are dropped.
    pub fn new(max_len: usize) -> Self {
        Self {
            buf: Vec::new(),
            max_len,
            discarding: false,
        }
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
                }
            }
        }
        lines
    }
}

/// Result of one HTTP exchange.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HttpReply {
    /// HTTP status code.
    pub status: u16,
    /// Response body.
    pub body: Vec<u8>,
}

/// POST `body` as JSON to `http://{addr}{path}` and return status and body.
pub fn http_post_json(
    addr: SocketAddr,
    path: &str,
    body: &[u8],
    timeout: Duration,
) -> std::io::Result<HttpReply> {
    let mut stream = TcpStream::connect_timeout(&addr, timeout)?;
    stream.set_read_timeout(Some(timeout))?;
    stream.set_write_timeout(Some(timeout))?;
    stream.set_nodelay(true)?;
    let head = format!(
        "POST {path} HTTP/1.1\r\nHost: {addr}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
        body.len()
    );
    stream.write_all(head.as_bytes())?;
    stream.write_all(body)?;
    let mut raw = Vec::new();
    stream.read_to_end(&mut raw)?;
    parse_http_reply(&raw)
        .ok_or_else(|| std::io::Error::new(std::io::ErrorKind::InvalidData, "malformed HTTP reply"))
}

/// Parse a complete `Connection: close` HTTP/1.1 response (no chunked
/// encoding: the Decision API sends a fixed `content-length`).
pub fn parse_http_reply(raw: &[u8]) -> Option<HttpReply> {
    let split = raw.windows(4).position(|w| w == b"\r\n\r\n")?;
    let head = std::str::from_utf8(&raw[..split]).ok()?;
    let status_line = head.lines().next()?;
    let mut parts = status_line.split_whitespace();
    if !parts.next()?.starts_with("HTTP/1.") {
        return None;
    }
    let status = parts.next()?.parse().ok()?;
    Some(HttpReply {
        status,
        body: raw[split + 4..].to_vec(),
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

    #[test]
    fn splitter_handles_partial_lines_crlf_and_overlong() {
        let mut s = LineSplitter::new(8);
        assert!(s.push(b"S {").is_empty());
        assert_eq!(s.push(b"}\r\nlog\n"), ["S {}", "log"]);
        // 9 bytes > 8: dropped whole, the next line is intact.
        assert_eq!(s.push(b"123456789\nok\n"), ["ok"]);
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
