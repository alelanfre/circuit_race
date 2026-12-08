//! Minimal HTTP/1.1 client framing for `POST /v1/decide` (no heap).
//!
//! The WiFi firmware keeps one keep-alive TCP connection to the Decision API
//! and sends one request per control cycle. This module builds the request
//! bytes and parses the reply; the socket handling stays in the firmware.
//!
//! Only what the car needs is supported: a response with a `Content-Length`
//! body. `Transfer-Encoding` (chunked) replies are rejected, as are header
//! values containing CR or LF (no header injection through build-time
//! settings).

use core::fmt::Write;

/// Path of the decision endpoint.
pub const DECIDE_PATH: &str = "/v1/decide";

/// Errors while building a request or parsing a response.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HttpError {
    /// Output buffer too small for the request.
    BufferFull,
    /// A header value (host or token) contains CR, LF, a space or a tab,
    /// or is empty.
    InvalidHeaderValue,
    /// The response is not valid HTTP/1.x, has no `Content-Length`, or has
    /// bytes after the declared body.
    Malformed,
    /// The response uses `Transfer-Encoding` (chunked), which is not supported.
    Unsupported,
}

/// A complete response found at the start of a receive buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Response {
    /// Status code, e.g. 200.
    pub status: u16,
    /// Offset of the body in the buffer.
    pub body_start: usize,
    /// Body length (`Content-Length`).
    pub body_len: usize,
    /// The server will close the connection (`Connection: close` or HTTP/1.0).
    pub close: bool,
}

impl Response {
    /// The body bytes inside `buf` (the buffer passed to [`parse_response`]).
    /// A buffer that does not contain the whole body (the wrong buffer, or
    /// a truncated one) yields an empty slice instead of panicking: the
    /// caller then fails to decode a command and the watchdog handles it,
    /// which is the safe side on the car.
    pub fn body<'a>(&self, buf: &'a [u8]) -> &'a [u8] {
        self.body_start
            .checked_add(self.body_len)
            .and_then(|end| buf.get(self.body_start..end))
            .unwrap_or(&[])
    }
}

/// `core::fmt::Write` over a byte slice; fails instead of truncating.
struct SliceWriter<'a> {
    buf: &'a mut [u8],
    len: usize,
}

impl Write for SliceWriter<'_> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let end = self.len.checked_add(s.len()).ok_or(core::fmt::Error)?;
        let dst = self.buf.get_mut(self.len..end).ok_or(core::fmt::Error)?;
        dst.copy_from_slice(s.as_bytes());
        self.len = end;
        Ok(())
    }
}

/// `true` if `value` can be sent as a header value as-is. Spaces and tabs
/// are rejected too: neither a host nor a bearer token contains them, and
/// one smuggled in through build-time settings would at best break the
/// header framing (a token with a space is not the token the API expects).
fn valid_header_value(value: &str) -> bool {
    !value.is_empty()
        && !value
            .bytes()
            .any(|b| matches!(b, b'\r' | b'\n' | b' ' | b'\t'))
}

/// Write `POST /v1/decide` with a JSON `body` into `out`; returns the length.
///
/// Headers: `Host`, `Content-Type: application/json`, `Content-Length` and,
/// when `token` is `Some`, `Authorization: Bearer <token>`.
pub fn write_decide_request(
    out: &mut [u8],
    host: &str,
    token: Option<&str>,
    body: &[u8],
) -> Result<usize, HttpError> {
    if !valid_header_value(host) || token.is_some_and(|t| !valid_header_value(t)) {
        return Err(HttpError::InvalidHeaderValue);
    }
    let mut w = SliceWriter { buf: out, len: 0 };
    write!(
        w,
        "POST {DECIDE_PATH} HTTP/1.1\r\nHost: {host}\r\nContent-Type: application/json\r\nContent-Length: {}\r\n",
        body.len()
    )
    .map_err(|_| HttpError::BufferFull)?;
    if let Some(token) = token {
        write!(w, "Authorization: Bearer {token}\r\n").map_err(|_| HttpError::BufferFull)?;
    }
    w.write_str("\r\n").map_err(|_| HttpError::BufferFull)?;
    let start = w.len;
    let end = start.checked_add(body.len()).ok_or(HttpError::BufferFull)?;
    w.buf
        .get_mut(start..end)
        .ok_or(HttpError::BufferFull)?
        .copy_from_slice(body);
    Ok(end)
}

/// Position of the first `\r\n\r\n` in `buf`.
fn find_header_end(buf: &[u8]) -> Option<usize> {
    buf.windows(4).position(|w| w == b"\r\n\r\n")
}

/// Parse an unsigned decimal number (no sign, no spaces).
fn parse_decimal(s: &[u8]) -> Option<usize> {
    if s.is_empty() || s.len() > 9 {
        return None;
    }
    s.iter().try_fold(0usize, |acc, &b| {
        b.is_ascii_digit().then(|| acc * 10 + usize::from(b - b'0'))
    })
}

/// Strip ASCII spaces and tabs at both ends.
fn trim(mut s: &[u8]) -> &[u8] {
    while let [b' ' | b'\t', rest @ ..] = s {
        s = rest;
    }
    while let [rest @ .., b' ' | b'\t'] = s {
        s = rest;
    }
    s
}

/// Parse one response at the start of `buf`.
///
/// Returns `Ok(None)` while the headers or the body are still incomplete
/// (read more bytes and call again), `Ok(Some(response))` once the whole
/// response is in `buf`. Bytes after the body are an error: the car sends one
/// request at a time, so the server cannot have sent a second response.
pub fn parse_response(buf: &[u8]) -> Result<Option<Response>, HttpError> {
    let Some(head_len) = find_header_end(buf) else {
        return Ok(None);
    };
    let head = &buf[..head_len];
    let mut lines = head
        .split(|&b| b == b'\n')
        .map(|l| l.strip_suffix(b"\r").unwrap_or(l));

    // Status line: "HTTP/1.1 200 OK".
    let status_line = lines.next().ok_or(HttpError::Malformed)?;
    let http10 = if status_line.starts_with(b"HTTP/1.1 ") {
        false
    } else if status_line.starts_with(b"HTTP/1.0 ") {
        true
    } else {
        return Err(HttpError::Malformed);
    };
    let code = status_line.get(9..12).ok_or(HttpError::Malformed)?;
    if status_line.get(12).is_some_and(|&b| b != b' ') {
        return Err(HttpError::Malformed);
    }
    let status = parse_decimal(code)
        .and_then(|c| u16::try_from(c).ok())
        .filter(|c| (100..=599).contains(c))
        .ok_or(HttpError::Malformed)?;

    let mut content_length = None;
    let mut close_seen = false;
    let mut keep_alive_seen = false;
    for line in lines {
        let colon = line
            .iter()
            .position(|&b| b == b':')
            .ok_or(HttpError::Malformed)?;
        let (name, value) = (&line[..colon], trim(&line[colon + 1..]));
        if name.eq_ignore_ascii_case(b"content-length") {
            let len = parse_decimal(value).ok_or(HttpError::Malformed)?;
            if content_length.is_some_and(|l| l != len) {
                return Err(HttpError::Malformed);
            }
            content_length = Some(len);
        } else if name.eq_ignore_ascii_case(b"transfer-encoding") {
            return Err(HttpError::Unsupported);
        } else if name.eq_ignore_ascii_case(b"connection") {
            // The value is a comma-separated token list (e.g.
            // "keep-alive, close"); `close` always wins, it is the safe side.
            for token in value.split(|&b| b == b',') {
                let token = trim(token);
                if token.eq_ignore_ascii_case(b"close") {
                    close_seen = true;
                } else if token.eq_ignore_ascii_case(b"keep-alive") {
                    keep_alive_seen = true;
                }
            }
        }
    }

    // HTTP/1.0 closes by default unless keep-alive was explicit; an
    // explicit close always wins over keep-alive.
    let close = close_seen || (http10 && !keep_alive_seen);
    let body_len = content_length.ok_or(HttpError::Malformed)?;
    let body_start = head_len + 4;
    let total = body_start + body_len;
    match buf.len().cmp(&total) {
        core::cmp::Ordering::Less => Ok(None),
        core::cmp::Ordering::Greater => Err(HttpError::Malformed),
        core::cmp::Ordering::Equal => Ok(Some(Response {
            status,
            body_start,
            body_len,
            close,
        })),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const OK_REPLY: &[u8] =
        b"HTTP/1.1 200 OK\r\ncontent-type: application/json\r\ncontent-length: 32\r\ndate: x\r\n\r\n{\"seq\":42,\"speed\":700,\"flags\":0}";

    fn request(token: Option<&str>) -> String {
        let mut buf = [0u8; 512];
        let n = write_decide_request(&mut buf, "192.168.1.10:8080", token, b"{\"a\":1}").unwrap();
        String::from_utf8(buf[..n].to_vec()).unwrap()
    }

    #[test]
    fn request_without_token() {
        assert_eq!(
            request(None),
            "POST /v1/decide HTTP/1.1\r\nHost: 192.168.1.10:8080\r\nContent-Type: application/json\r\nContent-Length: 7\r\n\r\n{\"a\":1}"
        );
    }

    #[test]
    fn request_with_token() {
        let r = request(Some("s3cret"));
        assert!(r.contains("\r\nAuthorization: Bearer s3cret\r\n\r\n{\"a\":1}"));
        assert!(r.contains("\r\nContent-Length: 7\r\n"));
    }

    #[test]
    fn request_rejects_header_injection() {
        let mut buf = [0u8; 512];
        assert_eq!(
            write_decide_request(&mut buf, "h", Some("a\r\nX: y"), b"{}"),
            Err(HttpError::InvalidHeaderValue)
        );
        assert_eq!(
            write_decide_request(&mut buf, "h\n", None, b"{}"),
            Err(HttpError::InvalidHeaderValue)
        );
        assert_eq!(
            write_decide_request(&mut buf, "h", Some(""), b"{}"),
            Err(HttpError::InvalidHeaderValue)
        );
    }

    #[test]
    fn request_rejects_spaces_and_tabs_in_host_and_token() {
        let mut buf = [0u8; 512];
        for (host, token) in [
            ("192.168.1.10: 8080", None),
            (" host", None),
            ("ho\tst", None),
            ("h", Some("tok en")),
            ("h", Some("token ")),
            ("h", Some("\ttoken")),
        ] {
            assert_eq!(
                write_decide_request(&mut buf, host, token, b"{}"),
                Err(HttpError::InvalidHeaderValue),
                "host {host:?} token {token:?}"
            );
        }
    }

    #[test]
    fn body_with_wrong_buffer_is_empty_not_a_panic() {
        let r = parse_response(OK_REPLY).unwrap().unwrap();
        // Truncated / unrelated buffers, and a hand-built response whose
        // range overflows: all empty, never a panic.
        assert_eq!(r.body(&OK_REPLY[..10]), b"");
        assert_eq!(r.body(b""), b"");
        assert_eq!(r.body(b"short"), b"");
        let bogus = Response {
            status: 200,
            body_start: usize::MAX,
            body_len: 10,
            close: false,
        };
        assert_eq!(bogus.body(OK_REPLY), b"");
        // The right buffer still yields the body.
        assert_eq!(r.body(OK_REPLY), b"{\"seq\":42,\"speed\":700,\"flags\":0}");
    }

    #[test]
    fn request_buffer_too_small() {
        let mut buf = [0u8; 40];
        assert_eq!(
            write_decide_request(&mut buf, "h", None, b"{}"),
            Err(HttpError::BufferFull)
        );
        let mut buf = [0u8; 120];
        let body = [b'x'; 100];
        assert_eq!(
            write_decide_request(&mut buf, "h", None, &body),
            Err(HttpError::BufferFull)
        );
    }

    #[test]
    fn parses_complete_reply() {
        let r = parse_response(OK_REPLY).unwrap().unwrap();
        assert_eq!(r.status, 200);
        assert!(!r.close);
        assert_eq!(r.body(OK_REPLY), b"{\"seq\":42,\"speed\":700,\"flags\":0}");
    }

    #[test]
    fn incomplete_reply_needs_more_bytes() {
        for n in 0..OK_REPLY.len() {
            assert_eq!(parse_response(&OK_REPLY[..n]), Ok(None), "prefix {n}");
        }
    }

    #[test]
    fn extra_bytes_after_body_are_rejected() {
        let mut v = OK_REPLY.to_vec();
        v.extend_from_slice(b"HTTP/1.1");
        assert_eq!(parse_response(&v), Err(HttpError::Malformed));
    }

    #[test]
    fn error_status_and_close_are_reported() {
        let buf =
            b"HTTP/1.1 401 Unauthorized\r\nConnection: close\r\nContent-Length: 4\r\n\r\nnope";
        let r = parse_response(buf).unwrap().unwrap();
        assert_eq!(r.status, 401);
        assert!(r.close);
        assert_eq!(r.body(buf), b"nope");
    }

    #[test]
    fn connection_token_list_close_wins() {
        for value in [
            "keep-alive, close",
            "close, keep-alive",
            "Keep-Alive , Close",
        ] {
            let buf =
                format!("HTTP/1.1 200 OK\r\nConnection: {value}\r\nContent-Length: 0\r\n\r\n");
            assert!(
                parse_response(buf.as_bytes()).unwrap().unwrap().close,
                "{value}"
            );
        }
        let buf = b"HTTP/1.0 200 OK\r\nConnection: keep-alive\r\nContent-Length: 0\r\n\r\n";
        assert!(!parse_response(buf).unwrap().unwrap().close);
    }

    #[test]
    fn http10_closes_by_default() {
        let buf = b"HTTP/1.0 200 OK\r\nContent-Length: 0\r\n\r\n";
        assert!(parse_response(buf).unwrap().unwrap().close);
    }

    #[test]
    fn chunked_and_missing_length_are_rejected() {
        assert_eq!(
            parse_response(b"HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\n\r\n"),
            Err(HttpError::Unsupported)
        );
        assert_eq!(
            parse_response(b"HTTP/1.1 200 OK\r\nX: y\r\n\r\n"),
            Err(HttpError::Malformed)
        );
    }

    #[test]
    fn garbage_status_lines_are_rejected() {
        for bad in [
            &b"HTTP/2 200 OK\r\nContent-Length: 0\r\n\r\n"[..],
            b"HTTP/1.1 2x0 OK\r\nContent-Length: 0\r\n\r\n",
            b"HTTP/1.1 2000 OK\r\nContent-Length: 0\r\n\r\n",
            b"HTTP/1.1 200 OK\r\nContent-Length: -1\r\n\r\n",
            b"HTTP/1.1 200 OK\r\nno colon\r\n\r\n",
            b"HTTP/1.1 200 OK\r\nContent-Length: 1\r\nContent-Length: 2\r\n\r\n",
        ] {
            assert_eq!(parse_response(bad), Err(HttpError::Malformed), "{bad:?}");
        }
    }

    #[test]
    fn decimal_parser_limits() {
        assert_eq!(parse_decimal(b"0"), Some(0));
        assert_eq!(parse_decimal(b"123"), Some(123));
        assert_eq!(parse_decimal(b""), None);
        assert_eq!(parse_decimal(b"1234567890"), None);
        assert_eq!(parse_decimal(b"1 2"), None);
    }
}
