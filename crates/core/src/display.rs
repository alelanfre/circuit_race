//! Text frame buffer and status page for the 128x64 SSD1306 OLED.
//!
//! Hardware-free: the firmware (feature `oled`) owns the I2C link and pushes
//! one [`PAGE_BYTES`] page of [`TextFrame`] per control cycle; everything that
//! decides *what* is on screen lives here and is host-tested.
//!
//! Layout: 8 text rows (one per SSD1306 page, 8 px tall) of
//! [`TEXT_COLS`] characters, each character a 5x7 glyph from [`crate::font`]
//! plus one blank column ([`CELL_WIDTH`] = 6 px). 21 x 6 = 126 px, so the
//! last 2 columns of the 128 px panel stay blank.

use core::fmt::{self, Write};

use crate::font::{glyph_columns, GLYPH_WIDTH};
use crate::state::{RunState, StopReason};
use crate::watchdog::WatchdogStatus;

/// Panel width in pixels (SSD1306 128x64).
pub const WIDTH: usize = 128;

/// Panel height in pixels.
pub const HEIGHT: usize = 64;

/// SSD1306 pages: horizontal bands 8 px tall, one byte per column.
pub const PAGES: usize = HEIGHT / 8;

/// Bytes in one page (one byte per column).
pub const PAGE_BYTES: usize = WIDTH;

/// Whole frame: 8 pages x 128 columns = 1024 bytes (the SSD1306 GDDRAM size).
pub const FRAME_BYTES: usize = PAGES * PAGE_BYTES;

/// Horizontal pitch of one character: 5 px glyph + 1 px gap.
pub const CELL_WIDTH: usize = GLYPH_WIDTH + 1;

/// Characters per text row: 128 / 6 = 21.
pub const TEXT_COLS: usize = WIDTH / CELL_WIDTH;

/// Text rows: one per page.
pub const TEXT_ROWS: usize = PAGES;

/// 1024-byte monochrome frame in SSD1306 page order (page 0 first, column 0
/// first within a page, bit 0 = top pixel of the page).
#[derive(Clone, PartialEq, Eq)]
pub struct TextFrame {
    buf: [u8; FRAME_BYTES],
}

impl Default for TextFrame {
    fn default() -> Self {
        Self::new()
    }
}

impl fmt::Debug for TextFrame {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("TextFrame").finish_non_exhaustive()
    }
}

impl TextFrame {
    /// Blank frame.
    pub const fn new() -> Self {
        Self {
            buf: [0; FRAME_BYTES],
        }
    }

    /// Blank every pixel.
    pub fn clear(&mut self) {
        self.buf = [0; FRAME_BYTES];
    }

    /// Replace text row `row` with `text`: the row is blanked first, then up
    /// to [`TEXT_COLS`] bytes are drawn (the rest is cut off). Bytes outside
    /// printable ASCII draw `?`. A `row` past the last one is ignored.
    pub fn write_line(&mut self, row: usize, text: &str) {
        if row >= TEXT_ROWS {
            return;
        }
        let page = &mut self.buf[row * PAGE_BYTES..(row + 1) * PAGE_BYTES];
        page.fill(0);
        for (i, &ch) in text.as_bytes().iter().take(TEXT_COLS).enumerate() {
            let x = i * CELL_WIDTH;
            page[x..x + GLYPH_WIDTH].copy_from_slice(glyph_columns(ch));
        }
    }

    /// Bytes of page `page` (0..[`PAGES`]), or `None` past the last page.
    pub fn page(&self, page: usize) -> Option<&[u8]> {
        if page >= PAGES {
            return None;
        }
        Some(&self.buf[page * PAGE_BYTES..(page + 1) * PAGE_BYTES])
    }

    /// The whole frame.
    pub fn as_bytes(&self) -> &[u8; FRAME_BYTES] {
        &self.buf
    }
}

/// One text row being formatted: [`TEXT_COLS`] bytes, extra text is dropped
/// (never an error, so `write!` into it cannot fail).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LineBuf {
    bytes: [u8; TEXT_COLS],
    len: usize,
}

impl Default for LineBuf {
    fn default() -> Self {
        Self::new()
    }
}

impl LineBuf {
    /// Empty row.
    pub const fn new() -> Self {
        Self {
            bytes: [0; TEXT_COLS],
            len: 0,
        }
    }

    /// Text written so far. Only whole ASCII bytes are stored (see
    /// [`Write::write_str`]), so this is always valid UTF-8.
    pub fn as_str(&self) -> &str {
        core::str::from_utf8(&self.bytes[..self.len]).unwrap_or("")
    }
}

impl Write for LineBuf {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        for ch in s.chars() {
            if self.len == TEXT_COLS {
                break;
            }
            // Non-ASCII would need several bytes and has no glyph anyway.
            let b = if ch.is_ascii() { ch as u8 } else { b'?' };
            self.bytes[self.len] = b;
            self.len += 1;
        }
        Ok(())
    }
}

/// Everything the status page shows, copied from one control cycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StatusView {
    /// Run state.
    pub state: RunState,
    /// Why the car is stopped, if it is.
    pub stop_reason: Option<StopReason>,
    /// Applied speed 0..=1000.
    pub speed: u16,
    /// Motor PWM duty.
    pub duty: u16,
    /// Line position, `None` when lost or not calibrated.
    pub line: Option<i16>,
    /// IR calibration valid.
    pub calibrated: bool,
    /// Speed watchdog status.
    pub watchdog: WatchdogStatus,
    /// Logic battery in mV, `None` when not measured.
    pub battery_mv: Option<u16>,
    /// `(valid commands, bad lines)` received from the agent since boot.
    pub agent_rx: (u32, u32),
    /// Control cycles that overran their slot since boot.
    pub overruns: u32,
}

/// Short display name of a run state (fits the 21-column row).
fn state_name(s: RunState) -> &'static str {
    match s {
        RunState::Idle => "IDLE",
        RunState::Running => "RUNNING",
        RunState::Stopped => "STOPPED",
    }
}

/// Short display name of a stop reason.
fn stop_name(r: Option<StopReason>) -> &'static str {
    match r {
        None => "-",
        Some(StopReason::Button) => "button",
        Some(StopReason::AgentStop) => "agent stop",
        Some(StopReason::AgentTimeout) => "agent timeout",
        Some(StopReason::Brownout) => "brownout",
        Some(StopReason::Obstacle) => "obstacle",
    }
}

/// Fill `frame` with the status page, one fact per row:
///
/// ```text
/// RUNNING
/// stop -
/// spd 800 duty 818
/// line -250
/// cal yes
/// wd hold 3
/// bat 3900mV
/// rx 1234/0 ovr 0
/// ```
pub fn render_status(frame: &mut TextFrame, s: &StatusView) {
    let mut rows = [LineBuf::new(); TEXT_ROWS];
    // `LineBuf` never returns an error (it truncates), so the results of
    // `write!` below carry no information and are ignored.
    let _ = write!(rows[0], "{}", state_name(s.state));
    let _ = write!(rows[1], "stop {}", stop_name(s.stop_reason));
    let _ = write!(rows[2], "spd {} duty {}", s.speed, s.duty);
    let _ = match s.line {
        Some(p) => write!(rows[3], "line {p}"),
        None => write!(rows[3], "line --"),
    };
    let _ = write!(rows[4], "cal {}", if s.calibrated { "yes" } else { "no" });
    let _ = match s.watchdog {
        WatchdogStatus::Fresh => write!(rows[5], "wd fresh"),
        WatchdogStatus::Holding { missed } => write!(rows[5], "wd hold {missed}"),
        WatchdogStatus::Ramping { step } => write!(rows[5], "wd ramp {step}"),
        WatchdogStatus::Expired => write!(rows[5], "wd expired"),
    };
    let _ = match s.battery_mv {
        Some(mv) => write!(rows[6], "bat {mv}mV"),
        None => write!(rows[6], "bat --"),
    };
    let _ = write!(
        rows[7],
        "rx {}/{} ovr {}",
        s.agent_rx.0, s.agent_rx.1, s.overruns
    );
    for (i, row) in rows.iter().enumerate() {
        frame.write_line(i, row.as_str());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn view() -> StatusView {
        StatusView {
            state: RunState::Running,
            stop_reason: None,
            speed: 800,
            duty: 818,
            line: Some(-250),
            calibrated: true,
            watchdog: WatchdogStatus::Holding { missed: 3 },
            battery_mv: Some(3900),
            agent_rx: (1234, 0),
            overruns: 0,
        }
    }

    /// Text of each row, decoded back from the frame by matching glyphs.
    fn decode(frame: &TextFrame) -> Vec<String> {
        (0..TEXT_ROWS)
            .map(|row| {
                let page = frame.page(row).unwrap();
                let mut s = String::new();
                for col in 0..TEXT_COLS {
                    let x = col * CELL_WIDTH;
                    let cell = &page[x..x + GLYPH_WIDTH];
                    let ch = (0x20u8..=0x7E)
                        .find(|&c| glyph_columns(c) == cell)
                        .expect("cell is not a glyph");
                    s.push(ch as char);
                }
                s.trim_end().to_string()
            })
            .collect()
    }

    #[test]
    fn geometry() {
        assert_eq!(FRAME_BYTES, 1024);
        assert_eq!(PAGES, 8);
        assert_eq!(TEXT_COLS, 21);
        assert_eq!(TEXT_ROWS, 8);
    }

    #[test]
    fn status_page_rows() {
        let mut f = TextFrame::new();
        render_status(&mut f, &view());
        assert_eq!(
            decode(&f),
            [
                "RUNNING",
                "stop -",
                "spd 800 duty 818",
                "line -250",
                "cal yes",
                "wd hold 3",
                "bat 3900mV",
                "rx 1234/0 ovr 0",
            ]
        );
    }

    #[test]
    fn status_page_unknowns_and_stop() {
        let mut v = view();
        v.state = RunState::Stopped;
        v.stop_reason = Some(StopReason::AgentTimeout);
        v.line = None;
        v.calibrated = false;
        v.watchdog = WatchdogStatus::Expired;
        v.battery_mv = None;
        let mut f = TextFrame::new();
        render_status(&mut f, &v);
        let rows = decode(&f);
        assert_eq!(rows[0], "STOPPED");
        assert_eq!(rows[1], "stop agent timeout");
        assert_eq!(rows[3], "line --");
        assert_eq!(rows[4], "cal no");
        assert_eq!(rows[5], "wd expired");
        assert_eq!(rows[6], "bat --");
    }

    #[test]
    fn worst_case_rows_fit_without_truncation() {
        let v = StatusView {
            speed: 1000,
            duty: 1023,
            line: Some(i16::MIN),
            watchdog: WatchdogStatus::Holding { missed: u16::MAX },
            battery_mv: Some(u16::MAX),
            agent_rx: (u32::MAX, u32::MAX),
            overruns: u32::MAX,
            ..view()
        };
        let mut f = TextFrame::new();
        render_status(&mut f, &v);
        let rows = decode(&f);
        // Row 7 is the only one that can overflow: it is cut at 21 chars.
        assert_eq!(rows[7], "rx 4294967295/4294967");
        assert_eq!(rows[2], "spd 1000 duty 1023");
        assert_eq!(rows[3], "line -32768");
    }

    #[test]
    fn write_line_clips_and_clears() {
        let mut f = TextFrame::new();
        f.write_line(0, "0123456789abcdefghijKLMNOP");
        assert_eq!(decode(&f)[0], "0123456789abcdefghijK");
        // Last 2 columns of the page (126, 127) stay blank.
        assert_eq!(&f.page(0).unwrap()[126..], &[0, 0]);
        // Rewriting a shorter text blanks the rest of the row.
        f.write_line(0, "ok");
        assert_eq!(decode(&f)[0], "ok");
        // Out-of-range row is ignored, other rows untouched.
        f.write_line(TEXT_ROWS, "nope");
        assert!(f.as_bytes()[PAGE_BYTES..].iter().all(|&b| b == 0));
    }

    #[test]
    fn page_bounds() {
        let f = TextFrame::new();
        assert_eq!(f.page(PAGES - 1).map(<[u8]>::len), Some(PAGE_BYTES));
        assert!(f.page(PAGES).is_none());
    }

    #[test]
    fn line_buf_truncates_and_replaces_non_ascii() {
        let mut l = LineBuf::new();
        write!(l, "temp {}°C", 21).unwrap();
        assert_eq!(l.as_str(), "temp 21?C");
        let mut l = LineBuf::new();
        write!(l, "{}", "x".repeat(40)).unwrap();
        assert_eq!(l.as_str().len(), TEXT_COLS);
    }

    #[test]
    fn non_ascii_in_frame_draws_fallback() {
        let mut f = TextFrame::new();
        f.write_line(1, "é");
        // 'é' is two UTF-8 bytes, both outside ASCII: two '?' glyphs.
        assert_eq!(decode(&f)[1], "??");
    }
}
