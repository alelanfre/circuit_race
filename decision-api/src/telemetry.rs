//! Telemetry aggregator: counts what the Decision API saw and answered since
//! the last [`Telemetry::take`], so the LLM strategist can tune the policy on
//! a summary instead of raw snapshots.
//!
//! Only aggregates are kept (no per-snapshot data), so the memory use is
//! constant whatever the request rate.

use circuit_race_core::protocol::{CarState, Command, RunState};
use serde::Serialize;

/// Running sums for the current window. Every snapshot that got a decision
/// is recorded; the means are computed over RUNNING snapshots only.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct Telemetry {
    decisions: u64,
    running: u64,
    line_lost: u64,
    stops_sent: u64,
    line_seen: u64,
    abs_line_sum: u64,
    speed_sum: u64,
}

/// Summary of one window, sent to the strategist as JSON.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct TelemetryWindow {
    /// Decisions returned (any run state).
    pub decisions: u64,
    /// RUNNING snapshots.
    pub running_snapshots: u64,
    /// RUNNING snapshots without the line.
    pub line_lost_snapshots: u64,
    /// Commands sent with the STOP flag.
    pub stop_commands: u64,
    /// Mean `|line_position|` (0..=1000) over RUNNING snapshots with the line
    /// seen; `None` if there were none.
    pub mean_abs_line_position: Option<u32>,
    /// Mean speed reported by the car (`CarState::speed`, applied after its
    /// watchdog and throttle shaping, so it lags the command while
    /// accelerating; 0..=1000) over RUNNING snapshots; `None` if there were
    /// none.
    pub mean_speed: Option<u32>,
}

impl Telemetry {
    /// Record one snapshot and the command answered to it.
    pub fn record(&mut self, state: &CarState, cmd: &Command) {
        self.decisions += 1;
        if cmd.is_stop() {
            self.stops_sent += 1;
        }
        if state.state != RunState::Running {
            return;
        }
        self.running += 1;
        self.speed_sum += u64::from(state.speed);
        match state.line_position {
            Some(p) => {
                self.line_seen += 1;
                self.abs_line_sum += u64::from(p.unsigned_abs());
            }
            None => self.line_lost += 1,
        }
    }

    /// Summarize the current window and start a new, empty one.
    pub fn take(&mut self) -> TelemetryWindow {
        let w = std::mem::take(self);
        TelemetryWindow {
            decisions: w.decisions,
            running_snapshots: w.running,
            line_lost_snapshots: w.line_lost,
            stop_commands: w.stops_sent,
            mean_abs_line_position: mean(w.abs_line_sum, w.line_seen),
            mean_speed: mean(w.speed_sum, w.running),
        }
    }
}

/// Integer mean (rounded down), `None` for an empty set. Inputs are bounded
/// by 1000 per sample, so the result always fits in `u32`.
fn mean(sum: u64, count: u64) -> Option<u32> {
    (count > 0).then(|| u32::try_from(sum / count).unwrap_or(u32::MAX))
}

#[cfg(test)]
mod tests {
    use super::*;
    use circuit_race_core::protocol::flags;

    fn snap(state: RunState, line: Option<i16>, speed: u16) -> CarState {
        CarState {
            state,
            line_position: line,
            speed,
            calibrated: true,
            ..CarState::default()
        }
    }

    fn cmd(flags: u8) -> Command {
        Command {
            seq: 0,
            speed: 0,
            flags,
        }
    }

    #[test]
    fn empty_window_has_no_means() {
        let w = Telemetry::default().take();
        assert_eq!(w.decisions, 0);
        assert_eq!(w.mean_speed, None);
        assert_eq!(w.mean_abs_line_position, None);
    }

    #[test]
    fn window_aggregates_and_resets() {
        let mut t = Telemetry::default();
        t.record(&snap(RunState::Idle, Some(900), 0), &cmd(0));
        t.record(&snap(RunState::Running, Some(-200), 800), &cmd(0));
        t.record(&snap(RunState::Running, Some(400), 400), &cmd(0));
        t.record(&snap(RunState::Running, None, 300), &cmd(flags::STOP));
        let w = t.take();
        assert_eq!(w.decisions, 4);
        assert_eq!(w.running_snapshots, 3);
        assert_eq!(w.line_lost_snapshots, 1);
        assert_eq!(w.stop_commands, 1);
        assert_eq!(w.mean_abs_line_position, Some(300));
        assert_eq!(w.mean_speed, Some(500));
        assert_eq!(t.take().decisions, 0);
    }
}
