//! Link to the Decision API.
//!
//! Milestone 4 replaces [`LocalStubAgent`] with a WiFi/HTTP client that POSTs
//! the `CarState` JSON to `/v1/decide`. Until then the stub lets M1/M2 run on
//! the bench without any network or credentials.
//!
//! [`LocalStubAgent`] drives at [`STUB_SPEED`] (300/1000) while the car is
//! RUNNING and sees the line. Like the Decision API policy it answers speed 0
//! while the line is lost and adds the STOP flag after
//! [`STUB_LOST_LINE_STOP_AFTER`] consecutive RUNNING snapshots without it, so
//! the car never keeps driving off the track. Meant for bench M1/M2 tests.

use circuit_race_core::protocol::{flags, CarState, Command, RunState};

/// Something that turns a car state into an agent command.
pub trait AgentClient {
    /// Send `state` and return the command received for it, or `None` when the
    /// agent did not answer in time (the core watchdog handles that).
    fn exchange(&mut self, state: &CarState) -> Option<Command>;
}

/// Fixed low speed used by the stub: 300/1000 = 30 % duty, slow enough for
/// bench tests with the wheels in the air.
pub const STUB_SPEED: u16 = 300;

/// Consecutive RUNNING snapshots without the line before the stub sends STOP:
/// 3 x 50 ms = 150 ms, the same value as the Decision API's
/// `LOST_LINE_STOP_AFTER` (decision-api/src/policy.rs).
pub const STUB_LOST_LINE_STOP_AFTER: u16 = 3;

/// Offline stand-in for the Decision API.
#[derive(Debug, Default)]
pub struct LocalStubAgent {
    /// Consecutive RUNNING snapshots without the line.
    lost: u16,
}

impl AgentClient for LocalStubAgent {
    fn exchange(&mut self, state: &CarState) -> Option<Command> {
        let line_lost = state.state == RunState::Running && state.line_position.is_none();
        self.lost = if line_lost {
            self.lost.saturating_add(1)
        } else {
            0
        };
        let (speed, flags) = if self.lost >= STUB_LOST_LINE_STOP_AFTER {
            (0, flags::STOP)
        } else if line_lost {
            (0, 0)
        } else {
            (STUB_SPEED, 0)
        };
        Some(Command {
            seq: state.seq,
            speed,
            flags,
        })
    }
}
