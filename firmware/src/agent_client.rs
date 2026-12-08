//! Link to the Decision API.
//!
//! Milestone 4 replaces [`LocalStubAgent`] with a WiFi/HTTP client that POSTs
//! the `CarState` JSON to `/v1/decide`. Until then the stub lets M1/M2 run on
//! the bench without any network or credentials.
//!
//! [`LocalStubAgent`] drives at [`STUB_SPEED`] (300/1000) whenever the car is
//! RUNNING, even when no line is detected. This is intended only for bench
//! M1/M2 tests with the wheels in the air.

use circuit_race_core::protocol::{CarState, Command};

/// Something that turns a car state into an agent command.
pub trait AgentClient {
    /// Send `state` and return the command received for it, or `None` when the
    /// agent did not answer in time (the core watchdog handles that).
    fn exchange(&mut self, state: &CarState) -> Option<Command>;
}

/// Fixed low speed used by the stub: 300/1000 = 30 % duty, slow enough for
/// bench tests with the wheels in the air.
pub const STUB_SPEED: u16 = 300;

/// Offline stand-in for the Decision API: always answers [`STUB_SPEED`].
#[derive(Debug, Default)]
pub struct LocalStubAgent;

impl AgentClient for LocalStubAgent {
    fn exchange(&mut self, state: &CarState) -> Option<Command> {
        Some(Command {
            seq: state.seq,
            speed: STUB_SPEED,
            flags: 0,
        })
    }
}
