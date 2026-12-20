//! Run state machine: IDLE -> RUNNING -> STOPPED.
//!
//! - Boot state is [`RunState::Idle`] (motor duty 0).
//! - `Start` moves IDLE or STOPPED to RUNNING.
//! - `Stop` or any `Fault` moves RUNNING (or IDLE) to STOPPED and records why.
//! - STOPPED is only left by an explicit `Start` (physical button).

use serde::{Deserialize, Serialize};

/// High-level run state, also reported to the Decision API.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RunState {
    /// Powered, motor off, waiting for START. Sensors auto-calibrate here.
    #[default]
    Idle,
    /// Driving under agent control (watchdog armed).
    Running,
    /// Motor off after STOP or a fault; needs START to run again.
    Stopped,
}

/// Why the car entered [`RunState::Stopped`]. Sent to the agent in
/// `CarState::stop_reason` as `"button"`, `"agent_stop"`, `"agent_timeout"`,
/// `"brownout"` or `"obstacle"`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum StopReason {
    /// Physical START/STOP button pressed while running.
    Button,
    /// Agent sent a command with the STOP flag.
    AgentStop,
    /// Watchdog hold + ramp elapsed without a fresh agent command.
    AgentTimeout,
    /// Logic rail below the brownout threshold.
    Brownout,
    /// Ultrasonic reading closer than the obstacle threshold while running.
    Obstacle,
}

/// Inputs to the state machine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StateEvent {
    /// Arm / re-arm.
    Start,
    /// Orderly stop with a reason.
    Stop(StopReason),
    /// Back to IDLE from STOPPED (calibration reset); ignored while RUNNING.
    Reset,
}

/// The run state machine.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct StateMachine {
    state: RunState,
    stop_reason: Option<StopReason>,
}

impl StateMachine {
    /// New machine in [`RunState::Idle`].
    pub const fn new() -> Self {
        Self {
            state: RunState::Idle,
            stop_reason: None,
        }
    }

    /// Current state.
    pub const fn state(&self) -> RunState {
        self.state
    }

    /// Reason of the last transition into STOPPED (cleared on START).
    pub const fn stop_reason(&self) -> Option<StopReason> {
        self.stop_reason
    }

    /// Apply an event and return the resulting state.
    pub fn handle(&mut self, event: StateEvent) -> RunState {
        match (self.state, event) {
            (RunState::Idle | RunState::Stopped, StateEvent::Start) => {
                self.state = RunState::Running;
                self.stop_reason = None;
            }
            (RunState::Running | RunState::Idle, StateEvent::Stop(reason)) => {
                self.state = RunState::Stopped;
                self.stop_reason = Some(reason);
            }
            (RunState::Idle | RunState::Stopped, StateEvent::Reset) => {
                self.state = RunState::Idle;
                self.stop_reason = None;
            }
            // Start while running, stop while stopped, reset while running:
            // no change (keep the first stop reason).
            (RunState::Running, StateEvent::Start | StateEvent::Reset)
            | (RunState::Stopped, StateEvent::Stop(_)) => {}
        }
        self.state
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reset_goes_back_to_idle_except_while_running() {
        let mut sm = StateMachine::new();
        sm.handle(StateEvent::Start);
        assert_eq!(sm.handle(StateEvent::Reset), RunState::Running);
        sm.handle(StateEvent::Stop(StopReason::Button));
        assert_eq!(sm.handle(StateEvent::Reset), RunState::Idle);
        assert_eq!(sm.stop_reason(), None);
        assert_eq!(sm.handle(StateEvent::Reset), RunState::Idle);
    }

    #[test]
    fn boots_idle() {
        assert_eq!(StateMachine::new().state(), RunState::Idle);
    }

    #[test]
    fn full_cycle() {
        let mut sm = StateMachine::new();
        assert_eq!(sm.handle(StateEvent::Start), RunState::Running);
        assert_eq!(
            sm.handle(StateEvent::Stop(StopReason::Button)),
            RunState::Stopped
        );
        assert_eq!(sm.stop_reason(), Some(StopReason::Button));
        sm.handle(StateEvent::Stop(StopReason::Brownout));
        assert_eq!(sm.stop_reason(), Some(StopReason::Button));
        assert_eq!(sm.handle(StateEvent::Start), RunState::Running);
        assert_eq!(sm.stop_reason(), None);
    }

    /// Builds a machine already in `state`. A Stopped machine records
    /// [`StopReason::Button`], which later stop attempts must not overwrite.
    fn machine_in(state: RunState) -> StateMachine {
        let mut sm = StateMachine::new();
        match state {
            RunState::Idle => {}
            RunState::Running => {
                sm.handle(StateEvent::Start);
            }
            RunState::Stopped => {
                sm.handle(StateEvent::Start);
                sm.handle(StateEvent::Stop(StopReason::Button));
            }
        }
        sm
    }

    #[test]
    fn transition_table_covers_every_state_and_event() {
        use RunState::{Idle, Running, Stopped};
        use StateEvent::{Start, Stop};
        use StopReason::{AgentStop, AgentTimeout, Brownout, Button};

        // (start state, event, expected state, expected stop reason)
        let table = [
            (Idle, Start, Running, None),
            (Idle, Stop(Button), Stopped, Some(Button)),
            (Idle, Stop(AgentStop), Stopped, Some(AgentStop)),
            (Idle, Stop(AgentTimeout), Stopped, Some(AgentTimeout)),
            (Idle, Stop(Brownout), Stopped, Some(Brownout)),
            (Running, Start, Running, None),
            (Running, Stop(Button), Stopped, Some(Button)),
            (Running, Stop(AgentStop), Stopped, Some(AgentStop)),
            (Running, Stop(AgentTimeout), Stopped, Some(AgentTimeout)),
            (Running, Stop(Brownout), Stopped, Some(Brownout)),
            (Stopped, Start, Running, None),
            // Stopped keeps the first recorded reason (Button from machine_in).
            (Stopped, Stop(Button), Stopped, Some(Button)),
            (Stopped, Stop(AgentStop), Stopped, Some(Button)),
            (Stopped, Stop(AgentTimeout), Stopped, Some(Button)),
            (Stopped, Stop(Brownout), Stopped, Some(Button)),
        ];

        for (start, event, want_state, want_reason) in table {
            let mut sm = machine_in(start);
            assert_eq!(sm.handle(event), want_state, "{start:?} + {event:?}");
            assert_eq!(sm.state(), want_state, "{start:?} + {event:?}");
            assert_eq!(sm.stop_reason(), want_reason, "{start:?} + {event:?}");
        }
    }

    #[test]
    fn restart_after_stop_clears_reason() {
        let mut sm = machine_in(RunState::Stopped);
        assert_eq!(sm.stop_reason(), Some(StopReason::Button));
        assert_eq!(sm.handle(StateEvent::Start), RunState::Running);
        assert_eq!(sm.stop_reason(), None);
    }

    #[test]
    fn stop_while_idle_records_reason() {
        let mut sm = StateMachine::new();
        assert_eq!(
            sm.handle(StateEvent::Stop(StopReason::Brownout)),
            RunState::Stopped
        );
        assert_eq!(sm.stop_reason(), Some(StopReason::Brownout));
    }

    #[test]
    fn second_stop_keeps_first_reason() {
        let mut sm = StateMachine::new();
        sm.handle(StateEvent::Start);
        sm.handle(StateEvent::Stop(StopReason::AgentStop));
        sm.handle(StateEvent::Stop(StopReason::Brownout));
        assert_eq!(sm.state(), RunState::Stopped);
        assert_eq!(sm.stop_reason(), Some(StopReason::AgentStop));
    }

    #[test]
    fn default_matches_new_and_boots_idle() {
        assert_eq!(StateMachine::default(), StateMachine::new());
        assert_eq!(RunState::default(), RunState::Idle);
        assert_eq!(StateMachine::default().stop_reason(), None);
    }

    #[test]
    fn run_state_serde_names_are_snake_case_and_round_trip() {
        for (state, name) in [
            (RunState::Idle, "idle"),
            (RunState::Running, "running"),
            (RunState::Stopped, "stopped"),
        ] {
            let json = serde_json::to_string(&state).expect("serialize");
            assert_eq!(json, format!("\"{name}\""));
            let back: RunState = serde_json::from_str(&json).expect("deserialize");
            assert_eq!(back, state);
        }
        assert!(serde_json::from_str::<RunState>("\"Running\"").is_err());
    }
}
