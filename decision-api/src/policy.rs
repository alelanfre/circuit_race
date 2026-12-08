//! Rule-based driving policy (v0): centered -> fast, off-center -> slower,
//! line lost -> stop.
//!
//! This is the "brain" of the v0 system. It is deliberately simple so that
//! the whole control loop can be verified on the bench before any learned
//! policy is introduced.
//!
//! Speed scale: every speed in this module (and in [`Command::speed`]) lives
//! in `0..=1000`, where 0 is stopped and 1000 is full throttle. The car
//! clamps out-of-range values, but this policy never emits them.
//!
//! Line position scale: [`CarState::line_position`] is `-1000..=1000`, where
//! 0 means the line is centered under the car. `None` means the line is lost.
//!
//! The policy never looks at the command history. If the Decision API is
//! slow or unreachable, the car's onboard watchdog holds the last valid speed
//! and then ramps down to zero, so this module does not need timeouts.

use circuit_race_core::protocol::{flags, CarState, Command};

/// Speed when the line is centered (`|position| <= CENTER_BAND`).
/// 800 of 1000 leaves headroom for the watchdog and for battery sag.
pub const FAST_SPEED: u16 = 800;
/// Speed when the line is off-center but still detected.
/// Half of [`FAST_SPEED`] gives the car time to correct its heading.
pub const SLOW_SPEED: u16 = 400;
/// Half-width of the "centered" band in line-position units (-1000..=1000).
/// 250 is one quarter of the full scale on each side of center.
pub const CENTER_BAND: i16 = 250;

/// Decide the next command for `state`. Always echoes `state.seq` so the car
/// can match the command to the snapshot it answers.
///
/// Never panics for any input. `unsigned_abs` is used instead of `abs` so
/// that `i16::MIN` cannot overflow.
pub fn decide(state: &CarState) -> Command {
    // Line lost: speed 0 AND the STOP flag, so the car leaves RUNNING and needs
    // a physical START. Speed 0 alone would keep it RUNNING and let it drive off
    // by itself as soon as the line reappears (e.g. when put back on the track).
    let (speed, flags) = match state.line_position {
        Some(p) if p.unsigned_abs() <= CENTER_BAND.unsigned_abs() => (FAST_SPEED, 0),
        Some(_) => (SLOW_SPEED, 0),
        None => (0, flags::STOP),
    };
    Command {
        seq: state.seq,
        speed,
        flags,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Build a snapshot with the given line position and the default seq.
    fn at(line_position: Option<i16>) -> CarState {
        CarState {
            line_position,
            ..CarState::default()
        }
    }

    /// Build a snapshot with the given sequence number and a centered line.
    fn with_seq(seq: u32) -> CarState {
        CarState {
            seq,
            line_position: Some(0),
            ..CarState::default()
        }
    }

    #[test]
    fn centered_line_is_fast() {
        assert_eq!(decide(&at(Some(0))).speed, FAST_SPEED);
    }

    #[test]
    fn center_band_boundaries_are_fast() {
        assert_eq!(decide(&at(Some(250))).speed, FAST_SPEED);
        assert_eq!(decide(&at(Some(-250))).speed, FAST_SPEED);
    }

    #[test]
    fn just_outside_center_band_is_slow() {
        assert_eq!(decide(&at(Some(251))).speed, SLOW_SPEED);
        assert_eq!(decide(&at(Some(-251))).speed, SLOW_SPEED);
    }

    #[test]
    fn extreme_positions_are_slow() {
        assert_eq!(decide(&at(Some(-1000))).speed, SLOW_SPEED);
        assert_eq!(decide(&at(Some(1000))).speed, SLOW_SPEED);
        assert_eq!(decide(&at(Some(i16::MIN))).speed, SLOW_SPEED);
        assert_eq!(decide(&at(Some(i16::MAX))).speed, SLOW_SPEED);
    }

    #[test]
    fn lost_line_stops() {
        let cmd = decide(&at(None));
        assert_eq!(cmd.speed, 0);
        assert!(cmd.is_stop());
    }

    #[test]
    fn seq_is_echoed() {
        for seq in [0, 42, u32::MAX] {
            assert_eq!(decide(&with_seq(seq)).seq, seq);
        }
    }

    #[test]
    fn flags_are_clear_while_line_is_seen() {
        let inputs = [
            at(Some(0)),
            at(Some(251)),
            at(Some(i16::MIN)),
            at(Some(i16::MAX)),
        ];
        for state in inputs {
            let cmd = decide(&state);
            assert_eq!(cmd.flags, 0);
            assert!(!cmd.is_stop());
        }
    }

    #[test]
    fn speed_never_exceeds_scale() {
        for p in [i16::MIN, -1000, -251, -250, 0, 250, 251, 1000, i16::MAX] {
            assert!(decide(&at(Some(p))).speed <= 1000, "position {p}");
        }
        assert!(decide(&at(None)).speed <= 1000);
    }
}
