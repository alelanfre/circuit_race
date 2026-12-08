//! Rule-based driving policy (v0): centered -> fast, off-center -> slower,
//! line lost for [`LOST_LINE_STOP_AFTER`] snapshots in a row -> stop.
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
/// Consecutive snapshots without the line before the STOP flag is sent.
/// 3 x 50 ms = 150 ms: enough to ride over a gap, a tight curve or one noisy
/// ADC read, short enough that a car really off the track stops quickly.
pub const LOST_LINE_STOP_AFTER: u16 = 3;

/// Safety limits applied to any [`PolicyParams`] that does not come from the
/// defaults (e.g. proposed by the LLM strategist). Speeds use the 0..=1000
/// scale of [`Command::speed`]. 900 is [`FAST_SPEED`] + 100: the strategist
/// may speed the car up a little, but can never remove the headroom kept for
/// the watchdog and battery sag by driving at full throttle (1000).
pub const SPEED_LIMIT_MAX: u16 = 900;
/// Narrowest allowed center band: below 50 the car would almost never be
/// "centered" and would crawl at `slow_speed`.
pub const CENTER_BAND_MIN: i16 = 50;
/// Widest allowed center band: above 600 the car would keep full speed far
/// off the line, too late to correct in a curve.
pub const CENTER_BAND_MAX: i16 = 600;
/// Fewest snapshots without the line before STOP (1 = stop at once).
pub const LOST_LINE_STOP_AFTER_MIN: u16 = 1;
/// Most snapshots without the line before STOP: 10 x 50 ms = 500 ms, the
/// longest blind run we accept before the car must stop.
pub const LOST_LINE_STOP_AFTER_MAX: u16 = 10;

/// Tunable parameters of the rule-based policy. [`Default`] equals the
/// constants above; any other value must go through [`PolicyParams::clamped`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PolicyParams {
    /// Speed while `|line_position| <= center_band`.
    pub fast_speed: u16,
    /// Speed while the line is seen but off-center.
    pub slow_speed: u16,
    /// Half-width of the centered band, line-position units.
    pub center_band: i16,
    /// Consecutive RUNNING snapshots without the line before STOP.
    pub lost_line_stop_after: u16,
}

impl Default for PolicyParams {
    fn default() -> Self {
        Self {
            fast_speed: FAST_SPEED,
            slow_speed: SLOW_SPEED,
            center_band: CENTER_BAND,
            lost_line_stop_after: LOST_LINE_STOP_AFTER,
        }
    }
}

impl PolicyParams {
    /// Return a copy forced inside the safety limits: speeds `0..=900`,
    /// `center_band` `50..=600`, `lost_line_stop_after` `1..=10`. If
    /// `slow_speed` exceeds `fast_speed` it is lowered to `fast_speed` (never
    /// the other way round: a clamp must not make the car faster).
    pub fn clamped(self) -> Self {
        let fast_speed = self.fast_speed.min(SPEED_LIMIT_MAX);
        Self {
            fast_speed,
            slow_speed: self.slow_speed.min(fast_speed),
            center_band: self.center_band.clamp(CENTER_BAND_MIN, CENTER_BAND_MAX),
            lost_line_stop_after: self
                .lost_line_stop_after
                .clamp(LOST_LINE_STOP_AFTER_MIN, LOST_LINE_STOP_AFTER_MAX),
        }
    }

    /// `true` if the parameters are already inside the safety limits.
    pub fn is_valid(&self) -> bool {
        self.clamped() == *self
    }
}

/// Decide the next command for `state`. Always echoes `state.seq` so the car
/// can match the command to the snapshot it answers. `lost_streak` is the
/// number of consecutive snapshots without the line, this one included
/// (0 when the line is seen). `params` supplies the speeds, the band and the
/// STOP threshold; the calibrated and STOP rules do not depend on them.
///
/// Never panics for any input. `unsigned_abs` is used instead of `abs` so
/// that `i16::MIN` cannot overflow.
pub fn decide(state: &CarState, lost_streak: u16, params: &PolicyParams) -> Command {
    // Line lost briefly: speed 0 without the flag (the motor coasts), so the
    // car can ride over a gap. Lost for LOST_LINE_STOP_AFTER snapshots: speed 0
    // AND the STOP flag, so the car leaves RUNNING and needs a physical START.
    // Speed 0 alone would keep it RUNNING and let it drive off by itself as
    // soon as the line reappears (e.g. when put back on the track).
    // Sensors not calibrated: the car refuses START anyway; answer a plain 0
    // (no STOP) so an IDLE car is not pushed into STOPPED.
    if !state.calibrated {
        return Command {
            seq: state.seq,
            speed: 0,
            flags: 0,
        };
    }
    let (speed, flags) = match state.line_position {
        Some(p) if p.unsigned_abs() <= params.center_band.unsigned_abs() => (params.fast_speed, 0),
        Some(_) => (params.slow_speed, 0),
        None if lost_streak >= params.lost_line_stop_after => (0, flags::STOP),
        None => (0, 0),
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
            calibrated: true,
            ..CarState::default()
        }
    }

    /// Build a snapshot with the given sequence number and a centered line.
    fn with_seq(seq: u32) -> CarState {
        CarState {
            seq,
            line_position: Some(0),
            calibrated: true,
            ..CarState::default()
        }
    }

    #[test]
    fn uncalibrated_car_gets_zero_without_stop() {
        let state = CarState {
            line_position: None,
            calibrated: false,
            ..CarState::default()
        };
        let cmd = decide(&state, LOST_LINE_STOP_AFTER, &PolicyParams::default());
        assert_eq!((cmd.speed, cmd.flags), (0, 0));
    }

    #[test]
    fn centered_line_is_fast() {
        assert_eq!(decide_seen(&at(Some(0))).speed, FAST_SPEED);
    }

    #[test]
    fn center_band_boundaries_are_fast() {
        assert_eq!(decide_seen(&at(Some(250))).speed, FAST_SPEED);
        assert_eq!(decide_seen(&at(Some(-250))).speed, FAST_SPEED);
    }

    #[test]
    fn just_outside_center_band_is_slow() {
        assert_eq!(decide_seen(&at(Some(251))).speed, SLOW_SPEED);
        assert_eq!(decide_seen(&at(Some(-251))).speed, SLOW_SPEED);
    }

    #[test]
    fn extreme_positions_are_slow() {
        assert_eq!(decide_seen(&at(Some(-1000))).speed, SLOW_SPEED);
        assert_eq!(decide_seen(&at(Some(1000))).speed, SLOW_SPEED);
        assert_eq!(decide_seen(&at(Some(i16::MIN))).speed, SLOW_SPEED);
        assert_eq!(decide_seen(&at(Some(i16::MAX))).speed, SLOW_SPEED);
    }

    /// `decide` for a snapshot where the line is seen (streak 0).
    fn decide_seen(state: &CarState) -> Command {
        decide(state, 0, &PolicyParams::default())
    }

    #[test]
    fn briefly_lost_line_coasts_without_stop() {
        for streak in 1..LOST_LINE_STOP_AFTER {
            let cmd = decide(&at(None), streak, &PolicyParams::default());
            assert_eq!(cmd.speed, 0);
            assert!(!cmd.is_stop(), "streak {streak}");
        }
    }

    #[test]
    fn lost_line_stops_after_streak() {
        for streak in [LOST_LINE_STOP_AFTER, u16::MAX] {
            let cmd = decide(&at(None), streak, &PolicyParams::default());
            assert_eq!(cmd.speed, 0);
            assert!(cmd.is_stop());
        }
    }

    #[test]
    fn seq_is_echoed() {
        for seq in [0, 42, u32::MAX] {
            assert_eq!(decide_seen(&with_seq(seq)).seq, seq);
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
            let cmd = decide_seen(&state);
            assert_eq!(cmd.flags, 0);
            assert!(!cmd.is_stop());
        }
    }

    #[test]
    fn speed_never_exceeds_scale() {
        for p in [i16::MIN, -1000, -251, -250, 0, 250, 251, 1000, i16::MAX] {
            assert!(decide_seen(&at(Some(p))).speed <= 1000, "position {p}");
        }
        assert!(decide(&at(None), LOST_LINE_STOP_AFTER, &PolicyParams::default()).speed <= 1000);
    }

    #[test]
    fn default_params_equal_constants() {
        let p = PolicyParams::default();
        assert_eq!(
            (
                p.fast_speed,
                p.slow_speed,
                p.center_band,
                p.lost_line_stop_after
            ),
            (800, 400, 250, 3)
        );
        assert!(p.is_valid());
    }

    #[test]
    fn clamp_forces_values_into_limits() {
        let wild = PolicyParams {
            fast_speed: 5000,
            slow_speed: 4000,
            center_band: 10,
            lost_line_stop_after: 0,
        };
        assert!(!wild.is_valid());
        let c = wild.clamped();
        assert_eq!(
            c,
            PolicyParams {
                fast_speed: SPEED_LIMIT_MAX,
                slow_speed: SPEED_LIMIT_MAX,
                center_band: CENTER_BAND_MIN,
                lost_line_stop_after: 1,
            }
        );
        assert!(c.is_valid());
        let high = PolicyParams {
            center_band: i16::MAX,
            lost_line_stop_after: u16::MAX,
            ..PolicyParams::default()
        }
        .clamped();
        assert_eq!(high.center_band, CENTER_BAND_MAX);
        assert_eq!(high.lost_line_stop_after, LOST_LINE_STOP_AFTER_MAX);
        let negative_band = PolicyParams {
            center_band: -300,
            ..PolicyParams::default()
        };
        assert_eq!(negative_band.clamped().center_band, CENTER_BAND_MIN);
    }

    #[test]
    fn full_throttle_proposal_is_capped_below_full_scale() {
        let full = PolicyParams {
            fast_speed: 1000,
            slow_speed: 1000,
            center_band: 600,
            lost_line_stop_after: LOST_LINE_STOP_AFTER,
        };
        assert!(!full.is_valid());
        let c = full.clamped();
        assert_eq!((c.fast_speed, c.slow_speed), (900, 900));
        assert!(c.fast_speed < 1000);
    }

    #[test]
    fn clamp_lowers_slow_to_fast_never_raises_fast() {
        let inverted = PolicyParams {
            fast_speed: 300,
            slow_speed: 700,
            ..PolicyParams::default()
        }
        .clamped();
        assert_eq!((inverted.fast_speed, inverted.slow_speed), (300, 300));
    }

    #[test]
    fn custom_params_drive_decide() {
        let p = PolicyParams {
            fast_speed: 900,
            slow_speed: 200,
            center_band: 100,
            lost_line_stop_after: 5,
        };
        assert_eq!(decide(&at(Some(100)), 0, &p).speed, 900);
        assert_eq!(decide(&at(Some(-101)), 0, &p).speed, 200);
        // 250 is fast with the defaults but slow with a 100 band.
        assert_eq!(decide(&at(Some(250)), 0, &p).speed, 200);
        let before = decide(&at(None), 4, &p);
        assert_eq!((before.speed, before.is_stop()), (0, false));
        let after = decide(&at(None), 5, &p);
        assert_eq!((after.speed, after.is_stop()), (0, true));
    }

    #[test]
    fn uncalibrated_car_ignores_params() {
        let p = PolicyParams {
            fast_speed: 1000,
            slow_speed: 1000,
            center_band: 600,
            lost_line_stop_after: 1,
        };
        let state = CarState {
            line_position: None,
            calibrated: false,
            ..CarState::default()
        };
        let cmd = decide(&state, 10, &p);
        assert_eq!((cmd.speed, cmd.flags), (0, 0));
    }
}
