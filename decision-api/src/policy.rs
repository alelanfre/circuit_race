//! Rule-based driving policy: fast while centered, then a continuous
//! slow-down as the line moves off-center (plus an extra penalty while it
//! is moving away from the center), and stop when the line is lost for
//! [`LOST_LINE_STOP_AFTER`] snapshots in a row.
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

/// Speed at the center and throughout the center band
/// (`|position| <= CENTER_BAND`).
/// 800 of 1000 leaves headroom for the watchdog and for battery sag.
pub const FAST_SPEED: u16 = 800;
/// Speed at the edge of the line-position scale (`|position| = 1000`), and
/// the floor for the derivative penalty while the line is seen.
/// Half of [`FAST_SPEED`] gives the car time to correct its heading.
pub const SLOW_SPEED: u16 = 400;
/// Half-width of the "centered" band in line-position units (-1000..=1000).
/// 250 is one quarter of the full scale on each side of center. Inside the
/// band the speed stays at [`FAST_SPEED`]; outside it falls linearly to
/// [`SLOW_SPEED`] at `|position| = 1000`, with no jump at the band edge.
pub const CENTER_BAND: i16 = 250;
/// Derivative penalty gain: speed units subtracted per 1000 line-position
/// units per second of outward motion (`d|position|/dt > 0`). At the
/// default 100, drifting out by 100 position units in one 50 ms cycle
/// (2000 units/s) costs 200 speed; a gentle 250 units over 250 ms
/// (1000 units/s) costs 100. Motion back toward the center is never
/// penalized. Tune from session logs: raise it if the car leaves the line
/// in fast curves, lower it if commands sag on sensor noise.
pub const DERIVATIVE_GAIN: u16 = 100;
/// Nominal snapshot period of the car (20 Hz). The derivative uses the
/// actual uptime gap between snapshots, not this value; it only documents
/// the cadence the gain above was chosen for.
pub const NOMINAL_PERIOD_MS: u32 = 50;
/// Shortest gap used for the derivative. A newer snapshot arriving sooner
/// (bridge or network bunching) is treated as this old, so a small position
/// step cannot turn into an unbounded rate.
pub const DERIVATIVE_MIN_GAP_MS: u32 = 25;
/// Longest gap used for the derivative (5 nominal cycles). Older history
/// is stale: after a longer silence, a reboot or a line-lost episode, the
/// first seen position starts fresh with no penalty.
pub const DERIVATIVE_MAX_GAP_MS: u32 = 250;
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
/// Largest derivative gain the strategist may set: at 300, an outward drift
/// of 1000 position units/s already costs 300 speed (the result is still
/// floored at `slow_speed`). 0 disables the derivative term.
pub const DERIVATIVE_GAIN_MAX: u16 = 300;

/// Tunable parameters of the rule-based policy. [`Default`] equals the
/// constants above; any other value must go through [`PolicyParams::clamped`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PolicyParams {
    /// Speed at the center and throughout the center band.
    pub fast_speed: u16,
    /// Speed at `|line_position| = 1000`; also the derivative floor.
    pub slow_speed: u16,
    /// Half-width of the centered band, line-position units. Outside the
    /// band the speed interpolates linearly from `fast_speed` at the edge
    /// to `slow_speed` at the edge of the position scale.
    pub center_band: i16,
    /// Consecutive RUNNING snapshots without the line before STOP.
    pub lost_line_stop_after: u16,
    /// Derivative penalty gain, speed units per 1000 position units/s of
    /// outward motion. See [`DERIVATIVE_GAIN`].
    pub derivative_gain: u16,
}

impl Default for PolicyParams {
    fn default() -> Self {
        Self {
            fast_speed: FAST_SPEED,
            slow_speed: SLOW_SPEED,
            center_band: CENTER_BAND,
            lost_line_stop_after: LOST_LINE_STOP_AFTER,
            derivative_gain: DERIVATIVE_GAIN,
        }
    }
}

impl PolicyParams {
    /// Return a copy forced inside the safety limits: speeds `0..=900`,
    /// `center_band` `50..=600`, `lost_line_stop_after` `1..=10`,
    /// `derivative_gain` `0..=300`. If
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
            derivative_gain: self.derivative_gain.min(DERIVATIVE_GAIN_MAX),
        }
    }

    /// `true` if the parameters are already inside the safety limits.
    pub fn is_valid(&self) -> bool {
        self.clamped() == *self
    }
}

/// Outward line speed between two seen positions, in position units per
/// second: how fast `|position|` grew over `gap_ms`. Returning toward the
/// center (or crossing it without `|position|` growing) gives 0, so it is
/// never penalized. A gap of 0 or over [`DERIVATIVE_MAX_GAP_MS`] is stale
/// history and also gives 0; shorter gaps are floored at
/// [`DERIVATIVE_MIN_GAP_MS`] so bunched snapshots cannot fake a huge rate.
/// This is a magnitude derivative: `-100 -> +500` counts as moving out by
/// 400, `-500 -> +500` as no outward motion.
pub fn outward_rate_per_sec(previous: i16, position: i16, gap_ms: u32) -> u32 {
    if gap_ms == 0 || gap_ms > DERIVATIVE_MAX_GAP_MS {
        return 0;
    }
    let outward = u32::from(position.unsigned_abs().min(1000))
        .saturating_sub(u32::from(previous.unsigned_abs().min(1000)));
    // outward <= 1000 and the floored gap >= 25 ms, so this cannot overflow.
    outward * 1000 / gap_ms.max(DERIVATIVE_MIN_GAP_MS)
}

/// Continuous base speed for a seen line at `position`, before the
/// derivative penalty: `fast_speed` throughout the center band, then a
/// linear fall to `slow_speed` at `|position| = 1000` (positions beyond
/// the scale, which the API rejects, are treated as the edge). Monotone
/// non-increasing in `|position|` and continuous at the band edge: one
/// position unit past the edge costs at most a few speed units, never the
/// old fast/slow jump. `slow_speed` above `fast_speed` (unclamped params)
/// is treated as `fast_speed`, so the result never exceeds `fast_speed`.
fn base_speed(position: i16, params: &PolicyParams) -> u16 {
    let fast = params.fast_speed;
    let slow = params.slow_speed.min(fast);
    let band = u32::from(params.center_band.unsigned_abs());
    let offset = u32::from(position.unsigned_abs().min(1000));
    if offset <= band || band >= 1000 {
        return fast;
    }
    // Linear interpolation, rounded to nearest. Even unclamped speeds fit:
    // span <= u16::MAX and past_band <= 1000, so u32 cannot overflow.
    let span = u32::from(fast - slow);
    let past_band = offset - band;
    let fall = (span * past_band + (1000 - band) / 2) / (1000 - band);
    fast - fall as u16
}

/// Decide the next command for `state`, with no derivative history (the
/// first snapshot of a car, or a caller that does not track motion).
/// See [`decide_with_outward_rate`].
pub fn decide(state: &CarState, lost_streak: u16, params: &PolicyParams) -> Command {
    decide_with_outward_rate(state, lost_streak, params, 0)
}

/// Decide the next command for `state`. Always echoes `state.seq` so the car
/// can match the command to the snapshot it answers. `lost_streak` is the
/// number of consecutive snapshots without the line, this one included
/// (0 when the line is seen). `params` supplies the speeds, the band, the
/// STOP threshold and the derivative gain; the calibrated and STOP rules do
/// not depend on them. `outward_rate_per_sec` is the recent outward line
/// speed for this car (see [`outward_rate_per_sec`]; 0 when unknown): the
/// commanded speed is the continuous [`base_speed`] minus
/// `derivative_gain * outward_rate / 1000`, floored at `slow_speed` while
/// the line is seen and never above `fast_speed`.
///
/// Never panics for any input. `unsigned_abs` is used instead of `abs` so
/// that `i16::MIN` cannot overflow.
pub fn decide_with_outward_rate(
    state: &CarState,
    lost_streak: u16,
    params: &PolicyParams,
    outward_rate_per_sec: u32,
) -> Command {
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
        Some(position) => {
            let base = base_speed(position, params);
            // Penalty in u64 so an absurd rate cannot overflow; the floor
            // keeps a seen line at slow_speed or above, however fast it is
            // leaving, and base_speed already caps at fast_speed.
            let penalty = (u64::from(params.derivative_gain) * u64::from(outward_rate_per_sec)
                / 1000)
                .min(u64::from(u16::MAX)) as u16;
            let floor = params.slow_speed.min(params.fast_speed);
            (base.saturating_sub(penalty).max(floor), 0)
        }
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
    fn just_outside_center_band_barely_slows() {
        // Continuous policy: 1 unit past the edge costs 1 speed unit
        // (400 * 1 / 750 rounds to 1), not the old 800 -> 400 jump.
        assert_eq!(decide_seen(&at(Some(251))).speed, FAST_SPEED - 1);
        assert_eq!(decide_seen(&at(Some(-251))).speed, FAST_SPEED - 1);
    }

    #[test]
    fn speed_interpolates_between_band_and_edge() {
        // Halfway from the band edge (250) to the scale edge (1000) the
        // speed is halfway from fast to slow; 900 is 650/750 of the way.
        assert_eq!(decide_seen(&at(Some(625))).speed, 600);
        assert_eq!(decide_seen(&at(Some(-625))).speed, 600);
        assert_eq!(decide_seen(&at(Some(900))).speed, 453);
    }

    #[test]
    fn speed_is_monotone_and_never_jumps() {
        let mut previous = FAST_SPEED;
        for position in 0..=1000 {
            let speed = decide_seen(&at(Some(position))).speed;
            assert!(
                speed <= previous,
                "position {position}: {speed} > {previous}"
            );
            // One position unit can cost at most 1 speed unit at the
            // defaults (400 over 750 units), so no step anywhere.
            assert!(
                previous - speed <= 1,
                "position {position}: jump {previous} -> {speed}"
            );
            previous = speed;
        }
        assert_eq!(previous, SLOW_SPEED);
    }

    #[test]
    fn oscillating_around_band_edge_barely_moves_command() {
        // No reusable policy simulation harness exists (crates/core/tests/
        // sim.rs simulates the onboard controller, which never sees the
        // policy), so this drives decide() the way the router does: rate
        // from the previous seen position over one nominal cycle.
        let params = PolicyParams::default();
        let mut previous_position = 249;
        let mut speeds = Vec::new();
        for position in [249, 251, 249, 251, 249, 251] {
            let rate = outward_rate_per_sec(previous_position, position, NOMINAL_PERIOD_MS);
            speeds.push(decide_with_outward_rate(&at(Some(position)), 0, &params, rate).speed);
            previous_position = position;
        }
        // Old policy alternated 800/400; now the whole swing is 5 units
        // (799 base at 251, minus 4 for the 40 units/s outward step).
        assert_eq!(speeds, [800, 795, 800, 795, 800, 795]);
    }

    #[test]
    fn extreme_positions_are_slow() {
        // The scale edge is exactly slow_speed, as before; beyond-scale
        // values (rejected by the API) are treated as the edge.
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
                p.lost_line_stop_after,
                p.derivative_gain
            ),
            (800, 400, 250, 3, 100)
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
            derivative_gain: 5000,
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
                derivative_gain: DERIVATIVE_GAIN_MAX,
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
            ..PolicyParams::default()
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
            ..PolicyParams::default()
        };
        assert_eq!(decide(&at(Some(100)), 0, &p).speed, 900);
        // Continuous: 1 unit past a 100 band costs 1 (700 / 900 rounds to 1),
        // and 250 is 150/900 of the way from 900 down to 200.
        assert_eq!(decide(&at(Some(-101)), 0, &p).speed, 899);
        assert_eq!(decide(&at(Some(250)), 0, &p).speed, 783);
        assert_eq!(decide(&at(Some(1000)), 0, &p).speed, 200);
        let before = decide(&at(None), 4, &p);
        assert_eq!((before.speed, before.is_stop()), (0, false));
        let after = decide(&at(None), 5, &p);
        assert_eq!((after.speed, after.is_stop()), (0, true));
    }

    #[test]
    fn outward_rate_only_counts_moving_away() {
        // 250 -> 500 in one cycle: 250 units / 50 ms = 5000 units/s.
        assert_eq!(outward_rate_per_sec(250, 500, 50), 5000);
        assert_eq!(outward_rate_per_sec(-250, -500, 50), 5000);
        // Returning, crossing without growing |position|, and standing
        // still are never penalized.
        assert_eq!(outward_rate_per_sec(500, 250, 50), 0);
        assert_eq!(outward_rate_per_sec(-500, 500, 50), 0);
        assert_eq!(outward_rate_per_sec(500, 500, 50), 0);
        // Crossing and ending further out counts the magnitude growth.
        assert_eq!(outward_rate_per_sec(-100, 500, 50), 8000);
    }

    #[test]
    fn outward_rate_handles_gaps() {
        // Same step over a longer gap is a slower drift.
        assert_eq!(outward_rate_per_sec(0, 250, 250), 1000);
        // Stale or zero gaps give no derivative at all.
        assert_eq!(outward_rate_per_sec(0, 1000, 251), 0);
        assert_eq!(outward_rate_per_sec(0, 1000, 0), 0);
        // Bunched snapshots: the gap is floored at 25 ms, so 50 units in
        // 10 ms reads as 2000 units/s, not 5000.
        assert_eq!(outward_rate_per_sec(0, 50, 10), 2000);
    }

    #[test]
    fn derivative_penalty_slows_outward_motion_only() {
        let params = PolicyParams::default();
        // At 500 the base speed is 667. Arriving there from 250 in one
        // cycle (5000 units/s) would cost 500, floored at slow_speed.
        let outward = decide_with_outward_rate(&at(Some(500)), 0, &params, 5000);
        assert_eq!(outward.speed, SLOW_SPEED);
        // A gentle drift (1000 units/s) costs exactly the gain: 100.
        let gentle = decide_with_outward_rate(&at(Some(500)), 0, &params, 1000);
        assert_eq!(gentle.speed, 567);
        // Returning (rate 0) keeps the full base speed.
        let returning = decide_with_outward_rate(&at(Some(500)), 0, &params, 0);
        assert_eq!(returning.speed, 667);
        // Even inside the band, leaving fast is penalized (but floored).
        let leaving = decide_with_outward_rate(&at(Some(250)), 0, &params, 1000);
        assert_eq!(leaving.speed, 700);
    }

    #[test]
    fn derivative_gain_zero_disables_and_extremes_clamp() {
        let off = PolicyParams {
            derivative_gain: 0,
            ..PolicyParams::default()
        };
        assert_eq!(
            decide_with_outward_rate(&at(Some(500)), 0, &off, u32::MAX).speed,
            667
        );
        // Strategist extremes: gain clamped to 300, speeds to 900, and the
        // command still never exceeds fast_speed nor drops below slow.
        let wild = PolicyParams {
            fast_speed: 5000,
            slow_speed: 4000,
            center_band: 600,
            lost_line_stop_after: 3,
            derivative_gain: u16::MAX,
        }
        .clamped();
        assert_eq!(wild.derivative_gain, DERIVATIVE_GAIN_MAX);
        for rate in [0, 1000, u32::MAX] {
            let speed = decide_with_outward_rate(&at(Some(1000)), 0, &wild, rate).speed;
            assert!((wild.slow_speed..=wild.fast_speed).contains(&speed));
        }
        // Unclamped inverted speeds never command above fast_speed.
        let inverted = PolicyParams {
            fast_speed: 300,
            slow_speed: 700,
            ..PolicyParams::default()
        };
        assert_eq!(decide(&at(Some(1000)), 0, &inverted).speed, 300);
    }

    #[test]
    fn uncalibrated_car_ignores_params() {
        let p = PolicyParams {
            fast_speed: 1000,
            slow_speed: 1000,
            center_band: 600,
            lost_line_stop_after: 1,
            ..PolicyParams::default()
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
