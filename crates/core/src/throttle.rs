//! Power-delivery (throttle) shaping between the speed the watchdog decides
//! and the PWM duty.
//!
//! Two independent pieces:
//! - **Acceleration limit** ([`Throttle`]): the applied speed rises by at most
//!   [`ThrottleConfig::accel_per_cycle`] per control cycle towards the target.
//!   Deceleration is immediate (braking is the safe side), and every safety
//!   cut calls [`Throttle::reset`] so the applied speed is 0 at once and the
//!   next start ramps from 0 again.
//! - **Minimum effective duty** ([`ThrottleConfig::min_duty_permille`]): a DC
//!   motor does not turn below some duty, so speeds `1..=1000` are mapped to
//!   `min_duty..=duty_max` (speed 0 stays duty 0). See
//!   [`crate::motor::speed_to_duty_min`].
//!
//! Integer-only, no heap, no panics: all arithmetic is saturating or done in
//! u32 with operands bounded by u16.

use crate::motor::clamp_speed;

/// Default acceleration limit, in speed units (0..=1000) per control cycle.
///
/// 100 per cycle means 0 to full speed in 10 cycles = 0.5 s at 20 Hz. The
/// limit keeps the motor inrush current down (a stalled DC motor draws its
/// full stall current, which sags the 1S LiPo towards the brownout threshold)
/// and avoids wheel slip on launch. 0 disables the limit.
pub const ACCEL_PER_CYCLE: u16 = 100;

/// Default minimum effective duty, in permille of `duty_max`.
///
/// 0 means "no minimum": the mapping is exactly the plain linear
/// [`crate::motor::speed_to_duty`]. The real value (the duty at which the
/// motor starts turning under load) must be calibrated on the bench with the
/// real motor; until then the default keeps today's behaviour (issues.md:
/// "Minimum motor duty not calibrated").
pub const MIN_DUTY_PERMILLE: u16 = 0;

/// Throttle-shaping tunables.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ThrottleConfig {
    /// Maximum rise of the applied speed per control cycle (speed units,
    /// 0..=1000 scale). `0` means **no limit** (the applied speed jumps to
    /// the target at once), not "never accelerate".
    pub accel_per_cycle: u16,
    /// Duty applied at speed 1, in permille of `duty_max` (clamped to 1000).
    /// Speed 0 is always duty 0. `0` keeps the plain linear mapping.
    pub min_duty_permille: u16,
}

impl ThrottleConfig {
    /// Defaults: [`ACCEL_PER_CYCLE`] and [`MIN_DUTY_PERMILLE`].
    pub const fn new() -> Self {
        Self {
            accel_per_cycle: ACCEL_PER_CYCLE,
            min_duty_permille: MIN_DUTY_PERMILLE,
        }
    }
}

impl Default for ThrottleConfig {
    fn default() -> Self {
        Self::new()
    }
}

/// Acceleration limiter. Holds the speed actually applied last cycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Throttle {
    accel_per_cycle: u16,
    applied: u16,
}

impl Throttle {
    /// New shaper with applied speed 0.
    pub const fn new(accel_per_cycle: u16) -> Self {
        Self {
            accel_per_cycle,
            applied: 0,
        }
    }

    /// Speed applied in the last cycle (`0..=SPEED_MAX`).
    pub const fn applied(&self) -> u16 {
        self.applied
    }

    /// Advance one control cycle towards `target` (clamped to
    /// [`crate::motor::SPEED_MAX`])
    /// and return the speed to apply. Rises by at most `accel_per_cycle`
    /// (no limit if 0); drops to the target at once.
    pub const fn step(&mut self, target: u16) -> u16 {
        let target = clamp_speed(target);
        if target <= self.applied || self.accel_per_cycle == 0 {
            self.applied = target;
        } else {
            let next = self.applied.saturating_add(self.accel_per_cycle);
            self.applied = if next < target { next } else { target };
        }
        self.applied
    }

    /// Like [`Throttle::step`], but never rises: the applied speed is held
    /// or lowered to `target`. Used while the agent command is not fresh, so
    /// the car does not keep accelerating on a stale command.
    pub const fn step_no_rise(&mut self, target: u16) -> u16 {
        let target = clamp_speed(target);
        if target < self.applied {
            self.applied = target;
        }
        self.applied
    }

    /// Safety cut: applied speed 0 at once; the next start ramps from 0.
    pub const fn reset(&mut self) {
        self.applied = 0;
    }
}

impl Default for Throttle {
    fn default() -> Self {
        Self::new(ACCEL_PER_CYCLE)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motor::{speed_to_duty_min, SPEED_MAX};

    #[test]
    fn defaults() {
        let c = ThrottleConfig::new();
        assert_eq!(c.accel_per_cycle, 100);
        assert_eq!(c.min_duty_permille, 0);
        assert_eq!(ThrottleConfig::default(), c);
        assert_eq!(Throttle::default().applied(), 0);
    }

    #[test]
    fn ramps_in_fixed_steps_and_lands_on_target() {
        let mut t = Throttle::new(100);
        let seq: [u16; 10] = core::array::from_fn(|_| t.step(1000));
        assert_eq!(seq, [100, 200, 300, 400, 500, 600, 700, 800, 900, 1000]);
        assert_eq!(t.step(1000), 1000, "stays on target");
    }

    #[test]
    fn lands_exactly_on_non_multiple_target() {
        let mut t = Throttle::new(100);
        assert_eq!(t.step(250), 100);
        assert_eq!(t.step(250), 200);
        assert_eq!(t.step(250), 250);
        assert_eq!(t.step(250), 250);
    }

    #[test]
    fn deceleration_is_immediate() {
        let mut t = Throttle::new(100);
        for _ in 0..10 {
            t.step(1000);
        }
        assert_eq!(t.step(300), 300);
        assert_eq!(t.step(0), 0);
        assert_eq!(t.step(1000), 100, "ramps again from 0");
    }

    #[test]
    fn reset_drops_to_zero_and_ramps_from_zero() {
        let mut t = Throttle::new(100);
        for _ in 0..5 {
            t.step(1000);
        }
        assert_eq!(t.applied(), 500);
        t.reset();
        assert_eq!(t.applied(), 0);
        assert_eq!(t.step(1000), 100);
    }

    #[test]
    fn zero_accel_means_no_limit() {
        let mut t = Throttle::new(0);
        assert_eq!(t.step(1000), 1000);
        assert_eq!(t.step(1), 1);
        assert_eq!(t.step(777), 777);
    }

    #[test]
    fn step_no_rise_holds_or_lowers() {
        let mut t = Throttle::new(100);
        t.step(1000);
        t.step(1000);
        assert_eq!(t.step_no_rise(1000), 200, "no rise");
        assert_eq!(t.step_no_rise(150), 150, "lowers at once");
        assert_eq!(t.step_no_rise(u16::MAX), 150);
    }

    #[test]
    fn extreme_inputs_do_not_overflow() {
        let mut t = Throttle::new(u16::MAX);
        assert_eq!(t.step(u16::MAX), SPEED_MAX);
        assert_eq!(t.step(u16::MAX), SPEED_MAX);
        let mut t = Throttle::new(999);
        assert_eq!(t.step(u16::MAX), 999);
        assert_eq!(t.step(u16::MAX), SPEED_MAX);
        let mut t = Throttle::new(1);
        assert_eq!(t.step(u16::MAX), 1);
    }

    #[test]
    fn min_duty_mapping_endpoints() {
        // 20 % minimum on a 10-bit PWM: min duty = 1023 * 200 / 1000 = 204.
        assert_eq!(speed_to_duty_min(0, 1023, 200), 0);
        assert_eq!(speed_to_duty_min(1, 1023, 200), 204);
        assert_eq!(speed_to_duty_min(1000, 1023, 200), 1023);
        assert_eq!(speed_to_duty_min(u16::MAX, u16::MAX, u16::MAX), u16::MAX);
        assert_eq!(speed_to_duty_min(1, u16::MAX, u16::MAX), u16::MAX);
        assert_eq!(speed_to_duty_min(0, u16::MAX, u16::MAX), 0);
    }
}
