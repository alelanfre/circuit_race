//! Speed command (0..=1000) to PWM duty conversion. Forward-only.

/// Full-scale speed in agent commands (HARDWARE.md: 0-1000 maps to 0-100 %).
pub const SPEED_MAX: u16 = 1000;

/// Clamp a speed to `0..=SPEED_MAX`.
pub const fn clamp_speed(speed: u16) -> u16 {
    if speed > SPEED_MAX {
        SPEED_MAX
    } else {
        speed
    }
}

/// Convert a speed (clamped to [`SPEED_MAX`]) into a duty in `0..=duty_max`.
/// Rounds down so that only `SPEED_MAX` yields `duty_max`.
pub const fn speed_to_duty(speed: u16, duty_max: u16) -> u16 {
    let s = clamp_speed(speed) as u32;
    (s * duty_max as u32 / SPEED_MAX as u32) as u16
}

/// Like [`speed_to_duty`], with a minimum effective duty: a DC motor does not
/// turn below some duty, so speeds `1..=SPEED_MAX` map linearly onto
/// `min_duty..=duty_max`, where `min_duty = duty_max * min_permille / 1000`
/// (`min_permille` clamped to 1000). Speed 0 is always duty 0.
///
/// With `min_permille == 0` the result equals [`speed_to_duty`] for every
/// input. Overflow-free: every product is at most `1000 * u16::MAX` in u32,
/// and the result never exceeds `duty_max`.
pub const fn speed_to_duty_min(speed: u16, duty_max: u16, min_permille: u16) -> u16 {
    let s = clamp_speed(speed) as u32;
    if s == 0 {
        return 0;
    }
    let p = if min_permille > 1000 {
        1000
    } else {
        min_permille
    } as u32;
    let max = duty_max as u32;
    let min = max * p / 1000;
    (min + s * (max - min) / SPEED_MAX as u32) as u16
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn maps_and_clamps() {
        assert_eq!(speed_to_duty(0, 1023), 0);
        assert_eq!(speed_to_duty(1000, 1023), 1023);
        assert_eq!(speed_to_duty(500, 1000), 500);
        assert_eq!(speed_to_duty(5000, 255), 255);
        assert_eq!(clamp_speed(1001), 1000);
    }

    #[test]
    fn clamp_speed_bounds() {
        assert_eq!(clamp_speed(0), 0);
        assert_eq!(clamp_speed(999), 999);
        assert_eq!(clamp_speed(1000), 1000);
        assert_eq!(clamp_speed(1001), 1000);
        assert_eq!(clamp_speed(u16::MAX), SPEED_MAX);
    }

    #[test]
    fn duty_for_10_bit_full_scale() {
        assert_eq!(speed_to_duty(0, 1023), 0);
        assert_eq!(speed_to_duty(1, 1023), 1);
        assert_eq!(speed_to_duty(500, 1023), 511); // 511.5 rounds down
        assert_eq!(speed_to_duty(1000, 1023), 1023);
        assert_eq!(speed_to_duty(1001, 1023), 1023);
        assert_eq!(speed_to_duty(5000, 1023), 1023);
        assert_eq!(speed_to_duty(u16::MAX, 1023), 1023);
    }

    #[test]
    fn zero_duty_max_always_zero() {
        for s in [0u16, 1, 500, 1000, u16::MAX] {
            assert_eq!(speed_to_duty(s, 0), 0);
        }
    }

    #[test]
    fn large_duty_max_does_not_overflow() {
        assert_eq!(speed_to_duty(1000, u16::MAX), u16::MAX);
        assert_eq!(speed_to_duty(u16::MAX, u16::MAX), u16::MAX);
        assert_eq!(speed_to_duty(500, u16::MAX), 32767);
    }

    #[test]
    fn duty_is_monotonic_and_bounded() {
        let mut prev = 0u16;
        for s in 0..=SPEED_MAX {
            let d = speed_to_duty(s, 1023);
            assert!(d >= prev, "not monotonic at speed {s}");
            assert!(d <= 1023, "duty {d} above max at speed {s}");
            prev = d;
        }
    }

    #[test]
    fn duty_never_exceeds_duty_max() {
        for duty_max in [1u16, 255, 1023, u16::MAX] {
            for s in (0..=u16::MAX).step_by(7) {
                assert!(speed_to_duty(s, duty_max) <= duty_max);
            }
        }
    }

    #[test]
    fn speed_to_duty_is_const_evaluable() {
        const D: u16 = speed_to_duty(1000, 1023);
        assert_eq!(D, 1023);
    }

    #[test]
    fn min_duty_zero_equals_plain_mapping() {
        for duty_max in [0u16, 1, 255, 1000, 1023, u16::MAX] {
            for s in 0..=1100u16 {
                assert_eq!(
                    speed_to_duty_min(s, duty_max, 0),
                    speed_to_duty(s, duty_max)
                );
            }
        }
    }

    #[test]
    fn min_duty_mapping_is_monotonic_and_bounded() {
        for p in [0u16, 1, 150, 500, 999, 1000, u16::MAX] {
            let mut prev = 0u16;
            for s in 0..=SPEED_MAX {
                let d = speed_to_duty_min(s, 1023, p);
                assert!(d >= prev && d <= 1023, "p={p} s={s} d={d}");
                prev = d;
            }
            assert_eq!(speed_to_duty_min(SPEED_MAX, 1023, p), 1023);
        }
    }

    #[test]
    fn min_duty_endpoints() {
        assert_eq!(speed_to_duty_min(0, 1023, 200), 0);
        assert_eq!(speed_to_duty_min(1, 1023, 200), 204);
        assert_eq!(speed_to_duty_min(1000, 1023, 200), 1023);
        assert_eq!(speed_to_duty_min(1, 1023, 1000), 1023);
        assert_eq!(speed_to_duty_min(1, 1023, u16::MAX), 1023);
        assert_eq!(speed_to_duty_min(u16::MAX, u16::MAX, 300), u16::MAX);
        assert_eq!(speed_to_duty_min(5, 0, 500), 0);
    }
}
