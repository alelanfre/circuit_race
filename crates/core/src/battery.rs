//! Logic-battery voltage from the ADC reading of the sense divider.
//!
//! The 1S LiPo that feeds the logic rail is wired to GPIO7 (ADC1_CH6) through
//! a 2:1 resistive divider (HARDWARE.md, pins.md): the pin sees half the cell
//! voltage, so a full 4.2 V cell reads 2.1 V at the pin, inside the ~0-3.1 V
//! range of the ESP32-S3 ADC at 11 dB attenuation. The firmware gets the pin
//! voltage in millivolts from esp-hal's ADC calibration, takes
//! [`BATTERY_SAMPLES`] conversions per control cycle and calls
//! [`battery_mv_from_pin_samples`]; this module only does the arithmetic, so
//! it is host-tested.
//!
//! The median of the conversions is used, not one sample: the controller
//! stops a running car on the first reading below the brownout threshold
//! (`control::BROWNOUT_MV`, immediate by design, issues.md), so one noisy
//! conversion that lands low but still in range must not count. A median
//! rejects one outlier in either direction; an average would not (one near-0
//! conversion would drag a healthy cell into the brownout band).
//!
//! A reading outside [`MIN_PLAUSIBLE_MV`]..=[`MAX_PLAUSIBLE_MV`] is reported as
//! `None` ("not measured"), never as a voltage: a broken divider or an open
//! wire reads near 0 mV, and a calibration underflow wraps to ~65535 mV. Either
//! as a number would fake a brownout (or hide one); as `None` the controller
//! treats the battery as unknown, exactly as when the sense is not fitted.

/// Divider ratio: battery voltage = pin voltage x `DIVIDER_RATIO`. Two equal
/// resistors (2:1 divider, HARDWARE.md) halve the cell voltage, so the
/// firmware multiplies the pin reading by 2.
pub const DIVIDER_RATIO: u16 = 2;

/// Lowest battery voltage (mV) accepted as a real 1S LiPo reading. A LiPo
/// under load can sag below its 3.0 V cut-off for a moment; 2500 mV leaves
/// margin for that while still rejecting the near-0 reading of an open
/// divider. Anything that plausible but below the brownout threshold
/// (`control::BROWNOUT_MV`, 3300 mV) still stops the car.
pub const MIN_PLAUSIBLE_MV: u16 = 2500;

/// Highest battery voltage (mV) accepted as a real 1S LiPo reading. A full
/// cell is 4.2 V (4.35 V for LiHV cells); 4500 mV covers that plus divider and
/// ADC tolerance, and rejects readings a single cell cannot produce.
pub const MAX_PLAUSIBLE_MV: u16 = 4500;

/// Battery voltage in mV from the calibrated pin voltage `pin_mv`, or `None`
/// when the result is outside [`MIN_PLAUSIBLE_MV`]..=[`MAX_PLAUSIBLE_MV`].
/// The multiplication saturates, so a huge `pin_mv` cannot wrap into range.
pub const fn battery_mv_from_pin_mv(pin_mv: u16) -> Option<u16> {
    let mv = pin_mv.saturating_mul(DIVIDER_RATIO);
    if mv >= MIN_PLAUSIBLE_MV && mv <= MAX_PLAUSIBLE_MV {
        Some(mv)
    } else {
        None
    }
}

/// ADC conversions per battery reading (about 25 us each on the ESP32-S3).
pub const BATTERY_SAMPLES: usize = 3;

/// Median of three values.
const fn median3(a: u16, b: u16, c: u16) -> u16 {
    let (lo, hi) = if a <= b { (a, b) } else { (b, a) };
    if c <= lo {
        lo
    } else if c >= hi {
        hi
    } else {
        c
    }
}

/// Battery voltage in mV from [`BATTERY_SAMPLES`] calibrated pin readings
/// taken back to back: the median pin voltage, then
/// [`battery_mv_from_pin_mv`]. A single outlier conversion (noise, a near-0
/// or wrapped value) cannot change the result.
pub const fn battery_mv_from_pin_samples(pin_mv: [u16; BATTERY_SAMPLES]) -> Option<u16> {
    battery_mv_from_pin_mv(median3(pin_mv[0], pin_mv[1], pin_mv[2]))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::control::BROWNOUT_MV;

    #[test]
    fn mid_range_reading_is_doubled() {
        // 1950 mV at the pin = 3900 mV cell (nominal 1S LiPo).
        assert_eq!(battery_mv_from_pin_mv(1950), Some(3900));
    }

    #[test]
    fn bounds_are_inclusive() {
        assert_eq!(battery_mv_from_pin_mv(1250), Some(MIN_PLAUSIBLE_MV));
        assert_eq!(battery_mv_from_pin_mv(2250), Some(MAX_PLAUSIBLE_MV));
    }

    #[test]
    fn just_outside_bounds_is_unknown() {
        assert_eq!(battery_mv_from_pin_mv(1249), None); // 2498 mV
        assert_eq!(battery_mv_from_pin_mv(2251), None); // 4502 mV
    }

    #[test]
    fn open_divider_reads_unknown_not_brownout() {
        assert_eq!(battery_mv_from_pin_mv(0), None);
        assert_eq!(battery_mv_from_pin_mv(5), None);
    }

    #[test]
    fn calibration_underflow_saturates_to_unknown() {
        // esp-hal's curve calibration can wrap a negative result to ~65535.
        assert_eq!(battery_mv_from_pin_mv(u16::MAX), None);
        assert_eq!(battery_mv_from_pin_mv(u16::MAX / 2 + 1), None);
        // Without saturation 34000 x 2 would wrap to 2464 mV; saturating
        // keeps it at 65535, out of range.
        assert_eq!(battery_mv_from_pin_mv(34_000), None);
    }

    #[test]
    fn plausible_low_cell_still_reaches_brownout() {
        // A sagging but real cell is reported, so the controller can stop
        // the car on it.
        let mv = battery_mv_from_pin_mv(1500).unwrap();
        assert_eq!(mv, 3000);
        assert!(mv < BROWNOUT_MV);
        const { assert!(MIN_PLAUSIBLE_MV < BROWNOUT_MV) };
    }

    #[test]
    fn median3_picks_middle_in_every_order() {
        for (a, b, c) in [
            (1, 2, 3),
            (1, 3, 2),
            (2, 1, 3),
            (2, 3, 1),
            (3, 1, 2),
            (3, 2, 1),
        ] {
            assert_eq!(median3(a, b, c), 2);
        }
        assert_eq!(median3(5, 5, 1), 5);
        assert_eq!(median3(1, 5, 5), 5);
    }

    #[test]
    fn one_low_conversion_does_not_fake_a_brownout() {
        // Healthy cell at 3400 mV (1700 mV at the pin). One conversion reads
        // 1640 mV (3280 mV, in range and below the threshold): ignored.
        for samples in [[1640, 1700, 1700], [1700, 1640, 1700], [1700, 1700, 1640]] {
            let mv = battery_mv_from_pin_samples(samples).unwrap();
            assert_eq!(mv, 3400);
            assert!(mv >= BROWNOUT_MV);
        }
    }

    #[test]
    fn one_out_of_range_conversion_is_ignored() {
        // A near-0 or wrapped conversion neither hides the cell nor drags it
        // into the brownout band (an average of [0, 1950, 1950] would read
        // 2600 mV).
        assert_eq!(battery_mv_from_pin_samples([0, 1950, 1950]), Some(3900));
        assert_eq!(
            battery_mv_from_pin_samples([1950, u16::MAX, 1950]),
            Some(3900)
        );
    }

    #[test]
    fn a_real_low_cell_still_reads_low() {
        // Two of three conversions below the threshold is a real reading.
        let mv = battery_mv_from_pin_samples([1600, 1700, 1600]).unwrap();
        assert_eq!(mv, 3200);
        assert!(mv < BROWNOUT_MV);
    }

    #[test]
    fn open_divider_still_reads_unknown() {
        assert_eq!(battery_mv_from_pin_samples([0, 3, 1]), None);
    }
}
