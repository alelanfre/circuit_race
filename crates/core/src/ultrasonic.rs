//! HC-SR04 ultrasonic ranging: echo pulse width to distance.
//!
//! The module is triggered on GPIO14 with a 10 us pulse (pins.md). Its echo
//! output goes high when the burst is sent and low when the echo comes back,
//! so the high time is the sound round trip. The firmware adapter measures
//! that high time in microseconds and calls [`distance_mm_from_echo_us`]; the
//! arithmetic lives here so it is host-tested.
//!
//! Range: the firmware measures out to [`MAX_RANGE_MM`] (2 m), not the
//! module's 4 m. A 2 m echo lasts about 11.7 ms, so the [`ECHO_TIMEOUT_US`]
//! window (12 ms) keeps one blocking measurement inside the 50 ms control
//! cycle. Obstacles further away are reported as "no echo" (`None`).

/// Shortest distance (mm) the module reports reliably (datasheet: 2 cm).
/// Closer echoes are reported as `None`.
pub const MIN_RANGE_MM: u16 = 20;

/// Longest distance (mm) the firmware measures: 2 m. See the module docs.
pub const MAX_RANGE_MM: u16 = 2000;

/// Longest echo high time (us) the firmware waits for: 12 ms. An echo from
/// [`MAX_RANGE_MM`] needs 2 x 2000 mm / 0.343 mm/us = 11 662 us, so 12 ms
/// covers it with a small margin. No echo within this window reads `None`.
pub const ECHO_TIMEOUT_US: u32 = 12_000;

/// Speed of sound in mm per us, times 10 000: 343 m/s = 0.343 mm/us for the
/// round trip, so the one-way distance is 0.1715 mm/us (1715 / 10 000).
/// Integer arithmetic on purpose: no floats on the device.
const ONE_WAY_MM_PER_US_X10000: u32 = 1715;

/// Distance (mm) from the echo high time (us).
///
/// Returns `None` when the distance falls outside
/// [`MIN_RANGE_MM`]..=[`MAX_RANGE_MM`]: a zero or very short pulse (noise, a
/// module that is not wired) and a long one (no obstacle in range) are both
/// "no reading", never a distance that could stop the car by mistake.
pub const fn distance_mm_from_echo_us(echo_us: u32) -> Option<u16> {
    let mm = echo_us.saturating_mul(ONE_WAY_MM_PER_US_X10000) / 10_000;
    if mm >= MIN_RANGE_MM as u32 && mm <= MAX_RANGE_MM as u32 {
        Some(mm as u16)
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn one_metre_echo() {
        // 1000 mm one way = 2000 mm round trip = 5831 us at 0.343 mm/us.
        assert_eq!(distance_mm_from_echo_us(5_831), Some(1000));
        // One microsecond less is 999 mm: the conversion truncates.
        assert_eq!(distance_mm_from_echo_us(5_830), Some(999));
    }

    #[test]
    fn matches_datasheet_rule_of_thumb() {
        // Datasheet: about 58 us per cm of distance (round trip).
        let us = 58 * 50; // 50 cm
        assert_eq!(distance_mm_from_echo_us(us), Some(497));
    }

    #[test]
    fn minimum_range_is_inclusive() {
        // 20 mm = 117 us round trip (116 us gives 19 mm).
        assert_eq!(distance_mm_from_echo_us(117), Some(MIN_RANGE_MM));
        assert_eq!(distance_mm_from_echo_us(116), None);
    }

    #[test]
    fn maximum_range_is_inclusive() {
        assert_eq!(distance_mm_from_echo_us(11_667), Some(MAX_RANGE_MM));
        assert_eq!(distance_mm_from_echo_us(11_668), None);
    }

    #[test]
    fn zero_and_timeout_are_no_reading() {
        assert_eq!(distance_mm_from_echo_us(0), None);
        assert_eq!(distance_mm_from_echo_us(ECHO_TIMEOUT_US), None);
    }

    #[test]
    fn timeout_covers_the_maximum_range() {
        // The window must not cut off an echo from the farthest distance we
        // report, or the reading would flicker at the edge of the range.
        // Round trip in us = 2 x mm / (0.343 mm/us) = 2 x mm x 10 000 / 3 430.
        let max_round_trip_us = 2 * u32::from(MAX_RANGE_MM) * 10_000 / 3_430;
        assert!(ECHO_TIMEOUT_US > max_round_trip_us);
    }

    #[test]
    fn huge_pulse_saturates_to_no_reading() {
        assert_eq!(distance_mm_from_echo_us(u32::MAX), None);
    }
}
