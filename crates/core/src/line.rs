//! IR line sensing: min/max calibration and weighted-average line position.
//!
//! Convention: after calibration each sensor reads `0` over the track surface
//! and [`NORMALIZED_MAX`] over the line. Adapters must therefore deliver raw
//! values that rise over the line (invert in the adapter if the circuit does
//! the opposite).

/// Maximum number of IR sensors supported by the protocol and the firmware
/// (HARDWARE.md: 3 to start, 5 if space allows).
pub const MAX_SENSORS: usize = 5;

/// Normalized full-scale value of one sensor after calibration.
pub const NORMALIZED_MAX: u16 = 1000;

/// Line position of the leftmost sensor.
pub const POSITION_MIN: i16 = -1000;

/// Line position of the rightmost sensor (0 = centered).
pub const POSITION_MAX: i16 = 1000;

/// If no sensor reaches this normalized value the line is considered lost.
/// 300/1000 rejects surface noise and partial reflections from seams.
pub const LINE_DETECT_THRESHOLD: u16 = 300;

/// Minimum raw span (max - min) for a sensor to count as calibrated. Below
/// this the sensor never saw both surface and line. 12-bit ADC counts; 1000
/// is ~25 % of full scale. It must stay well above what noise alone produces:
/// on the bench a floating (disconnected) ADC1 pin swings ~700 counts within
/// a few hundred samples, so a smaller value would let a loose sensor wire
/// pass the START calibration gate. Unverified against the real IR array
/// until the bench test: lower it only if a real sensor cannot reach it.
pub const MIN_CALIBRATION_SPAN: u16 = 1000;

/// Per-sensor min/max calibration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Calibration {
    count: usize,
    min: [u16; MAX_SENSORS],
    max: [u16; MAX_SENSORS],
}

impl Calibration {
    /// Empty calibration for `count` sensors (clamped to [`MAX_SENSORS`]).
    pub const fn new(count: usize) -> Self {
        let count = if count > MAX_SENSORS {
            MAX_SENSORS
        } else {
            count
        };
        Self {
            count,
            min: [u16::MAX; MAX_SENSORS],
            max: [0; MAX_SENSORS],
        }
    }

    /// Number of sensors this calibration covers.
    pub const fn sensor_count(&self) -> usize {
        self.count
    }

    /// Widen min/max with one raw sample (sweep the car over the line in IDLE).
    pub fn observe(&mut self, raw: &[u16]) {
        for (i, &v) in raw.iter().take(self.count).enumerate() {
            self.min[i] = self.min[i].min(v);
            self.max[i] = self.max[i].max(v);
        }
    }

    /// `true` when there is at least one sensor and every sensor has seen
    /// at least [`MIN_CALIBRATION_SPAN`]. Zero sensors is never valid: with
    /// no array the car would drive blind, so it must not pass the START
    /// calibration gate (the vacuous truth of `all` on an empty range).
    pub fn is_valid(&self) -> bool {
        self.count > 0 && (0..self.count).all(|i| self.span(i) >= MIN_CALIBRATION_SPAN)
    }

    /// Normalize raw readings into `out` (`0..=NORMALIZED_MAX`). Uncalibrated
    /// sensors read 0. Returns the number of values written.
    pub fn normalize(&self, raw: &[u16], out: &mut [u16]) -> usize {
        let n = self.count.min(raw.len()).min(out.len());
        for i in 0..n {
            let span = self.span(i);
            out[i] = if span < MIN_CALIBRATION_SPAN {
                0
            } else {
                let v = raw[i].clamp(self.min[i], self.max[i]) - self.min[i];
                (u32::from(v) * u32::from(NORMALIZED_MAX) / u32::from(span)) as u16
            };
        }
        n
    }

    fn span(&self, i: usize) -> u16 {
        self.max[i].saturating_sub(self.min[i])
    }
}

impl Default for Calibration {
    fn default() -> Self {
        Self::new(MAX_SENSORS)
    }
}

/// Weighted-average line position from normalized readings.
///
/// Sensors are evenly spaced from [`POSITION_MIN`] (index 0, left) to
/// [`POSITION_MAX`] (last index, right). Returns `None` when the line is lost
/// (no reading reaches [`LINE_DETECT_THRESHOLD`]) or the slice is empty.
pub fn line_position(normalized: &[u16]) -> Option<i16> {
    let n = normalized.len();
    if n == 0 || normalized.iter().all(|&v| v < LINE_DETECT_THRESHOLD) {
        return None;
    }
    if n == 1 {
        return Some(0);
    }
    let span = i32::from(POSITION_MAX) - i32::from(POSITION_MIN);
    let mut weighted: i64 = 0;
    let mut total: i64 = 0;
    for (i, &v) in normalized.iter().enumerate() {
        let pos = i32::from(POSITION_MIN) + span * i as i32 / (n as i32 - 1);
        weighted += i64::from(pos) * i64::from(v);
        total += i64::from(v);
    }
    // total > 0 because at least one value reached the threshold.
    Some((weighted / total) as i16)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn centered_left_right_lost() {
        assert_eq!(line_position(&[0, 1000, 0]), Some(0));
        assert_eq!(line_position(&[1000, 0, 0]), Some(-1000));
        assert_eq!(line_position(&[0, 0, 0, 0, 1000]), Some(1000));
        assert_eq!(line_position(&[0, 500, 500]), Some(500));
        assert_eq!(line_position(&[100, 200, 100]), None);
        assert_eq!(line_position(&[]), None);
    }

    #[test]
    fn calibration_normalizes() {
        let mut c = Calibration::new(3);
        assert!(!c.is_valid());
        c.observe(&[200, 300, 400]);
        c.observe(&[2200, 3300, 1400]);
        assert!(c.is_valid());
        let mut out = [0u16; 3];
        assert_eq!(c.normalize(&[1200, 3300, 0], &mut out), 3);
        assert_eq!(out, [500, 1000, 0]);
    }

    #[test]
    fn uncalibrated_reads_zero() {
        let c = Calibration::new(2);
        let mut out = [7u16; 2];
        c.normalize(&[4000, 4000], &mut out);
        assert_eq!(out, [0, 0]);
    }

    #[test]
    fn never_moved_sensor_is_invalid_and_reads_zero() {
        // min == max for every sensor (car never swept): span 0, no division.
        let mut c = Calibration::new(2);
        c.observe(&[500, 700]);
        assert!(!c.is_valid());
        let mut out = [9u16; 2];
        assert_eq!(c.normalize(&[500, 700], &mut out), 2);
        assert_eq!(out, [0, 0]);
    }

    #[test]
    fn span_boundary_at_min_calibration_span() {
        let mut c = Calibration::new(1);
        c.observe(&[1000]);
        c.observe(&[1000 + MIN_CALIBRATION_SPAN - 1]);
        assert!(!c.is_valid());
        let mut out = [0u16; 1];
        c.normalize(&[1050], &mut out);
        assert_eq!(out, [0]);

        c.observe(&[1000 + MIN_CALIBRATION_SPAN]);
        assert!(c.is_valid());
        // Midpoint of the calibrated range normalizes to half scale.
        c.normalize(&[1000 + MIN_CALIBRATION_SPAN / 2], &mut out);
        assert_eq!(out, [500]);
    }

    #[test]
    fn raw_outside_calibrated_range_is_clamped() {
        let mut c = Calibration::new(1);
        c.observe(&[200]);
        c.observe(&[1200]);
        let mut out = [0u16; 1];
        c.normalize(&[100], &mut out);
        assert_eq!(out, [0]);
        c.normalize(&[5000], &mut out);
        assert_eq!(out, [NORMALIZED_MAX]);
    }

    #[test]
    fn full_u16_range_does_not_overflow() {
        let mut c = Calibration::new(1);
        c.observe(&[0]);
        c.observe(&[u16::MAX]);
        assert!(c.is_valid());
        let mut out = [0u16; 1];
        c.normalize(&[0], &mut out);
        assert_eq!(out, [0]);
        c.normalize(&[u16::MAX], &mut out);
        assert_eq!(out, [NORMALIZED_MAX]);
        // 32767 * 1000 / 65535 = 499.99..., integer division rounds down to 499.
        c.normalize(&[u16::MAX / 2], &mut out);
        assert_eq!(out, [499]);
    }

    #[test]
    fn sensor_count_clamped_and_zero_sensors_never_valid() {
        // Zero sensors: no array to see the line with, so is_valid must be
        // false (it used to be vacuously true, letting a sensorless car
        // pass the START gate and drive blind). Normalize writes nothing.
        assert_eq!(Calibration::new(9).sensor_count(), MAX_SENSORS);
        let z = Calibration::new(0);
        assert_eq!(z.sensor_count(), 0);
        assert!(!z.is_valid());
        let mut out = [7u16; 3];
        assert_eq!(z.normalize(&[100, 200], &mut out), 0);
        assert_eq!(out, [7, 7, 7]);
        assert_eq!(line_position(&[]), None);
    }

    #[test]
    fn observe_and_normalize_handle_mismatched_lengths() {
        let mut c = Calibration::new(3);
        c.observe(&[0, 0, 0, 9999, 9999]); // extra values ignored
        c.observe(&[1000, 1000]); // fewer values: only sensors 0 and 1 widened
        c.observe(&[0, 0, 1000]);
        assert!(c.is_valid());

        let mut out = [7u16; 5];
        assert_eq!(c.normalize(&[500, 500, 500, 0, 0], &mut out), 3);
        assert_eq!(out, [500, 500, 500, 7, 7]);

        let mut short = [0u16; 2];
        assert_eq!(c.normalize(&[1000, 1000, 1000], &mut short), 2);
        assert_eq!(short, [1000, 1000]);

        // Raw slice shorter than the sensor count.
        let mut out3 = [7u16; 3];
        assert_eq!(c.normalize(&[250], &mut out3), 1);
        assert_eq!(out3, [250, 7, 7]);
    }

    #[test]
    fn five_sensor_single_line_positions() {
        let expected = [-1000, -500, 0, 500, 1000];
        for (i, &want) in expected.iter().enumerate() {
            let mut v = [0u16; 5];
            v[i] = NORMALIZED_MAX;
            assert_eq!(line_position(&v), Some(want), "sensor {i}");
        }
    }

    #[test]
    fn three_sensor_single_line_positions() {
        assert_eq!(line_position(&[1000, 0, 0]), Some(-1000));
        assert_eq!(line_position(&[0, 1000, 0]), Some(0));
        assert_eq!(line_position(&[0, 0, 1000]), Some(1000));
    }

    #[test]
    fn two_sensors_span_full_range() {
        assert_eq!(line_position(&[1000, 0]), Some(-1000));
        assert_eq!(line_position(&[0, 1000]), Some(1000));
    }

    #[test]
    fn adjacent_equal_readings_give_midpoint() {
        assert_eq!(line_position(&[0, 0, 1000, 1000, 0]), Some(250));
        assert_eq!(line_position(&[0, 1000, 1000, 0, 0]), Some(-250));
        assert_eq!(line_position(&[1000, 1000, 0]), Some(-500));
    }

    #[test]
    fn symmetric_readings_are_centered() {
        assert_eq!(line_position(&[500, 1000, 500]), Some(0));
        assert_eq!(line_position(&[100, 500, 1000, 500, 100]), Some(0));
        assert_eq!(line_position(&[1000; 5]), Some(0));
    }

    #[test]
    fn threshold_boundary_detects_line() {
        assert_eq!(line_position(&[LINE_DETECT_THRESHOLD - 1]), None);
        assert_eq!(line_position(&[LINE_DETECT_THRESHOLD]), Some(0));
        assert_eq!(line_position(&[299, 299, 299, 299, 299]), None);
        assert_eq!(line_position(&[299, 0, 0]), None);
        assert_eq!(line_position(&[0, 0, LINE_DETECT_THRESHOLD]), Some(1000));
    }

    #[test]
    fn extreme_values_do_not_overflow() {
        assert_eq!(line_position(&[u16::MAX; 5]), Some(0));
        assert_eq!(
            line_position(&[u16::MAX, 0, u16::MAX, 0, u16::MAX]),
            Some(0)
        );
        assert_eq!(line_position(&[u16::MAX, 0, 0, 0, 0]), Some(-1000));
    }

    #[test]
    fn result_always_within_position_range() {
        // Deterministic xorshift sequence, no external RNG needed.
        let mut state: u32 = 0x1234_5678;
        let mut next = || {
            state ^= state << 13;
            state ^= state >> 17;
            state ^= state << 5;
            state
        };
        for _ in 0..10_000 {
            let mut v = [0u16; MAX_SENSORS];
            for x in v.iter_mut() {
                *x = (next() & 0xFFFF) as u16;
            }
            if let Some(p) = line_position(&v) {
                assert!((POSITION_MIN..=POSITION_MAX).contains(&p), "{v:?} -> {p}");
            }
        }
    }
}
