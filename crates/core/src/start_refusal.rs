//! Explains a START the controller refused, for the serial log.
//!
//! [`crate::control::Controller::step`] refuses START silently (event `None`)
//! while the IR calibration is not valid or a measured battery is below the
//! brownout threshold. [`StartRefusalReporter`] turns that into one log reason
//! per press: only for a press held at least the debounce time (the time the
//! controller needs to accept a START), never for bounces or noise, and never
//! for a press that began while RUNNING (that press is a STOP).

/// Why a START press was refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RefusalReason {
    /// Not every IR sensor has seen line and background yet.
    CalibrationInvalid,
    /// A measured battery is below the brownout threshold.
    BatteryLow,
}

impl RefusalReason {
    /// Human-readable text for the log line `START refused: <text>`.
    pub const fn message(self) -> &'static str {
        match self {
            Self::CalibrationInvalid => {
                "calibration not valid, sweep the sensors over line and background"
            }
            Self::BatteryLow => "battery low",
        }
    }
}

/// Inputs of one control cycle for [`StartRefusalReporter::update`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RefusalInputs {
    /// Monotonic time (ms).
    pub now_ms: u64,
    /// Raw button level this cycle (`true` = pressed).
    pub button_low: bool,
    /// The car was RUNNING at the end of the previous cycle.
    pub was_running: bool,
    /// The car is RUNNING after this cycle.
    pub is_running: bool,
    /// The IR calibration is valid.
    pub calibration_valid: bool,
    /// A measured battery is below the configured brownout threshold.
    pub battery_low: bool,
}

/// Tracks the current press and reports a refused START at most once.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StartRefusalReporter {
    debounce_ms: u64,
    low_since: Option<u64>,
    reported: bool,
    from_running: bool,
}

impl StartRefusalReporter {
    /// New reporter; `debounce_ms` should match the controller's debounce.
    pub const fn new(debounce_ms: u64) -> Self {
        Self {
            debounce_ms,
            low_since: None,
            reported: false,
            from_running: false,
        }
    }

    /// Feed one cycle; returns the reason to log, once per press.
    pub fn update(&mut self, i: &RefusalInputs) -> Option<RefusalReason> {
        if !i.button_low {
            self.low_since = None;
            self.reported = false;
            return None;
        }
        if self.low_since.is_none() {
            self.from_running = i.was_running;
        }
        let since = *self.low_since.get_or_insert(i.now_ms);
        if self.reported
            || self.from_running
            || i.is_running
            || i.now_ms.saturating_sub(since) < self.debounce_ms
        {
            return None;
        }
        let reason = if !i.calibration_valid {
            RefusalReason::CalibrationInvalid
        } else if i.battery_low {
            RefusalReason::BatteryLow
        } else {
            return None;
        };
        self.reported = true;
        Some(reason)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DEBOUNCE: u64 = 30;

    fn cycle(now_ms: u64, button_low: bool) -> RefusalInputs {
        RefusalInputs {
            now_ms,
            button_low,
            was_running: false,
            is_running: false,
            calibration_valid: false,
            battery_low: false,
        }
    }

    #[test]
    fn held_press_reports_calibration_once() {
        let mut r = StartRefusalReporter::new(DEBOUNCE);
        assert_eq!(r.update(&cycle(0, true)), None);
        assert_eq!(
            r.update(&cycle(50, true)),
            Some(RefusalReason::CalibrationInvalid)
        );
        assert_eq!(r.update(&cycle(100, true)), None);
    }

    #[test]
    fn bounce_shorter_than_debounce_is_silent() {
        let mut r = StartRefusalReporter::new(DEBOUNCE);
        assert_eq!(r.update(&cycle(0, true)), None);
        assert_eq!(r.update(&cycle(10, false)), None);
        assert_eq!(r.update(&cycle(20, true)), None);
        assert_eq!(r.update(&cycle(40, false)), None);
    }

    #[test]
    fn new_press_reports_again() {
        let mut r = StartRefusalReporter::new(DEBOUNCE);
        r.update(&cycle(0, true));
        assert!(r.update(&cycle(50, true)).is_some());
        r.update(&cycle(100, false));
        r.update(&cycle(150, true));
        assert!(r.update(&cycle(200, true)).is_some());
    }

    #[test]
    fn press_started_while_running_is_a_stop() {
        let mut r = StartRefusalReporter::new(DEBOUNCE);
        let mut first = cycle(0, true);
        first.was_running = true;
        assert_eq!(r.update(&first), None);
        let mut battery = cycle(50, true);
        battery.calibration_valid = true;
        battery.battery_low = true;
        assert_eq!(r.update(&battery), None);
    }

    #[test]
    fn low_battery_is_reported_when_calibrated() {
        let mut r = StartRefusalReporter::new(DEBOUNCE);
        let mut i = cycle(0, true);
        i.calibration_valid = true;
        i.battery_low = true;
        r.update(&i);
        i.now_ms = 50;
        assert_eq!(r.update(&i), Some(RefusalReason::BatteryLow));
    }

    #[test]
    fn accepted_start_is_silent() {
        let mut r = StartRefusalReporter::new(DEBOUNCE);
        let mut i = cycle(0, true);
        i.calibration_valid = true;
        r.update(&i);
        i.now_ms = 50;
        i.is_running = true;
        assert_eq!(r.update(&i), None);
    }
}
