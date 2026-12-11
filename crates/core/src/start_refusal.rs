//! Why the controller refused a START, for the serial log.
//!
//! [`crate::control::Controller::step`] refuses a debounced START press (from
//! the input mapping layer) while the IR calibration is not valid, a measured
//! battery is below the brownout threshold, or the ultrasonic sensor sees an
//! obstacle closer than the stop threshold. It reports the reason in
//! [`crate::control::ControlOutput::refused`], once per press.

/// Why a START press was refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RefusalReason {
    /// Not every IR sensor has seen line and background yet.
    CalibrationInvalid,
    /// A measured battery is below the brownout threshold.
    BatteryLow,
    /// The ultrasonic sensor sees an obstacle closer than the stop threshold.
    ObstacleAhead,
}

impl RefusalReason {
    /// Human-readable text for the log line `START refused: <text>`.
    pub const fn message(self) -> &'static str {
        match self {
            Self::CalibrationInvalid => {
                "calibration not valid, sweep the sensors over line and background"
            }
            Self::BatteryLow => "battery low",
            Self::ObstacleAhead => "obstacle ahead, move the car away from the wall",
        }
    }
}
