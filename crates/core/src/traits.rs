//! Hardware abstraction traits.
//!
//! The firmware implements these on top of esp-hal peripherals; tests implement
//! them with plain structs. All methods are infallible on purpose: an adapter
//! that hits a hardware error must map it to the safest value (motor off,
//! input released, sensor reading 0) instead of propagating it into the
//! control logic.

/// Monotonic millisecond clock.
pub trait Clock {
    /// Milliseconds since boot. Must never go backwards.
    fn now_ms(&self) -> u64;
}

/// A forward-only PWM motor output.
pub trait MotorOutput {
    /// Largest duty value accepted by [`MotorOutput::set_duty`] (100 % on).
    fn max_duty(&self) -> u16;

    /// Apply a duty cycle in `0..=max_duty()`. Values above the maximum must be
    /// clamped by the implementation, never wrapped.
    fn set_duty(&mut self, duty: u16);
}

/// A digital input wired pin-to-ground with a pull-up (active low).
pub trait InputPin {
    /// `true` while the pin is pulled to ground (button pressed).
    fn is_low(&mut self) -> bool;
}

/// An array of analog IR line sensors.
pub trait LineSensor {
    /// Number of physical sensors (at most [`crate::line::MAX_SENSORS`]).
    fn sensor_count(&self) -> usize;

    /// Read raw ADC values into `out`, left to right as seen from behind the
    /// car. Returns the number of values written
    /// (`min(sensor_count(), out.len())`).
    fn read_raw(&mut self, out: &mut [u16]) -> usize;
}

/// Logic-rail battery voltage monitor.
pub trait BatteryMonitor {
    /// Battery voltage in millivolts, or `None` when not measured / not fitted.
    fn read_mv(&mut self) -> Option<u16>;
}

/// Forward-facing ultrasonic distance sensor (HC-SR04 class).
pub trait DistanceSensor {
    /// One ranging: distance to the nearest obstacle ahead in millimetres
    /// (`crate::ultrasonic::MIN_RANGE_MM`..=`MAX_RANGE_MM`), or `None` when
    /// there is no echo in range or the sensor is not fitted.
    fn read_mm(&mut self) -> Option<u16>;
}
