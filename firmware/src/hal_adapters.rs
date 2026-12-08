//! esp-hal implementations of the `circuit_race_core::traits` hardware traits.

use circuit_race_core::battery::{battery_mv_from_pin_samples, BATTERY_SAMPLES};
use circuit_race_core::traits::{BatteryMonitor, Clock, InputPin, LineSensor, MotorOutput};
use esp_hal::analog::adc::{Adc, AdcCalCurve, AdcConfig, AdcPin, Attenuation};
use esp_hal::delay::Delay;
use esp_hal::gpio::interconnect::PeripheralOutput;
use esp_hal::gpio::{DriveMode, Input, InputConfig, Level, Output, OutputConfig, Pull};
use esp_hal::ledc::channel::{self, ChannelHW, ChannelIFace};
use esp_hal::ledc::timer::{self, TimerIFace};
use esp_hal::ledc::{LSGlobalClkSource, Ledc, LowSpeed};
use esp_hal::peripherals::{ADC1, GPIO11, GPIO12, GPIO13, GPIO4, GPIO5, GPIO6, GPIO7};
use esp_hal::time::{Instant, Rate};
use esp_hal::Blocking;

use crate::pins::IR_SENSOR_COUNT;

/// Motor PWM frequency: 20 kHz is above hearing and well inside the
/// DRV8833's 250 kHz limit.
pub const MOTOR_PWM_KHZ: u32 = 20;

/// LEDC duty resolution: 10 bits -> 0..=1023.
///
/// Divider check (esp-hal 1.2.0, `ledc/timer.rs`, `Timer::configure`): the
/// divisor is Q10.8 fixed point, `(src_freq << 8) / freq / 2^bits`. With the
/// 80 MHz APB clock: (80_000_000 << 8) / 20_000 / 1024 = 1000 (real value
/// 3.906). The runtime check requires 256..=0x3FFFF (LEDC_TIMER_DIV_NUM_MAX),
/// so 1000 passes (256 would be a divider of exactly 1.0).
pub const MOTOR_DUTY_BITS: u32 = 10;

/// Largest duty value for [`MOTOR_DUTY_BITS`] (2^10 - 1).
pub const MOTOR_DUTY_MAX: u16 = (1 << MOTOR_DUTY_BITS) - 1;

/// Maximum raw reading of the ESP32-S3 ADC1 (12-bit converter: 2^12 - 1).
pub const ADC_RAW_MAX: u16 = 4095;

/// Polarity of the IR sensor modules. UNVERIFIED until bench test:
/// HARDWARE.md only says "TCRT5000-class" and does not give the module or its
/// output polarity. The core expects the raw value to RISE over the dark line.
/// Set this to `true` if the raw value DROPS over the black line; the reading
/// is then flipped to `ADC_RAW_MAX - raw`.
pub const IR_INVERT_RAW: bool = false;

/// Apply the polarity convention to one raw ADC sample (clamped to 12 bit).
const fn oriented(raw: u16, invert: bool) -> u16 {
    let raw = if raw > ADC_RAW_MAX { ADC_RAW_MAX } else { raw };
    if invert {
        ADC_RAW_MAX - raw
    } else {
        raw
    }
}

/// Monotonic clock from the esp-hal system timer.
pub struct SystemClock;

impl Clock for SystemClock {
    fn now_ms(&self) -> u64 {
        Instant::now().duration_since_epoch().as_millis()
    }
}

/// DRV8833 channel A: AIN1 = LEDC PWM, AIN2 = constant LOW (forward only).
pub struct LedcMotor<'a> {
    channel: channel::Channel<'a, LowSpeed>,
    /// AIN2, held low for the whole life of the motor (forward only).
    dir: Output<'a>,
}

/// Errors while configuring the motor PWM.
#[derive(Debug)]
pub enum MotorInitError {
    /// LEDC timer rejected the frequency / resolution.
    Timer(timer::Error),
    /// LEDC channel configuration failed.
    Channel(channel::Error),
}

impl core::fmt::Display for MotorInitError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Timer(e) => write!(f, "LEDC timer: {e:?}"),
            Self::Channel(e) => write!(f, "LEDC channel: {e:?}"),
        }
    }
}

/// Configure LEDC timer 0 for the motor. Must outlive the motor channel.
pub fn motor_timer<'a>(ledc: &mut Ledc<'a>) -> Result<timer::Timer<'a, LowSpeed>, MotorInitError> {
    ledc.set_global_slow_clock(LSGlobalClkSource::APBClk);
    let mut t = ledc.timer::<LowSpeed>(timer::Number::Timer0);
    t.configure(timer::config::Config {
        duty: timer::config::Duty::Duty10Bit,
        clock_source: timer::LSClockSource::APBClk,
        frequency: Rate::from_khz(MOTOR_PWM_KHZ),
    })
    .map_err(MotorInitError::Timer)?;
    Ok(t)
}

impl<'a> LedcMotor<'a> {
    /// Create the motor output with duty 0 (motor off). `pwm_pin` is GPIO11 in
    /// the firmware; the bench test `hw_pwm` passes a frozen output signal of
    /// the same pad so it can read the level back.
    pub fn new(
        ledc: &Ledc<'a>,
        timer: &'a timer::Timer<'a, LowSpeed>,
        pwm_pin: impl PeripheralOutput<'a>,
        dir_pin: GPIO12<'a>,
    ) -> Result<Self, MotorInitError> {
        let dir = Output::new(dir_pin, Level::Low, OutputConfig::default());
        let mut ch = ledc.channel(channel::Number::Channel0, pwm_pin);
        ch.configure(channel::config::Config {
            timer,
            duty_pct: 0,
            drive_mode: DriveMode::PushPull,
        })
        .map_err(MotorInitError::Channel)?;
        Ok(Self { channel: ch, dir })
    }

    /// `true` while the direction pin (AIN2) is driven low (forward only).
    #[allow(dead_code)] // used by the bench test examples/hw_pwm.rs
    pub fn dir_is_low(&self) -> bool {
        self.dir.is_set_low()
    }
}

/// Car identifier for the protocol (`CarState::car_id`): the last 4 bytes of
/// the chip's factory MAC address (eFuse), unique per board.
pub fn car_id_from_mac() -> u32 {
    let mac = esp_hal::efuse::base_mac_address();
    let b = mac.as_bytes();
    u32::from_be_bytes([b[2], b[3], b[4], b[5]])
}

/// Time given to esp-println to push the rest of a panic message out of the
/// UART TX FIFO (128 bytes, ~11 ms at 115200 baud) before the chip resets.
/// Measured on the bench: without it the message was cut off.
pub const PANIC_FLUSH_MS: u32 = 50;

/// Panic path (esp-backtrace `custom_halt`): force the motor off, let the
/// panic text reach the serial log, then reset the chip.
///
/// The motor is cut first by taking GPIO11 (AIN1) and GPIO12 (AIN2) back as
/// plain GPIO outputs driven low, which disconnects the LEDC PWM from the pad
/// (DRV8833 both inputs low = coast). Only then the short flush delay runs,
/// so the motor never runs during it. After `software_reset` the pins are
/// inputs and the DRV8833 pull-downs keep the motor off.
pub fn motor_off_and_reset() -> ! {
    // SAFETY: only called from the panic handler, after the application
    // stopped running; nothing else uses these pins afterwards.
    let pwm = unsafe { GPIO11::steal() };
    let dir = unsafe { GPIO12::steal() };
    // Named bindings (not `_`) keep the outputs alive until the reset.
    let _pwm = Output::new(pwm, Level::Low, OutputConfig::default());
    let _dir = Output::new(dir, Level::Low, OutputConfig::default());
    Delay::new().delay_millis(PANIC_FLUSH_MS);
    esp_hal::system::software_reset()
}

impl MotorOutput for LedcMotor<'_> {
    fn max_duty(&self) -> u16 {
        MOTOR_DUTY_MAX
    }

    fn set_duty(&mut self, duty: u16) {
        // Verified in esp-hal 1.2.0: `ChannelHW::set_duty_hw` (ledc/channel.rs)
        // writes the duty register (value << 4, as the LEDC duty has 4
        // fractional bits), then calls `start_duty_without_fading` (sets
        // duty_start) and `update_channel` (sets para_up on low-speed
        // channels, ledc/low_level/v1.rs). So the new duty is latched at the
        // next PWM period at full 10-bit resolution.
        self.channel
            .set_duty_hw(u32::from(duty.min(MOTOR_DUTY_MAX)));
    }
}

/// START/STOP button with internal pull-up (pressed = LOW).
pub struct Button<'a> {
    pin: Input<'a>,
}

impl<'a> Button<'a> {
    /// Configure the button pin with the internal pull-up.
    pub fn new(pin: GPIO13<'a>) -> Self {
        Self {
            pin: Input::new(pin, InputConfig::default().with_pull(Pull::Up)),
        }
    }
}

impl InputPin for Button<'_> {
    fn is_low(&mut self) -> bool {
        self.pin.is_low()
    }
}

/// Attenuation of the battery-sense pin: 11 dB, the widest range (~0-3.1 V
/// on the ESP32-S3), so a full 4.2 V cell (2.1 V after the 2:1 divider) and
/// any overshoot stay below full scale.
const BATTERY_ATTENUATION: Attenuation = Attenuation::_11dB;

/// Battery-sense pin read through esp-hal's curve-fitting calibration
/// (`AdcCalCurve`: eFuse line fit plus the ESP-IDF error polynomial), which
/// makes `read_blocking` return millivolts at the pin instead of raw counts.
type BatteryPin<'a> = AdcPin<GPIO7<'a>, ADC1<'a>, AdcCalCurve<ADC1<'a>>>;

/// Everything on ADC1: the three TCRT5000-class IR sensors (11 dB, ~0-3.1 V,
/// raw counts) and, when fitted, the logic-battery sense on GPIO7 (calibrated
/// millivolts). One `Adc` instance owns the converter; the reads run one
/// after the other in the control loop, so they never overlap.
///
/// Calibration note: esp-hal applies each pin's calibration "init code"
/// before a conversion (`Adc::start_sample`, analog/adc/xtensa.rs). The IR
/// pins use no calibration scheme (init code 0) and the battery pin uses the
/// eFuse init code, so with the battery fitted the init code is rewritten
/// (two regi2c writes, a few microseconds) on every switch. The IR readings
/// stay raw counts either way; [`AnalogInputs::new`] does one warm-up read
/// so they use the same init code from the first control cycle on.
pub struct AnalogInputs<'a> {
    adc: Adc<'a, ADC1<'a>, Blocking>,
    left: AdcPin<GPIO4<'a>, ADC1<'a>>,
    center: AdcPin<GPIO5<'a>, ADC1<'a>>,
    right: AdcPin<GPIO6<'a>, ADC1<'a>>,
    /// `None` when the battery divider is not fitted: GPIO7 is then never
    /// configured and [`BatteryMonitor::read_mv`] reports `None`.
    battery: Option<BatteryPin<'a>>,
}

impl<'a> AnalogInputs<'a> {
    /// Configure ADC1 and the three IR sensor pins. `battery` is the GPIO7
    /// pin when the divider is fitted (`pins::BATTERY_SENSE_FITTED`), else
    /// `None`, in which case GPIO7 is not touched.
    pub fn new(
        adc1: ADC1<'a>,
        left: GPIO4<'a>,
        center: GPIO5<'a>,
        right: GPIO6<'a>,
        battery: Option<GPIO7<'a>>,
    ) -> Self {
        let mut cfg = AdcConfig::new();
        let left = cfg.enable_pin(left, Attenuation::_11dB);
        let center = cfg.enable_pin(center, Attenuation::_11dB);
        let right = cfg.enable_pin(right, Attenuation::_11dB);
        // Before `Adc::new`, which applies the attenuations set in `cfg`.
        // `enable_pin_with_cal` reads the ADC calibration eFuses (and falls
        // back to an internal-reference measurement if they are blank).
        let battery = battery.map(|pin| cfg.enable_pin_with_cal(pin, BATTERY_ATTENUATION));
        let mut inputs = Self {
            adc: Adc::new(adc1, cfg),
            left,
            center,
            right,
            battery,
        };
        if let Some(pin) = inputs.battery.as_mut() {
            // Warm-up (see the calibration note above): battery, then IR, so
            // the IR init code is the same in every cycle including the first.
            let _ = inputs.adc.read_blocking(pin);
            let _ = inputs.adc.read_blocking(&mut inputs.left);
        }
        inputs
    }
}

impl LineSensor for AnalogInputs<'_> {
    fn sensor_count(&self) -> usize {
        IR_SENSOR_COUNT
    }

    fn read_raw(&mut self, out: &mut [u16]) -> usize {
        // `Adc::read_blocking` (analog/adc/xtensa.rs) returns u16 in 0..=4095
        // (12 bit, no calibration scheme on these pins). It polls the done
        // flag of a hardware conversion that always completes, so it cannot
        // hang.
        let values = [
            oriented(self.adc.read_blocking(&mut self.left), IR_INVERT_RAW),
            oriented(self.adc.read_blocking(&mut self.center), IR_INVERT_RAW),
            oriented(self.adc.read_blocking(&mut self.right), IR_INVERT_RAW),
        ];
        let n = values.len().min(out.len());
        out[..n].copy_from_slice(&values[..n]);
        n
    }
}

impl BatteryMonitor for AnalogInputs<'_> {
    /// Logic-battery voltage, or `None` when the sense is not fitted or the
    /// reading is implausible (see `circuit_race_core::battery`).
    fn read_mv(&mut self) -> Option<u16> {
        let pin = self.battery.as_mut()?;
        // With `AdcCalCurve` each result is the pin voltage in mV. The core
        // takes the median of the conversions (one noisy sample must not
        // trigger the immediate brownout stop), multiplies by the divider
        // ratio and range-checks it.
        let mut samples = [0u16; BATTERY_SAMPLES];
        for s in &mut samples {
            *s = self.adc.read_blocking(pin);
        }
        battery_mv_from_pin_samples(samples)
    }
}

// Compile-time checks of `oriented` (firmware/ has no test harness: it builds
// only for xtensa-esp32s3-none-elf with `test = false`). A wrong clamp or
// inversion fails the firmware build.
const _: () = assert!(oriented(1000, false) == 1000);
const _: () = assert!(oriented(1000, true) == ADC_RAW_MAX - 1000);
const _: () = assert!(oriented(0, true) == ADC_RAW_MAX);
const _: () = assert!(oriented(5000, true) == 0);
const _: () = assert!(oriented(5000, false) == ADC_RAW_MAX);
