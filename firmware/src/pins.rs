//! Single source of truth for the ESP32-S3 pin assignment.
//!
//! Every pin used by the firmware is taken from `Peripherals` here and nowhere
//! else. See `pins.md` at the repo root for the wiring table.
//!
//! ESP32-S3 constraints honored:
//! - Strapping pins GPIO0/3/45/46: not used.
//! - USB D-/D+ GPIO19/20: not used.
//! - Flash / PSRAM GPIO26-37: not used.
//! - UART0 GPIO43/44 (CP210x bridge, logs + flashing): not wired to
//!   anything; GPIO44 is only taken as UART0 RX by the `serial-agent`
//!   feature to receive bridge commands over the CP210x link.
//! - JTAG GPIO39-42: not used.
//! - GPIO8 (SDA) / GPIO9 (SCL): SSD1306 OLED on I2C0, feature `oled` only
//!   (DISPLAY.md); left untouched by builds without it.
//! - IR sensors on ADC1 (GPIO1-10) only: ADC2 cannot be read while WiFi runs.
//! - GPIO48: onboard WS2812 RGB LED (reserved, not driven in v0).

use esp_hal::peripherals::{
    Peripherals, ADC1, GPIO11, GPIO12, GPIO13, GPIO14, GPIO15, GPIO4, GPIO5, GPIO6, GPIO7, LEDC,
    TIMG0,
};
#[cfg(feature = "wifi-agent")]
use esp_hal::peripherals::{CPU_CTRL, FROM_CPU_INTR0, FROM_CPU_INTR1, TIMG1, WIFI};
#[cfg(feature = "serial-agent")]
use esp_hal::peripherals::{GPIO44, UART0};
#[cfg(feature = "oled")]
use esp_hal::peripherals::{GPIO8, GPIO9, I2C0};

/// GPIO number of the DRV8833 AIN1 input: LEDC PWM sets motor speed.
/// Plain digital pin (ADC2 range, digital use only), no boot function.
pub const MOTOR_PWM_GPIO: u8 = 11;

/// GPIO number of the DRV8833 AIN2 input: held LOW for forward-only drive
/// (AIN1 = PWM, AIN2 = 0 -> forward / coast). The DRV8833 has internal
/// pull-downs on its inputs, so the motor stays off while the ESP32 resets.
pub const MOTOR_DIR_GPIO: u8 = 12;

/// GPIO number of the START/STOP button: pin-to-ground, internal pull-up,
/// active low.
pub const BUTTON_GPIO: u8 = 13;

/// GPIO numbers of the IR line sensors, left to right (ADC1 channels 3, 4, 5).
/// v0 fits 3 sensors. For the 5-sensor bumper add GPIO1 (ADC1_CH0, far left)
/// and GPIO2 (ADC1_CH1, far right).
pub const IR_GPIOS: [u8; IR_SENSOR_COUNT] = [4, 5, 6];

/// Number of IR sensors fitted in v0 (HARDWARE.md: start with 3).
pub const IR_SENSOR_COUNT: usize = 3;

/// GPIO of the logic-battery sense (ADC1_CH6): the 1S LiPo through a 2:1
/// divider (`circuit_race_core::battery::DIVIDER_RATIO`). Read only when
/// [`BATTERY_SENSE_FITTED`] is `true`.
pub const BATTERY_SENSE_GPIO: u8 = 7;

/// `false` until the battery divider is wired: a floating ADC pin would read
/// garbage and could trigger a false brownout stop. While `false` the
/// firmware never configures GPIO7 and reports the battery as unknown; set it
/// to `true` (one line) once the divider is soldered, see SOFTWARE.md
/// "Battery sense".
pub const BATTERY_SENSE_FITTED: bool = false;

/// HC-SR04 trigger (output): a 10 us high pulse starts one ranging. Plain
/// digital pin, no boot function. See `hal_adapters::Ultrasonic`.
pub const ULTRASONIC_TRIG_GPIO: u8 = 14;

/// HC-SR04 echo (input): high for the sound round trip. Reaches GPIO15 through
/// a 1k/2k divider from the module's 5 V output (pins.md, HARDWARE.md).
pub const ULTRASONIC_ECHO_GPIO: u8 = 15;

/// `false` until the HC-SR04 is wired. While `false` GPIO14/GPIO15 are never
/// configured: the echo pin floats, and a random pulse on it must not read as
/// an obstacle and stop the car. Set it to `true` (one line) after the bench
/// wiring check, see SOFTWARE.md "Ultrasonic".
pub const ULTRASONIC_FITTED: bool = false;

/// I2C0 SDA of the SSD1306 OLED (feature `oled`; reserved otherwise).
pub const OLED_SDA_GPIO: u8 = 8;

/// I2C0 SCL of the SSD1306 OLED (feature `oled`; reserved otherwise).
pub const OLED_SCL_GPIO: u8 = 9;

/// 7-bit I2C address of the SSD1306 module: 0x3C is the common default
/// (0x3D when the module's address jumper is moved). Used by `oled.rs`.
#[cfg_attr(not(feature = "oled"), allow(dead_code))] // read by `oled.rs` only
pub const OLED_I2C_ADDR: u8 = 0x3C;

/// Onboard WS2812 RGB status LED (reserved, unused in v0).
pub const STATUS_LED_GPIO: u8 = 48;

/// Spare analog input (ADC1_CH9), reserved in pins.md and kept free here:
/// the constant exists so the compile-time checks below cover it and a
/// future assignment cannot silently take the pin.
#[allow(dead_code)] // reservation only; no peripheral is taken for it yet
pub const SPARE_ADC_GPIO: u8 = 10;

/// UART0 RX (U0RXD, wired to the CP210x TX). Only used by the
/// `serial-agent` feature to receive `C {json}` command lines from the PC
/// bridge; UART0 TX (GPIO43) keeps carrying the logs.
#[allow(dead_code)] // documents the pin; the type GPIO44 is what is used
pub const UART0_RX_GPIO: u8 = 44;

/// Peripherals owned by the application, already assigned to their role.
pub struct BoardPins {
    /// LEDC peripheral (motor PWM).
    pub ledc: LEDC<'static>,
    /// ADC1 peripheral (IR sensors and, when fitted, battery sense).
    pub adc1: ADC1<'static>,
    /// Timer group 0: its MWDT is the hardware motor-safety watchdog.
    /// (On the ESP32-S3 esp-hal keeps time with SYSTIMER, not TIMG0.)
    pub timg0: TIMG0<'static>,
    /// DRV8833 AIN1 (PWM), GPIO11.
    pub motor_pwm: GPIO11<'static>,
    /// DRV8833 AIN2 (held low), GPIO12.
    pub motor_dir: GPIO12<'static>,
    /// START/STOP button, GPIO13.
    pub button: GPIO13<'static>,
    /// Left IR sensor, GPIO4 / ADC1_CH3.
    pub ir_left: GPIO4<'static>,
    /// Center IR sensor, GPIO5 / ADC1_CH4.
    pub ir_center: GPIO5<'static>,
    /// Right IR sensor, GPIO6 / ADC1_CH5.
    pub ir_right: GPIO6<'static>,
    /// Logic-battery sense, GPIO7 / ADC1_CH6. Always taken (taking the
    /// singleton does not touch the pad); configured as an analog input only
    /// when [`BATTERY_SENSE_FITTED`] is `true`.
    pub battery_sense: GPIO7<'static>,
    /// HC-SR04 trigger, GPIO14. Always taken; configured only when
    /// [`ULTRASONIC_FITTED`] is `true`.
    pub ultrasonic_trig: GPIO14<'static>,
    /// HC-SR04 echo, GPIO15. Always taken; configured only when
    /// [`ULTRASONIC_FITTED`] is `true`.
    pub ultrasonic_echo: GPIO15<'static>,
    /// I2C0 controller for the OLED.
    #[cfg(feature = "oled")]
    pub i2c0: I2C0<'static>,
    /// OLED SDA, GPIO8.
    #[cfg(feature = "oled")]
    pub oled_sda: GPIO8<'static>,
    /// OLED SCL, GPIO9.
    #[cfg(feature = "oled")]
    pub oled_scl: GPIO9<'static>,
    /// UART0, for the serial agent's RX side.
    #[cfg(feature = "serial-agent")]
    pub uart0: UART0<'static>,
    /// UART0 RX pin, GPIO44.
    #[cfg(feature = "serial-agent")]
    pub uart0_rx: GPIO44<'static>,
    /// WiFi agent only (no GPIO): the peripherals esp-rtos and esp-radio
    /// need. See `wifi_agent.rs` and pins.md.
    #[cfg(feature = "wifi-agent")]
    pub wifi: WifiPeripherals,
}

/// Peripherals used by the WiFi agent (feature `wifi-agent`). None of them
/// is a pin.
#[cfg(feature = "wifi-agent")]
pub struct WifiPeripherals {
    /// Timer group 1: its timer 0 is the esp-rtos scheduler tick and
    /// embassy-time alarm. TIMG0 stays reserved for the motor watchdog.
    pub timg1: TIMG1<'static>,
    /// Software interrupt 0: esp-rtos context switches on core 0.
    pub sw_int0: FROM_CPU_INTR0<'static>,
    /// Software interrupt 1: esp-rtos context switches on core 1.
    pub sw_int1: FROM_CPU_INTR1<'static>,
    /// CPU control: starts the second core (APP CPU) for the network stack.
    pub cpu_ctrl: CPU_CTRL<'static>,
    /// The WiFi radio.
    pub radio: WIFI<'static>,
}

impl BoardPins {
    /// Move the used peripherals out of `p`. The constants above must match
    /// the field types here.
    pub fn take(p: Peripherals) -> Self {
        Self {
            ledc: p.LEDC,
            adc1: p.ADC1,
            timg0: p.TIMG0,
            motor_pwm: p.GPIO11,
            motor_dir: p.GPIO12,
            button: p.GPIO13,
            ir_left: p.GPIO4,
            ir_center: p.GPIO5,
            ir_right: p.GPIO6,
            battery_sense: p.GPIO7,
            ultrasonic_trig: p.GPIO14,
            ultrasonic_echo: p.GPIO15,
            #[cfg(feature = "oled")]
            i2c0: p.I2C0,
            #[cfg(feature = "oled")]
            oled_sda: p.GPIO8,
            #[cfg(feature = "oled")]
            oled_scl: p.GPIO9,
            #[cfg(feature = "serial-agent")]
            uart0: p.UART0,
            #[cfg(feature = "serial-agent")]
            uart0_rx: p.GPIO44,
            #[cfg(feature = "wifi-agent")]
            wifi: WifiPeripherals {
                timg1: p.TIMG1,
                sw_int0: p.FROM_CPU_INTR0,
                sw_int1: p.FROM_CPU_INTR1,
                cpu_ctrl: p.CPU_CTRL,
                radio: p.WIFI,
            },
        }
    }
}

// ---------------------------------------------------------------------------
// Compile-time pin checks. A bad pin assignment fails the build, not the bench.
// ---------------------------------------------------------------------------

/// Number of pins the application uses or reserves: 10 fixed pins plus the IR set.
const USED_PIN_COUNT: usize = 10 + IR_SENSOR_COUNT;

/// Every pin the application uses or reserves, in one flat list.
/// `UART0_RX_GPIO` is deliberately absent: it is an avoided pin (see
/// `is_avoided`) that only the `serial-agent` feature takes as UART0 RX.
const USED_PINS: [u8; USED_PIN_COUNT] = {
    let mut out = [0u8; USED_PIN_COUNT];
    out[0] = MOTOR_PWM_GPIO;
    out[1] = MOTOR_DIR_GPIO;
    out[2] = BUTTON_GPIO;
    out[3] = BATTERY_SENSE_GPIO;
    out[4] = OLED_SDA_GPIO;
    out[5] = OLED_SCL_GPIO;
    out[6] = STATUS_LED_GPIO;
    out[7] = SPARE_ADC_GPIO;
    out[8] = ULTRASONIC_TRIG_GPIO;
    out[9] = ULTRASONIC_ECHO_GPIO;
    let mut i = 0;
    while i < IR_SENSOR_COUNT {
        out[10 + i] = IR_GPIOS[i];
        i += 1;
    }
    out
};

/// `true` when no two entries of `pins` share the same GPIO number.
const fn all_distinct(pins: &[u8]) -> bool {
    let mut i = 0;
    while i < pins.len() {
        let mut j = i + 1;
        while j < pins.len() {
            if pins[i] == pins[j] {
                return false;
            }
            j += 1;
        }
        i += 1;
    }
    true
}

/// `true` when every entry of `pins` is in the ADC1 range GPIO1..=10.
/// ADC1 is the only ADC usable with WiFi running (ADC2 conflicts with it).
const fn all_adc1(pins: &[u8]) -> bool {
    let mut i = 0;
    while i < pins.len() {
        if pins[i] < 1 || pins[i] > 10 {
            return false;
        }
        i += 1;
    }
    true
}

/// `true` when `pin` is a strapping, USB, flash/PSRAM, JTAG or UART0 pin
/// that must not be used for the application.
const fn is_avoided(pin: u8) -> bool {
    matches!(
        pin,
        0 | 3        // strapping pins (boot mode)
        | 45 | 46    // strapping pins (VDD_SPI voltage, ROM messages)
        | 19 | 20    // USB D-, D+
        | 26..=37    // internal SPI flash and PSRAM
        | 39..=42    // JTAG
        | 43 | 44    // UART0 (CP210x bridge, logs and flashing)
    )
}

/// `true` when no entry of `pins` is an avoided pin.
const fn none_avoided(pins: &[u8]) -> bool {
    let mut i = 0;
    while i < pins.len() {
        if is_avoided(pins[i]) {
            return false;
        }
        i += 1;
    }
    true
}

// Every used or reserved pin is a different GPIO.
const _: () = assert!(all_distinct(&USED_PINS), "two pins share one GPIO");
// IR sensors and battery sense sit on ADC1 (GPIO1..=10).
const _: () = assert!(
    all_adc1(&IR_GPIOS),
    "IR sensor pin is not on ADC1 (GPIO1..=10)"
);
const _: () = assert!(
    all_adc1(&[BATTERY_SENSE_GPIO]),
    "battery sense pin is not on ADC1 (GPIO1..=10)"
);
// No used pin is a strapping, USB, flash, JTAG or UART0 pin.
const _: () = assert!(
    none_avoided(&USED_PINS),
    "a used pin is in an avoided ESP32-S3 pin set"
);
// The line module can hold at least as many sensors as are fitted.
const _: () = assert!(
    IR_SENSOR_COUNT <= circuit_race_core::line::MAX_SENSORS,
    "IR_SENSOR_COUNT exceeds circuit_race_core::line::MAX_SENSORS"
);
// The spare analog input stays on ADC1 like every other analog pin.
const _: () = assert!(
    all_adc1(&[SPARE_ADC_GPIO]),
    "spare ADC pin is not on ADC1 (GPIO1..=10)"
);

// The constants above must match the hardcoded esp-hal peripheral types in
// `BoardPins` (GPIO11, GPIO12, ...): editing a constant without changing
// the type (or vice versa) fails here instead of miswiring the car.
const _: () = assert!(MOTOR_PWM_GPIO == 11, "MOTOR_PWM_GPIO != GPIO11 type");
const _: () = assert!(MOTOR_DIR_GPIO == 12, "MOTOR_DIR_GPIO != GPIO12 type");
const _: () = assert!(BUTTON_GPIO == 13, "BUTTON_GPIO != GPIO13 type");
const _: () = assert!(
    IR_SENSOR_COUNT == 3 && IR_GPIOS[0] == 4 && IR_GPIOS[1] == 5 && IR_GPIOS[2] == 6,
    "IR_GPIOS != GPIO4/GPIO5/GPIO6 types"
);
const _: () = assert!(UART0_RX_GPIO == 44, "UART0_RX_GPIO != GPIO44 type");
const _: () = assert!(
    ULTRASONIC_TRIG_GPIO == 14 && ULTRASONIC_ECHO_GPIO == 15,
    "ULTRASONIC pins != GPIO14/GPIO15 types"
);
