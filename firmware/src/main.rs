//! Circuit Race firmware entry point (ESP32-S3, esp-hal bare metal).
//!
//! The firmware is an executor: it reads inputs, runs the core controller
//! once per 50 ms (20 Hz), applies the motor duty and forwards the car state
//! to the agent. Boots in IDLE with motor duty 0.
#![no_std]
#![no_main]

mod agent_client;
mod hal_adapters;
#[cfg(feature = "oled")]
mod oled;
mod pins;
#[cfg(feature = "wifi-agent")]
mod wifi_agent;

#[cfg(all(feature = "serial-agent", feature = "wifi-agent"))]
compile_error!(
    "features `serial-agent` and `wifi-agent` are mutually exclusive: enable one agent link"
);

use agent_client::AgentClient;
#[cfg(not(any(feature = "serial-agent", feature = "wifi-agent")))]
use agent_client::LocalStubAgent;
use circuit_race_core::control::{ControlInputs, Controller, ControllerConfig, CONTROL_PERIOD_MS};
use circuit_race_core::line::MAX_SENSORS;
use circuit_race_core::traits::{
    BatteryMonitor, Clock, DistanceSensor, InputPin, LineSensor, MotorOutput,
};
use esp_backtrace as _;
use esp_hal::ledc::Ledc;
use esp_hal::peripherals::TIMG0;
use esp_hal::time::Duration;
use esp_hal::timer::timg::{MwdtStage, TimerGroup, Wdt};
use esp_println::println;
use hal_adapters::{AnalogInputs, Button, LedcMotor, SystemClock, Ultrasonic};

// App descriptor required by the ESP-IDF 2nd-stage bootloader / espflash.
esp_bootloader_esp_idf::esp_app_desc!();

/// Log one status line every this many cycles: 20 x 50 ms = 1 s.
#[cfg(not(feature = "wifi-agent"))]
const LOG_EVERY_CYCLES: u32 = 20;
/// With wifi-agent: 100 x 50 ms = 5 s. esp-println (`critical-section`
/// feature) keeps interrupts off on the printing core for the whole line, and
/// core 0 also serves the WiFi MAC interrupt and the esp-rtos timer alarm: a
/// ~200-char line at 115200 baud holds them for ~18 ms, which can push one
/// in-flight exchange past REPLY_TIMEOUT (wifi_agent.rs). Printing every 5 s
/// instead of every 1 s makes that a rare, fail-safe hiccup.
#[cfg(feature = "wifi-agent")]
const LOG_EVERY_CYCLES: u32 = 100;

/// Hardware watchdog timeout: 200 ms = 4 control periods of 50 ms. Long
/// enough to absorb one overrun cycle plus a blocking ~200-char status line
/// on UART0 at 115200 baud (~18 ms); short enough that a hung loop stops the
/// motor within a fraction of a second.
const HW_WATCHDOG_TIMEOUT_MS: u64 = 200;

/// Consecutive overrun cycles (work not done within the 50 ms slot) after
/// which the loop is declared broken: duty is cut and the hardware
/// watchdog is deliberately starved so the chip resets into IDLE. One
/// overrun is a hiccup (a ~18 ms status line on UART0, a WiFi ISR burst)
/// and two can coincide; three in a row means the loop sustainably cannot
/// keep 20 Hz, so button/sensor sampling and the software watchdog are
/// degraded while each individual cycle still feeds the 200 ms hardware
/// watchdog and would otherwise keep the car driving indefinitely.
const MAX_CONSECUTIVE_OVERRUNS: u32 = 3;

#[esp_hal::main]
fn main() -> ! {
    // Hardware watchdogs: esp-hal 1.2.0 `esp_hal::init` (src/lib.rs, "Disable
    // watchdog timers") disables the RTC watchdog, the super watchdog and the
    // MWDTs of TIMG0/TIMG1. The core SpeedWatchdog only runs inside the loop,
    // so it cannot cover a panic or a hang, while LEDC would keep driving
    // GPIO11 at the last duty on its own. We therefore re-arm the TIMG0 MWDT
    // (see `arm_motor_watchdog`) right before the loop and feed it once per
    // cycle; on expiry it resets the whole chip, GPIO11/12 fall back to inputs
    // and the DRV8833 internal pull-downs stop the motor. A panic cuts the
    // motor and resets the chip through `custom_halt` below.
    let peripherals = esp_hal::init(esp_hal::Config::default());
    let board = pins::BoardPins::take(peripherals);

    // WiFi agent: heap, esp-rtos and the core-1 network stack come up first,
    // with the motor still unconfigured and long before the motor watchdog is
    // armed (radio init takes a few hundred ms). See wifi_agent.rs.
    #[cfg(feature = "wifi-agent")]
    let wifi_agent = wifi_agent::WifiAgent::start(board.wifi);

    let mut ledc = Ledc::new(board.ledc);
    let motor_timer = match hal_adapters::motor_timer(&mut ledc) {
        Ok(t) => t,
        Err(e) => halt("motor timer", e),
    };
    let mut motor = match LedcMotor::new(&ledc, &motor_timer, board.motor_pwm, board.motor_dir) {
        Ok(m) => m,
        Err(e) => halt("motor channel", e),
    };
    motor.set_duty(0);

    let mut button = Button::new(board.button);
    // One ADC1 driver for the IR sensors and (when fitted) the battery sense.
    // With BATTERY_SENSE_FITTED = false GPIO7 is never configured and the
    // battery reads as unknown; the `Some` arm is still type-checked.
    let battery_pin = if pins::BATTERY_SENSE_FITTED {
        Some(board.battery_sense)
    } else {
        None
    };
    let mut analog = AnalogInputs::new(
        board.adc1,
        board.ir_left,
        board.ir_center,
        board.ir_right,
        battery_pin,
    );
    // HC-SR04 front sensor: configured only once wired (`pins::ULTRASONIC_FITTED`).
    // Unfitted, GPIO14/15 are never configured and every reading is `None`.
    let mut ultrasonic = if pins::ULTRASONIC_FITTED {
        Some(Ultrasonic::new(
            board.ultrasonic_trig,
            board.ultrasonic_echo,
        ))
    } else {
        None
    };
    let clock = SystemClock;
    #[cfg(not(any(feature = "serial-agent", feature = "wifi-agent")))]
    let mut agent = LocalStubAgent::default();
    #[cfg(feature = "wifi-agent")]
    let mut agent = wifi_agent;
    #[cfg(feature = "serial-agent")]
    let mut agent = match agent_client::SerialAgent::new(board.uart0, board.uart0_rx) {
        Ok(a) => a,
        Err(e) => halt("serial agent", DebugDisplay(e)),
    };

    let mut cfg = ControllerConfig::new(motor.max_duty(), analog.sensor_count());
    cfg.car_id = hal_adapters::car_id_from_mac();
    let mut controller = Controller::new(cfg);
    println!(
        "circuit-race firmware {} booted: IDLE, duty 0, car_id {:08x}",
        env!("CARGO_PKG_VERSION"),
        cfg.car_id
    );
    log_pin_map();
    // Throttle shaping (crates/core/src/throttle.rs). min duty 0 permille
    // means "not calibrated yet" (issues.md).
    println!(
        "throttle: accel={}/cycle (0 = no limit) min_duty={} permille of {}",
        cfg.throttle.accel_per_cycle, cfg.throttle.min_duty_permille, cfg.duty_max
    );

    // Status OLED (feature `oled`): brought up before the motor watchdog is
    // armed; an absent panel is reported once and then costs nothing.
    #[cfg(feature = "oled")]
    let mut oled = oled::Oled::new(board.i2c0, board.oled_sda, board.oled_scl);

    let mut raw = [0u16; MAX_SENSORS];
    let mut cycle: u32 = 0;
    // Cycles that overran their 50 ms slot (wrapping, reported once per second).
    let mut overruns: u32 = 0;
    // Overruns in a row; reset by any on-time cycle. See
    // MAX_CONSECUTIVE_OVERRUNS.
    let mut consecutive_overruns: u32 = 0;
    let mut prev_state = controller.state();
    // Armed last: init failures above park in `halt()` with the motor never
    // enabled and are not reset-looped.
    let mut wdt = arm_motor_watchdog(board.timg0);
    let mut next_ms = clock.now_ms();

    loop {
        let now_ms = clock.now_ms();
        let n = analog.read_raw(&mut raw);
        let button_low = button.is_low();
        let battery_mv = analog.read_mv();
        // Blocking echo measurement, at most ~13 ms (hal_adapters::Ultrasonic).
        let distance_mm = ultrasonic.as_mut().and_then(|u| u.read_mm());
        let out = controller.step(&ControlInputs {
            now_ms,
            button_low,
            raw_sensors: &raw[..n],
            battery_mv,
            distance_mm,
            command: agent.poll(),
        });
        motor.set_duty(out.duty);
        agent.send(&out.car_state);

        if let Some(ev) = out.event {
            println!("event {:?} -> {:?}", ev, out.state);
        }
        if let Some(reason) = out.refused {
            println!("START refused: {}", reason.message());
        }
        if out.state != prev_state {
            println!(
                "state {:?} -> {:?} (stop={:?}) t={}ms",
                prev_state, out.state, out.stop_reason, now_ms
            );
            prev_state = out.state;
        }
        if cycle.is_multiple_of(LOG_EVERY_CYCLES) {
            // `raw` is the adapter output (after IR_INVERT_RAW), before
            // calibration: use it on the bench to check that it rises over the
            // black line. `cal` tells whether every sensor has seen a span of
            // at least MIN_CALIBRATION_SPAN; until then `line` stays None.
            println!(
                "t={}ms state={:?} speed={} duty={} line={:?} raw={:?} dist={:?} cal={} wd={:?} stop={:?} overruns={} agent_rx={}/{}",
                now_ms,
                out.state,
                out.speed,
                out.duty,
                out.car_state.line_position,
                &raw[..n],
                distance_mm,
                controller.calibration().is_valid(),
                out.watchdog,
                out.stop_reason,
                overruns,
                agent.rx_counts().0,
                agent.rx_counts().1
            );
        }
        // One 128-byte page per cycle (~3.5 ms on I2C when the panel is
        // present), after the motor and agent work of this cycle.
        #[cfg(feature = "oled")]
        oled.tick(cycle, || circuit_race_core::display::StatusView {
            state: out.state,
            stop_reason: out.stop_reason,
            speed: out.speed,
            duty: out.duty,
            line: out.car_state.line_position,
            calibrated: controller.calibration().is_valid(),
            watchdog: out.watchdog,
            battery_mv,
            agent_rx: agent.rx_counts(),
            overruns,
        });
        cycle = cycle.wrapping_add(1);

        // Fixed-rate schedule; if a cycle overran, resync instead of bursting.
        // Finishing exactly on the deadline (`now == next_ms`) is on time, not
        // an overrun: the wait below simply returns at once.
        next_ms += u64::from(CONTROL_PERIOD_MS);
        let now = clock.now_ms();
        if now > next_ms {
            next_ms = now;
            overruns = overruns.wrapping_add(1);
            consecutive_overruns += 1;
        } else {
            consecutive_overruns = 0;
        }
        if consecutive_overruns >= MAX_CONSECUTIVE_OVERRUNS {
            // Sustained slow loop: cut the motor now, then stop feeding
            // the hardware watchdog so it resets the chip (boots IDLE,
            // physical START required). Spinning here also stops the
            // agent link, so no stale command can re-drive the motor.
            motor.set_duty(0);
            println!(
                "fatal: {} consecutive cycle overruns, duty cut, hardware watchdog will reset",
                consecutive_overruns
            );
            loop {
                core::hint::spin_loop();
            }
        }
        while clock.now_ms() < next_ms {
            core::hint::spin_loop();
        }
        // One feed per completed cycle: a stalled loop stops feeding.
        wdt.feed();
    }
}

/// Enable the TIMG0 main watchdog with [`HW_WATCHDOG_TIMEOUT_MS`] on stage 0.
/// esp-hal 1.2.0 `Wdt::enable` (timer/timg.rs, `set_wdt_enabled`) sets the
/// stage-0 action to `ResetSystem` and turns stages 1-3 off.
fn arm_motor_watchdog(timg0: TIMG0<'static>) -> Wdt<TIMG0<'static>> {
    let mut wdt = TimerGroup::new(timg0).wdt;
    wdt.set_timeout(
        MwdtStage::Stage0,
        Duration::from_millis(HW_WATCHDOG_TIMEOUT_MS),
    );
    wdt.enable();
    wdt.feed();
    wdt
}

/// Called by esp-backtrace (feature `custom-halt`) after it has printed the
/// panic message and backtrace. Instead of parking in `loop {}` with LEDC
/// still driving the motor: force GPIO11/GPIO12 low (motor off), give the
/// UART a moment to send the end of the panic text, then reset the chip (see
/// `hal_adapters::motor_off_and_reset`). The car then boots in IDLE and needs
/// a physical START press.
#[no_mangle]
fn custom_halt() -> ! {
    hal_adapters::motor_off_and_reset()
}

/// Print the pin assignment once at boot (helps when wiring the car).
fn log_pin_map() {
    println!(
        "pins: motor pwm=GPIO{} dir=GPIO{} button=GPIO{} ir={:?} battery=GPIO{} (fitted={}) ultrasonic trig=GPIO{} echo=GPIO{} (fitted={}) oled sda=GPIO{} scl=GPIO{} ({}) rgb=GPIO{} agent={}",
        pins::MOTOR_PWM_GPIO,
        pins::MOTOR_DIR_GPIO,
        pins::BUTTON_GPIO,
        pins::IR_GPIOS,
        pins::BATTERY_SENSE_GPIO,
        pins::BATTERY_SENSE_FITTED,
        pins::ULTRASONIC_TRIG_GPIO,
        pins::ULTRASONIC_ECHO_GPIO,
        pins::ULTRASONIC_FITTED,
        pins::OLED_SDA_GPIO,
        pins::OLED_SCL_GPIO,
        if cfg!(feature = "oled") {
            "oled on"
        } else {
            "oled off"
        },
        pins::STATUS_LED_GPIO,
        if cfg!(feature = "serial-agent") {
            "serial (UART0 rx GPIO44)"
        } else if cfg!(feature = "wifi-agent") {
            "wifi (HTTP, core 1)"
        } else {
            "local stub"
        }
    );
}

/// Unrecoverable init failure: report and park with the motor never enabled.
fn halt(what: &str, err: impl core::fmt::Display) -> ! {
    println!("init failed: {}: {}", what, err);
    loop {
        core::hint::spin_loop();
    }
}

/// Show a `Debug`-only error through `halt`'s `Display` bound.
#[cfg(feature = "serial-agent")]
struct DebugDisplay<T: core::fmt::Debug>(T);

#[cfg(feature = "serial-agent")]
impl<T: core::fmt::Debug> core::fmt::Display for DebugDisplay<T> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{:?}", self.0)
    }
}
