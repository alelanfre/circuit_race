//! Circuit Race firmware entry point (ESP32-S3, esp-hal bare metal).
//!
//! The firmware is an executor: it reads inputs, runs the core controller
//! once per 50 ms (20 Hz), applies the motor duty and forwards the car state
//! to the agent. Boots in IDLE with motor duty 0.
#![no_std]
#![no_main]

mod agent_client;
mod hal_adapters;
mod pins;

use agent_client::{AgentClient, LocalStubAgent};
use circuit_race_core::control::{
    ControlInputs, Controller, ControllerConfig, BROWNOUT_MV, CONTROL_PERIOD_MS,
};
use circuit_race_core::input_map::DEBOUNCE_MS;
use circuit_race_core::line::MAX_SENSORS;
use circuit_race_core::state::RunState;
use circuit_race_core::traits::{BatteryMonitor, Clock, InputPin, LineSensor, MotorOutput};
use esp_backtrace as _;
use esp_hal::ledc::Ledc;
use esp_hal::peripherals::TIMG0;
use esp_hal::time::Duration;
use esp_hal::timer::timg::{MwdtStage, TimerGroup, Wdt};
use esp_println::println;
use hal_adapters::{Button, IrArray, LedcMotor, NoBattery, SystemClock};

// App descriptor required by the ESP-IDF 2nd-stage bootloader / espflash.
esp_bootloader_esp_idf::esp_app_desc!();

/// Log one status line every this many cycles: 20 x 50 ms = 1 s.
const LOG_EVERY_CYCLES: u32 = 20;

/// Hardware watchdog timeout: 200 ms = 4 control periods of 50 ms. Long
/// enough to absorb one overrun cycle plus a blocking ~200-char status line
/// on UART0 at 115200 baud (~18 ms); short enough that a hung loop stops the
/// motor within a fraction of a second.
const HW_WATCHDOG_TIMEOUT_MS: u64 = 200;

#[esp_hal::main]
fn main() -> ! {
    // Hardware watchdogs: esp-hal 1.2.0 `esp_hal::init` (src/lib.rs, "Disable
    // watchdog timers") disables the RTC watchdog, the super watchdog and the
    // MWDTs of TIMG0/TIMG1. The core SpeedWatchdog only runs inside the loop,
    // so it cannot cover a panic or a hang, while LEDC would keep driving
    // GPIO11 at the last duty on its own. We therefore re-arm the TIMG0 MWDT
    // (see `arm_motor_watchdog`) right before the loop and feed it once per
    // cycle; on expiry it resets the whole chip, GPIO11/12 fall back to inputs
    // and the DRV8833 internal pull-downs stop the motor. A panic resets the
    // chip at once through `custom_halt` below.
    let peripherals = esp_hal::init(esp_hal::Config::default());
    let board = pins::BoardPins::take(peripherals);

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
    let mut ir = IrArray::new(board.adc1, board.ir_left, board.ir_center, board.ir_right);
    let mut battery = NoBattery;
    let clock = SystemClock;
    let mut agent = LocalStubAgent;

    let mut controller =
        Controller::new(ControllerConfig::new(motor.max_duty(), ir.sensor_count()));
    println!(
        "circuit-race firmware {} booted: IDLE, duty 0",
        env!("CARGO_PKG_VERSION")
    );
    log_pin_map();

    let mut raw = [0u16; MAX_SENSORS];
    let mut pending = None;
    let mut cycle: u32 = 0;
    // Cycles that overran their 50 ms slot (wrapping, reported once per second).
    let mut overruns: u32 = 0;
    let mut prev_state = controller.state();
    // Since when the button has been LOW (None = released) and whether this
    // press was already reported, to log a START refused for calibration once
    // per debounced press, not on bounces or noise.
    let mut button_low_since: Option<u64> = None;
    let mut refusal_reported = false;
    // A press that began while RUNNING is a STOP, never a refused START.
    let mut press_from_running = false;
    // Armed last: init failures above park in `halt()` with the motor never
    // enabled and are not reset-looped.
    let mut wdt = arm_motor_watchdog(board.timg0);
    let mut next_ms = clock.now_ms();

    loop {
        let now_ms = clock.now_ms();
        let n = ir.read_raw(&mut raw);
        let button_low = button.is_low();
        let battery_mv = battery.read_mv();
        let out = controller.step(&ControlInputs {
            now_ms,
            button_low,
            raw_sensors: &raw[..n],
            battery_mv,
            command: pending.take(),
        });
        motor.set_duty(out.duty);
        pending = agent.exchange(&out.car_state);

        if let Some(ev) = out.event {
            println!("event {:?} -> {:?}", ev, out.state);
        }
        // The core refuses START silently (event None) until every IR sensor
        // has seen line and background, and while a measured battery is below
        // BROWNOUT_MV; say why once per press held for at least DEBOUNCE_MS
        // (the same time the core needs to accept a START).
        if button_low {
            if button_low_since.is_none() {
                press_from_running = prev_state == RunState::Running;
            }
            let since = *button_low_since.get_or_insert(now_ms);
            let reason = if !controller.calibration().is_valid() {
                Some("calibration not valid, sweep the sensors over line and background")
            } else if battery_mv.is_some_and(|mv| mv < BROWNOUT_MV) {
                Some("battery low")
            } else {
                None
            };
            if let Some(reason) = reason.filter(|_| {
                !refusal_reported
                    && !press_from_running
                    && now_ms.saturating_sub(since) >= DEBOUNCE_MS
                    && out.state != RunState::Running
            }) {
                refusal_reported = true;
                println!("START refused: {}", reason);
            }
        } else {
            button_low_since = None;
            refusal_reported = false;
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
                "t={}ms state={:?} speed={} duty={} line={:?} raw={:?} cal={} wd={:?} stop={:?} overruns={}",
                now_ms,
                out.state,
                out.speed,
                out.duty,
                out.car_state.line_position,
                &raw[..n],
                controller.calibration().is_valid(),
                out.watchdog,
                out.stop_reason,
                overruns
            );
        }
        cycle = cycle.wrapping_add(1);

        // Fixed-rate schedule; if a cycle overran, resync instead of bursting.
        // Finishing exactly on the deadline (`now == next_ms`) is on time, not
        // an overrun: the wait below simply returns at once.
        next_ms += u64::from(CONTROL_PERIOD_MS);
        let now = clock.now_ms();
        if now > next_ms {
            next_ms = now;
            overruns = overruns.wrapping_add(1);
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
/// still driving the motor, reset the chip immediately: after reset GPIO11 and
/// GPIO12 are inputs and the DRV8833 pull-downs stop the motor. The car then
/// boots in IDLE and needs a physical START press.
#[no_mangle]
fn custom_halt() -> ! {
    esp_hal::system::software_reset()
}

/// Print the pin assignment once at boot (helps when wiring the car).
fn log_pin_map() {
    println!(
        "pins: motor pwm=GPIO{} dir=GPIO{} button=GPIO{} ir={:?} battery=GPIO{} (fitted={}) oled sda=GPIO{} scl=GPIO{} rgb=GPIO{}",
        pins::MOTOR_PWM_GPIO,
        pins::MOTOR_DIR_GPIO,
        pins::BUTTON_GPIO,
        pins::IR_GPIOS,
        pins::BATTERY_SENSE_GPIO,
        pins::BATTERY_SENSE_FITTED,
        pins::OLED_SDA_GPIO,
        pins::OLED_SCL_GPIO,
        pins::STATUS_LED_GPIO
    );
}

/// Unrecoverable init failure: report and park with the motor never enabled.
fn halt(what: &str, err: impl core::fmt::Display) -> ! {
    println!("init failed: {}: {}", what, err);
    loop {
        core::hint::spin_loop();
    }
}
