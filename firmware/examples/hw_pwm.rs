//! Bench self-test `hw_pwm`: motor PWM on GPIO11 measured on the pad itself.
//!
//! No wiring needed, but if a motor IS wired the wheels must be off the
//! ground: the test drives up to 99.9 % duty for about 0.2 s. The motor is
//! built through the firmware's own adapter (`hal_adapters::motor_timer` and
//! `LedcMotor::new` / `MotorOutput::set_duty`: LowSpeed Timer0, 10 bit,
//! 20 kHz, APB clock, Channel0 on GPIO11, GPIO12 held low), and the TIMG0
//! watchdog is armed like `src/main.rs` (CLAUDE.md: every actuator command
//! passes through a watchdog), fed between steps. The GPIO11 pad has its
//! input buffer enabled as well, so reading the GPIO_IN register returns the
//! level the LEDC is really driving. For each test duty the pad is sampled for
//! at least `SAMPLE_WINDOW_MS` (hundreds of PWM periods) and the fraction of
//! high samples is compared with the expected duty cycle.
//!
//! Only safe esp-hal APIs are used: `Flex` enables input and output on the pad
//! before `Flex::split` hands out a frozen input signal (for reading) and a
//! frozen output signal (given to `LedcMotor::new`). Frozen signals stop the
//! LEDC driver from changing the pad setup, so the input buffer stays on, and
//! `connect_peripheral_to_output` (esp-hal 1.2.0, gpio/interconnect.rs) only
//! writes MCU_SEL and FUNC_OUT_SEL_CFG, never FUN_IE.
//!
//! Output: `TEST hw_pwm START`, one PASS/FAIL line per check, `TEST hw_pwm DONE`.
#![no_std]
#![no_main]

#[allow(dead_code)]
#[path = "../src/hal_adapters.rs"]
mod hal_adapters;
#[allow(dead_code)]
#[path = "../src/pins.rs"]
mod pins;

use circuit_race_core::traits::MotorOutput;
use esp_backtrace as _;
use esp_hal::delay::Delay;
use esp_hal::gpio::interconnect::InputSignal;
use esp_hal::gpio::{DriveMode, Flex, OutputConfig};
use esp_hal::ledc::Ledc;
use esp_hal::time::{Duration, Instant};
use esp_hal::timer::timg::{MwdtStage, TimerGroup};
use esp_println::println;
use hal_adapters::{LedcMotor, MOTOR_DUTY_MAX};

esp_bootloader_esp_idf::esp_app_desc!();

/// Test name used in every output line.
const NAME: &str = "hw_pwm";

/// Duties under test (10-bit scale, 0..=1023).
const DUTIES: [u16; 5] = [0, 256, 512, 768, 1023];

/// Settle time after a duty change: the new duty latches at the next 50 us
/// PWM period, 20 ms is far more than enough.
const SETTLE_MS: u32 = 20;

/// Minimum sampling window per duty: 20 ms = 400 periods at 20 kHz, so the
/// sampling loop cannot lock onto one phase of the PWM.
const SAMPLE_WINDOW_MS: u64 = 20;

/// Samples taken between two clock checks (keeps the loop tight).
const BATCH: u32 = 1000;

/// Tolerance for intermediate duties: +/- 5 percentage points, in per-mille.
const TOL_MID_PERMILLE: i64 = 50;

/// Tolerance for 0 and 1023 (0 % and 99.9 %): +/- 1 percentage point.
const TOL_EDGE_PERMILLE: i64 = 10;

/// Same as `src/main.rs` `HW_WATCHDOG_TIMEOUT_MS`.
const HW_WATCHDOG_TIMEOUT_MS: u64 = 200;

/// Panic (via esp-backtrace `custom-halt`): motor off, flush, reset.
#[no_mangle]
fn custom_halt() -> ! {
    hal_adapters::motor_off_and_reset()
}

/// Sample `pad` for at least `SAMPLE_WINDOW_MS`; returns (high, total, us).
fn measure(pad: &InputSignal<'_>) -> (u64, u64, u64) {
    let start = Instant::now();
    let window = Duration::from_millis(SAMPLE_WINDOW_MS);
    let mut high: u64 = 0;
    let mut total: u64 = 0;
    loop {
        for _ in 0..BATCH {
            if pad.is_input_high() {
                high += 1;
            }
        }
        total += u64::from(BATCH);
        let elapsed = start.elapsed();
        if elapsed >= window {
            return (high, total, elapsed.as_micros());
        }
    }
}

#[esp_hal::main]
fn main() -> ! {
    let p = esp_hal::init(esp_hal::Config::default());
    let delay = Delay::new();
    println!("TEST {NAME} START");

    println!("TEST {NAME} INFO wheels must be off the ground if a motor is wired");

    // GPIO11 (DRV8833 AIN1): prepare the pad as the LEDC driver would
    // (push-pull, output enabled, start low), plus the input buffer.
    let mut pwm_pad = Flex::new(p.GPIO11);
    pwm_pad.set_low();
    pwm_pad.apply_output_config(&OutputConfig::default().with_drive_mode(DriveMode::PushPull));
    pwm_pad.set_output_enable(true);
    pwm_pad.set_input_enable(true);
    let (pwm_in, pwm_out) = pwm_pad.split();

    let mut ledc = Ledc::new(p.LEDC);
    let timer = match hal_adapters::motor_timer(&mut ledc) {
        Ok(t) => t,
        Err(e) => {
            println!("TEST {NAME} FAIL ledc_timer {e}");
            println!("TEST {NAME} DONE");
            idle();
        }
    };
    let mut motor = match LedcMotor::new(&ledc, &timer, pwm_out, p.GPIO12) {
        Ok(m) => m,
        Err(e) => {
            println!("TEST {NAME} FAIL motor_init {e}");
            println!("TEST {NAME} DONE");
            idle();
        }
    };

    // Hardware watchdog armed like src/main.rs arm_motor_watchdog, after
    // init so an init failure (idle below) cannot reset-loop.
    let mut wdt = TimerGroup::new(p.TIMG0).wdt;
    wdt.set_timeout(
        MwdtStage::Stage0,
        Duration::from_millis(HW_WATCHDOG_TIMEOUT_MS),
    );
    wdt.enable();
    wdt.feed();

    for duty in DUTIES {
        motor.set_duty(duty);
        delay.delay_millis(SETTLE_MS);
        let (high, total, us) = measure(&pwm_in);
        wdt.feed();
        let dir_low = motor.dir_is_low();

        // Expected per-mille: duty / 2^10 (1023 -> 999).
        let expected = i64::from(duty) * 1000 / i64::from(u32::from(MOTOR_DUTY_MAX) + 1);
        let measured = (high * 1000 / total.max(1)) as i64;
        let tol = if duty == 0 || duty == MOTOR_DUTY_MAX {
            TOL_EDGE_PERMILLE
        } else {
            TOL_MID_PERMILLE
        };
        let ok = (measured - expected).abs() <= tol;
        let verdict = if ok { "PASS" } else { "FAIL" };
        println!(
            "TEST {NAME} {verdict} duty={duty} expected={}.{}% measured={}.{}% tol={}.{}pp high={high} samples={total} window_us={us}",
            expected / 10,
            expected % 10,
            measured / 10,
            measured % 10,
            tol / 10,
            tol % 10,
        );
        let verdict = if dir_low { "PASS" } else { "FAIL" };
        println!("TEST {NAME} {verdict} gpio12_low duty={duty} level_low={dir_low}");
    }

    // Leave the motor output off.
    motor.set_duty(0);
    delay.delay_millis(SETTLE_MS);
    let (high, total, _) = measure(&pwm_in);
    wdt.feed();
    // Motor is off: stop the watchdog before idling.
    wdt.disable();
    let verdict = if high == 0 { "PASS" } else { "FAIL" };
    println!("TEST {NAME} {verdict} final_duty_zero high={high} samples={total}");
    println!("TEST {NAME} DONE");
    idle();
}

/// Park forever; motor duty is already 0 (or LEDC never started).
fn idle() -> ! {
    loop {
        core::hint::spin_loop();
    }
}
