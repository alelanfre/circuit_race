//! Bench test: ADC1 IR readings and control-loop timing (ESP32-S3).
//!
//! Needs nothing wired: the IR pins GPIO4/5/6 may float and no motor needs to
//! be connected. GPIO11/12 (motor) are never configured or driven.
//!
//! Checks:
//! 1. `range`: 200 samples per IR pin, every raw value within 0..=4095.
//! 2. `read_time`: one read of all three pins takes < 5 ms (max over 200).
//! 3. `loop`: 100 cycles of the 50 ms fixed-rate loop doing the same work as
//!    `src/main.rs` (ADC read, core `Controller::step` with no button, the
//!    `LocalStubAgent` send/poll, and the same ~200-char status line over UART
//!    every 20 cycles): no overrun, busy < 25 ms, duty 0 and state IDLE in
//!    every cycle.
//!
//! Output lines: `TEST hw_adc_timing START|PASS|FAIL|DONE ...`.
#![no_std]
#![no_main]

#[allow(dead_code)]
#[path = "../src/pins.rs"]
mod pins;

#[allow(dead_code)]
#[path = "../src/hal_adapters.rs"]
mod hal_adapters;

#[allow(dead_code)]
#[path = "../src/agent_client.rs"]
mod agent_client;

use agent_client::{AgentClient, LocalStubAgent};
use circuit_race_core::control::{ControlInputs, Controller, ControllerConfig, CONTROL_PERIOD_MS};
use circuit_race_core::state::RunState;
use esp_backtrace as _;
use esp_hal::analog::adc::{Adc, AdcConfig, Attenuation};
use esp_hal::time::Instant;
use esp_println::println;
use hal_adapters::{ADC_RAW_MAX, MOTOR_DUTY_MAX};
use pins::{IR_GPIOS, IR_SENSOR_COUNT};

esp_bootloader_esp_idf::esp_app_desc!();

// The range line below prints exactly three pins.
const _: () = assert!(IR_SENSOR_COUNT == 3);

/// Test name used as prefix of every result line.
const NAME: &str = "hw_adc_timing";

/// Samples per pin for the range check.
const RANGE_SAMPLES: u32 = 200;

/// Reads of all three pins for the read-time check.
const READ_TIME_SAMPLES: u32 = 200;

/// Limit for one read of all three pins: 5 ms = 10 % of the 50 ms period.
const READ_TIME_LIMIT_US: u64 = 5_000;

/// Control-loop cycles to run (100 x 50 ms = 5 s).
const LOOP_CYCLES: u32 = 100;

/// Limit for the busy time of one control cycle, status line included: 25 ms,
/// half of the 50 ms period. The UART status line alone can take up to
/// ~18 ms (main.rs `HW_WATCHDOG_TIMEOUT_MS` note), so the old 10 ms limit
/// only fit cycles without it.
const BUSY_LIMIT_US: u64 = 25_000;

/// Status line every this many cycles, as `LOG_EVERY_CYCLES` in src/main.rs.
const LOG_EVERY_CYCLES: u32 = 20;

/// Control period in microseconds (from the core: 50 ms).
const PERIOD_US: u64 = CONTROL_PERIOD_MS as u64 * 1_000;

/// Microseconds since boot from the esp-hal system timer.
fn now_us() -> u64 {
    Instant::now().duration_since_epoch().as_micros()
}

#[esp_hal::main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    let board = pins::BoardPins::take(peripherals);
    println!("TEST {} START", NAME);

    // ADC1 set up exactly like `hal_adapters::AnalogInputs::new`: 11 dB on each pin.
    // Built here (not via AnalogInputs) to see the unclamped raw value: AnalogInputs
    // clamps to ADC_RAW_MAX, which would hide an out-of-range reading.
    let mut cfg = AdcConfig::new();
    let mut left = cfg.enable_pin(board.ir_left, Attenuation::_11dB);
    let mut center = cfg.enable_pin(board.ir_center, Attenuation::_11dB);
    let mut right = cfg.enable_pin(board.ir_right, Attenuation::_11dB);
    let mut adc = Adc::new(board.adc1, cfg);

    // Same order as AnalogInputs::read_raw: left, center, right.
    let mut read_all = || -> [u16; IR_SENSOR_COUNT] {
        [
            adc.read_blocking(&mut left),
            adc.read_blocking(&mut center),
            adc.read_blocking(&mut right),
        ]
    };

    // ---- 1. Range: every raw value within 0..=4095 ----
    let mut min = [u16::MAX; IR_SENSOR_COUNT];
    let mut max = [0u16; IR_SENSOR_COUNT];
    let mut sum = [0u32; IR_SENSOR_COUNT];
    let mut out_of_range = 0u32;
    for _ in 0..RANGE_SAMPLES {
        let v = read_all();
        for i in 0..IR_SENSOR_COUNT {
            if v[i] > ADC_RAW_MAX {
                out_of_range += 1;
            }
            min[i] = min[i].min(v[i]);
            max[i] = max[i].max(v[i]);
            sum[i] += u32::from(v[i]);
        }
    }
    let mean = |i: usize| sum[i] / RANGE_SAMPLES;
    let verdict = if out_of_range == 0 { "PASS" } else { "FAIL" };
    println!(
        "TEST {} {} range samples={}x{} out_of_range={} limit=0..={} gpio{}(min={} max={} mean={}) gpio{}(min={} max={} mean={}) gpio{}(min={} max={} mean={})",
        NAME,
        verdict,
        RANGE_SAMPLES,
        IR_SENSOR_COUNT,
        out_of_range,
        ADC_RAW_MAX,
        IR_GPIOS[0],
        min[0],
        max[0],
        mean(0),
        IR_GPIOS[1],
        min[1],
        max[1],
        mean(1),
        IR_GPIOS[2],
        min[2],
        max[2],
        mean(2)
    );

    // ---- 2. Time of one read of all three pins ----
    let mut total_us = 0u64;
    let mut max_us = 0u64;
    for _ in 0..READ_TIME_SAMPLES {
        let t0 = Instant::now();
        let v = read_all();
        let dt = t0.elapsed().as_micros();
        core::hint::black_box(v);
        total_us += dt;
        max_us = max_us.max(dt);
    }
    let avg_us = total_us / u64::from(READ_TIME_SAMPLES);
    if max_us < READ_TIME_LIMIT_US {
        println!(
            "TEST {} PASS read_time avg={}us max={}us limit={}us",
            NAME, avg_us, max_us, READ_TIME_LIMIT_US
        );
    } else {
        println!(
            "TEST {} FAIL read_time avg={}us max={}us limit={}us",
            NAME, avg_us, max_us, READ_TIME_LIMIT_US
        );
    }

    // ---- 3. 50 ms fixed-rate control loop, like main.rs ----
    // Same ControllerConfig as main.rs: LedcMotor::max_duty() is MOTOR_DUTY_MAX.
    let mut controller = Controller::new(ControllerConfig::new(MOTOR_DUTY_MAX, IR_SENSOR_COUNT));
    let mut overruns = 0u32;
    let mut nonzero_duty = 0u32;
    let mut not_idle = 0u32;
    let mut busy_max = 0u64;
    let mut busy_total = 0u64;
    let mut late_max = 0u64;
    let mut late_total = 0u64;
    let mut agent = LocalStubAgent::default();
    let mut next_us = now_us();
    for cycle in 0..LOOP_CYCLES {
        let start = now_us();
        let late = start.saturating_sub(next_us);
        let raw = read_all();
        let out = controller.step(&ControlInputs {
            now_ms: start / 1_000,
            button_low: false,
            raw_sensors: &raw,
            battery_mv: None,
            distance_mm: None,
            command: agent.poll(),
        });
        agent.send(&out.car_state);
        // Same status line as src/main.rs (blocking UART write, ~18 ms).
        if cycle % LOG_EVERY_CYCLES == 0 {
            println!(
                "t={}ms state={:?} speed={} duty={} line={:?} raw={:?} cal={} wd={:?} stop={:?} overruns={}",
                start / 1_000,
                out.state,
                out.speed,
                out.duty,
                out.car_state.line_position,
                &raw,
                controller.calibration().is_valid(),
                out.watchdog,
                out.stop_reason,
                overruns
            );
        }
        // The motor is never driven here; the duty is only checked.
        if out.duty != 0 {
            nonzero_duty += 1;
        }
        if out.state != RunState::Idle {
            not_idle += 1;
        }
        let busy = now_us() - start;
        busy_max = busy_max.max(busy);
        busy_total += busy;
        late_max = late_max.max(late);
        late_total += late;

        // Fixed-rate schedule; resync after an overrun (same rule as main.rs).
        next_us += PERIOD_US;
        let now = now_us();
        if now > next_us {
            next_us = now;
            overruns += 1;
        }
        while now_us() < next_us {
            core::hint::spin_loop();
        }
    }
    let cycles = u64::from(LOOP_CYCLES);
    let busy_avg = busy_total / cycles;
    let late_avg = late_total / cycles;
    if overruns == 0 && busy_max < BUSY_LIMIT_US {
        println!(
            "TEST {} PASS loop cycles={} overruns=0 busy_avg={}us busy_max={}us late_avg={}us late_max={}us",
            NAME, LOOP_CYCLES, busy_avg, busy_max, late_avg, late_max
        );
    } else {
        println!(
            "TEST {} FAIL loop cycles={} overruns={} busy_avg={}us busy_max={}us (limit {}us) late_avg={}us late_max={}us",
            NAME, LOOP_CYCLES, overruns, busy_avg, busy_max, BUSY_LIMIT_US, late_avg, late_max
        );
    }
    if nonzero_duty == 0 && not_idle == 0 {
        println!(
            "TEST {} PASS idle_duty duty=0 and state=Idle in all {} cycles",
            NAME, LOOP_CYCLES
        );
    } else {
        println!(
            "TEST {} FAIL idle_duty nonzero_duty_cycles={} not_idle_cycles={}",
            NAME, nonzero_duty, not_idle
        );
    }

    println!("TEST {} DONE", NAME);
    loop {
        core::hint::spin_loop();
    }
}

/// esp-backtrace `custom-halt`: reset the chip after a panic (motor pins
/// fall back to inputs). The motor is never driven by this test anyway.
#[no_mangle]
fn custom_halt() -> ! {
    hal_adapters::motor_off_and_reset()
}
