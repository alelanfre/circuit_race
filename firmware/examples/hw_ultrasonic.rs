//! Bench test: HC-SR04 ultrasonic sensor, trigger GPIO14, echo GPIO15.
//!
//! Wire the module first: VCC to 5 V, GND to the common ground, TRIG to
//! GPIO14, ECHO through the 1k/2k divider to GPIO15 (pins.md). Nothing else is
//! driven; GPIO11/GPIO12 (motor) are never touched.
//!
//! 1. `timing`: 50 readings, the slowest must fit the blocking budget of the
//!    control cycle (limit 14 ms: 1 ms rise wait + 12 ms echo window + trigger).
//! 2. `echo`: a 10 s window with one reading every 100 ms, printed as
//!    `TEST hw_ultrasonic INFO dist_mm=...`. PASS when at least one reading is
//!    in range. With no reading it prints SKIP, never PASS: hold a flat board
//!    10 to 150 cm in front of the sensor and run it again.
//!
//! Output lines: `TEST hw_ultrasonic PASS|FAIL|SKIP|DONE ...`.
#![no_std]
#![no_main]

#[allow(dead_code)]
#[path = "../src/hal_adapters.rs"]
mod hal_adapters;
#[allow(dead_code)]
#[path = "../src/pins.rs"]
mod pins;

use circuit_race_core::traits::DistanceSensor;
use esp_backtrace as _;
use esp_hal::time::Instant;
use esp_println::println;
use hal_adapters::Ultrasonic;

esp_bootloader_esp_idf::esp_app_desc!();

/// Test name used as prefix of every result line.
const NAME: &str = "hw_ultrasonic";

/// Readings for the timing check.
const TIMING_SAMPLES: u32 = 50;

/// Limit (us) for one blocking reading: 14 ms, inside the 50 ms cycle.
const TIMING_LIMIT_US: u64 = 14_000;

/// Length of the echo window (us): 10 s.
const ECHO_WINDOW_US: u64 = 10_000_000;

/// Pause between two readings in the echo window (us): 100 ms.
const ECHO_PERIOD_US: u64 = 100_000;

/// Microseconds since boot from the esp-hal system timer.
fn now_us() -> u64 {
    Instant::now().duration_since_epoch().as_micros()
}

/// Busy-wait until `deadline_us` (the firmware uses spin loops too).
fn wait_until(deadline_us: u64) {
    while now_us() < deadline_us {
        core::hint::spin_loop();
    }
}

#[esp_hal::main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    let mut sensor = Ultrasonic::new(peripherals.GPIO14, peripherals.GPIO15);

    // 1. Timing of one blocking reading.
    let mut worst_us = 0u64;
    for _ in 0..TIMING_SAMPLES {
        let start = now_us();
        let _ = sensor.read_mm();
        worst_us = worst_us.max(now_us() - start);
    }
    println!("TEST {NAME} INFO timing worst_us={worst_us} limit_us={TIMING_LIMIT_US}");
    if worst_us <= TIMING_LIMIT_US {
        println!("TEST {NAME} PASS timing");
    } else {
        println!("TEST {NAME} FAIL timing worst_us={worst_us} over limit");
    }

    // 2. Echo window: any in-range reading proves the module answers.
    let end = now_us() + ECHO_WINDOW_US;
    let mut valid = 0u32;
    let mut next = now_us();
    while now_us() < end {
        match sensor.read_mm() {
            Some(mm) => {
                valid += 1;
                println!("TEST {NAME} INFO dist_mm={mm}");
            }
            None => println!("TEST {NAME} INFO dist_mm=none"),
        }
        next += ECHO_PERIOD_US;
        wait_until(next);
    }
    if valid > 0 {
        println!("TEST {NAME} PASS echo valid={valid}");
    } else {
        println!("TEST {NAME} SKIP echo no reading: check wiring or put an obstacle in range");
    }

    println!("TEST {NAME} DONE");
    loop {
        core::hint::spin_loop();
    }
}
