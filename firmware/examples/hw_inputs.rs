//! Bench test: START/STOP button on GPIO13 (internal pull-up, pressed = LOW).
//!
//! 1. Samples GPIO13 1000 times over 1 s and checks the idle level.
//! 2. Runs a 10 s window that reports every debounced (30 ms) transition, so a
//!    human pressing the button is recorded.
//!
//! A pin with an internal pull-up reads HIGH both when the button is released
//! and when no button is connected, so the idle check alone is only INFO. The
//! test passes only if the window records at least one press and release;
//! with no press it prints SKIP (no PASS line), never a misleading PASS.
//!
//! GPIO11/GPIO12 (motor) are never touched: after reset they stay inputs and
//! the DRV8833 pull-downs keep the motor off.
#![no_std]
#![no_main]

#[allow(dead_code)]
#[path = "../src/hal_adapters.rs"]
mod hal_adapters;
#[allow(dead_code)]
#[path = "../src/pins.rs"]
mod pins;

use esp_backtrace as _;
use esp_hal::gpio::{Input, InputConfig, Pull};
use esp_hal::time::{Duration, Instant};
use esp_println::println;

esp_bootloader_esp_idf::esp_app_desc!();

/// Number of samples in the idle-level check (one per millisecond).
const IDLE_SAMPLES: u32 = 1000;
/// Interval between samples in both phases.
const SAMPLE_PERIOD_US: u64 = 1000;
/// A LOW run shorter than this (in samples = ms) is treated as noise, not a press.
const MIN_PRESS_RUN: u32 = 5;
/// More LOW runs than this in 1 s is treated as a floating / noisy pin.
const MAX_PRESS_RUNS: usize = 10;
/// Debounce time for the press window (same order as the firmware Button).
const DEBOUNCE_MS: u64 = 30;
/// Length of the press-recording window.
const WINDOW_MS: u64 = 10_000;

fn now_ms() -> u64 {
    Instant::now().duration_since_epoch().as_millis()
}

fn wait_until(deadline: Instant) {
    while Instant::now() < deadline {
        core::hint::spin_loop();
    }
}

#[esp_hal::main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    // Same configuration as `hal_adapters::Button::new`.
    let button = Input::new(
        peripherals.GPIO13,
        InputConfig::default().with_pull(Pull::Up),
    );

    println!("TEST hw_inputs START");

    // Let the pull-up settle before sampling.
    wait_until(Instant::now() + Duration::from_millis(10));

    // ---- Phase 1: idle level over 1 s ----
    let mut low_count: u32 = 0;
    // (start sample index, length) of each LOW run, first MAX_PRESS_RUNS + 1 kept.
    let mut runs: [(u32, u32); MAX_PRESS_RUNS + 1] = [(0, 0); MAX_PRESS_RUNS + 1];
    let mut run_count: usize = 0;
    let mut in_run = false;
    let mut next = Instant::now();
    for i in 0..IDLE_SAMPLES {
        let low = button.is_low();
        if low {
            low_count += 1;
            if !in_run {
                if run_count < runs.len() {
                    runs[run_count] = (i, 0);
                }
                run_count += 1;
                in_run = true;
            }
            if run_count <= runs.len() {
                runs[run_count - 1].1 += 1;
            }
        } else {
            in_run = false;
        }
        next += Duration::from_micros(SAMPLE_PERIOD_US);
        wait_until(next);
    }

    if low_count == 0 {
        println!(
            "TEST hw_inputs INFO idle: pin HIGH, button released or not connected (0/{} LOW)",
            IDLE_SAMPLES
        );
    } else if low_count == IDLE_SAMPLES {
        println!(
            "TEST hw_inputs FAIL idle: button stuck pressed or shorted to GND ({}/{} LOW)",
            low_count, IDLE_SAMPLES
        );
    } else {
        let shown = run_count.min(runs.len());
        for (k, (start, len)) in runs[..shown].iter().enumerate() {
            println!("TEST hw_inputs RUN {} start={}ms len={}ms", k, start, len);
        }
        let short = runs[..shown]
            .iter()
            .filter(|(_, len)| *len < MIN_PRESS_RUN)
            .count();
        if run_count <= MAX_PRESS_RUNS && short == 0 {
            println!(
                "TEST hw_inputs PASS idle: {} LOW samples in {} contiguous run(s) (real press)",
                low_count, run_count
            );
        } else {
            println!(
                "TEST hw_inputs FAIL idle: {} LOW samples in {} run(s), {} shorter than {}ms (noisy or floating pin)",
                low_count, run_count, short, MIN_PRESS_RUN
            );
        }
    }

    // ---- Phase 2: 10 s debounced press window ----
    println!(
        "TEST hw_inputs INFO press window open for {}s: press the button now",
        WINDOW_MS / 1000
    );
    let window_start = now_ms();
    let mut stable_low = button.is_low();
    let mut candidate = stable_low;
    let mut candidate_since = window_start;
    let mut presses: u32 = 0;
    let mut releases: u32 = 0;
    let mut next = Instant::now();
    loop {
        let t = now_ms();
        if t.saturating_sub(window_start) >= WINDOW_MS {
            break;
        }
        let low = button.is_low();
        if low != candidate {
            candidate = low;
            candidate_since = t;
        }
        if candidate != stable_low && t.saturating_sub(candidate_since) >= DEBOUNCE_MS {
            stable_low = candidate;
            if stable_low {
                presses += 1;
                println!("TEST hw_inputs PRESS at {}", t);
            } else {
                releases += 1;
                println!("TEST hw_inputs RELEASE at {}", t);
            }
        }
        next += Duration::from_micros(SAMPLE_PERIOD_US);
        wait_until(next);
    }

    if presses > 0 && releases > 0 {
        println!(
            "TEST hw_inputs PASS window: {} press(es), {} release(s)",
            presses, releases
        );
    } else if presses == 0 {
        println!("TEST hw_inputs SKIP window: no press seen (button not pressed or not connected)");
    } else {
        println!(
            "TEST hw_inputs FAIL window: {} press(es) but no release (button stuck)",
            presses
        );
    }
    println!("TEST hw_inputs DONE");

    loop {
        core::hint::spin_loop();
    }
}

/// esp-backtrace `custom-halt` hook: motor off, flush the panic text, reset
/// (same as src/main.rs; no actuator is driven here).
#[no_mangle]
fn custom_halt() -> ! {
    hal_adapters::motor_off_and_reset()
}
