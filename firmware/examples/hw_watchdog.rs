//! Self-checking hardware watchdog test (ESP32-S3).
//!
//! Boot 1 (power-on / EN / USB reset): arm the TIMG0 MWDT exactly like
//! `src/main.rs::arm_motor_watchdog` (200 ms, stage 0 = ResetSystem), feed it
//! every 50 ms for 1 s, then stop feeding and spin. The RTC timer value at
//! that moment is stored in persistent RTC fast RAM.
//!
//! Boot 2 (after the watchdog fired): the PRO CPU reset reason must be
//! `CoreMwdt0` (TIMG0 main watchdog). The delay between "stopped feeding" and
//! "booted again" is measured with the RTC timer, which survives a core reset.
//! The watchdog is not armed again; the chip idles forever.
//!
//! GPIO11/GPIO12 (motor) are never driven by the test: they stay inputs.
//! A software reset (e.g. after a panic in the test) is reported as FAIL,
//! never as a new first boot, so a crashing test cannot reset-loop.
#![no_std]
#![no_main]

#[allow(dead_code)]
#[path = "../src/hal_adapters.rs"]
mod hal_adapters;
#[allow(dead_code)]
#[path = "../src/pins.rs"]
mod pins;

use esp_backtrace as _;
use esp_hal::rtc_cntl::{reset_reason, Rtc, SocResetReason};
use esp_hal::system::Cpu;
use esp_hal::time::{Duration, Instant};
use esp_hal::timer::timg::{MwdtStage, TimerGroup};
use esp_println::println;

esp_bootloader_esp_idf::esp_app_desc!();

/// Same value as `HW_WATCHDOG_TIMEOUT_MS` in `src/main.rs`.
const HW_WATCHDOG_TIMEOUT_MS: u64 = 200;
/// Feed period, same as the firmware control period.
const FEED_PERIOD_MS: u64 = 50;
/// How long the watchdog is fed before starving it.
const FEED_PHASE_MS: u64 = 1_000;
/// If the chip is still alive this long after feeding stopped, the watchdog
/// did not fire.
const STARVE_LIMIT_MS: u64 = 3_000;
/// Accepted window for "stopped feeding" -> "next boot", measured with the
/// RTC timer (RC slow clock, ~5-10 % error). It includes ROM + 2nd-stage
/// bootloader time (~135 ms on the bench: 335 ms measured for a 200 ms
/// timeout), so the window is timeout + boot with margin, tight enough that a
/// timeout set to 400 ms or more by mistake fails.
const RESET_DELAY_MIN_MS: u64 = 170;
const RESET_DELAY_MAX_MS: u64 = 500;

/// Marks that `STOP_RTC_US` holds a valid timestamp from the previous boot.
const MAGIC: u32 = 0x5744_5447; // "WDTG"

// Persistent RTC fast RAM: zeroed only on power-on (esp-hal __init_persistent),
// kept across a TIMG0 watchdog core reset.
#[esp_hal::ram(unstable(rtc_fast, persistent))]
static mut STOP_MAGIC: u32 = 0;
#[esp_hal::ram(unstable(rtc_fast, persistent))]
static mut STOP_RTC_US: u64 = 0;

/// On panic: motor off, flush the panic text, reset (same as src/main.rs).
#[no_mangle]
fn custom_halt() -> ! {
    hal_adapters::motor_off_and_reset()
}

fn idle_forever() -> ! {
    loop {
        core::hint::spin_loop();
    }
}

#[esp_hal::main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    let rtc = Rtc::new(peripherals.RTC_TIMER);
    let now_rtc_us = rtc.time_since_power_up().as_micros();

    // SAFETY: single core, no interrupts use these statics; plain volatile
    // reads/writes of persistent RTC RAM.
    let (magic, stop_us) = unsafe {
        (
            core::ptr::read_volatile(&raw const STOP_MAGIC),
            core::ptr::read_volatile(&raw const STOP_RTC_US),
        )
    };
    // Consume the marker so a later unrelated reset is not misread.
    unsafe { core::ptr::write_volatile(&raw mut STOP_MAGIC, 0) };

    println!("TEST hw_watchdog START");
    let reason = reset_reason(Cpu::ProCpu);

    match reason {
        Some(SocResetReason::CoreMwdt0) => {
            println!("TEST hw_watchdog PASS reset by TG0 watchdog ({:?})", reason);
            if magic == MAGIC && now_rtc_us >= stop_us {
                let delay_ms = (now_rtc_us - stop_us) / 1_000;
                if (RESET_DELAY_MIN_MS..=RESET_DELAY_MAX_MS).contains(&delay_ms) {
                    println!(
                        "TEST hw_watchdog PASS reset {} ms after last feed (timeout {} ms, incl. boot)",
                        delay_ms, HW_WATCHDOG_TIMEOUT_MS
                    );
                } else {
                    println!(
                        "TEST hw_watchdog FAIL reset {} ms after last feed, expected {}..={} ms",
                        delay_ms, RESET_DELAY_MIN_MS, RESET_DELAY_MAX_MS
                    );
                }
            } else {
                // Not a PASS: the reset happened but its timing was not
                // verified. The runner treats any SKIP as not-passed.
                println!(
                    "TEST hw_watchdog SKIP timing not verified (no timestamp kept across reset)"
                );
            }
            println!("TEST hw_watchdog DONE");
            // Do NOT arm the watchdog again: idle forever.
            idle_forever();
        }
        Some(
            SocResetReason::ChipPowerOn | SocResetReason::CoreUsbUart | SocResetReason::CoreUsbJtag,
        ) => {
            println!(
                "TEST hw_watchdog PASS boot reason {:?}, running test",
                reason
            );
        }
        _ => {
            println!("TEST hw_watchdog FAIL unexpected reset reason {:?}", reason);
            println!("TEST hw_watchdog DONE");
            idle_forever();
        }
    }

    // Arm exactly like src/main.rs arm_motor_watchdog.
    let mut wdt = TimerGroup::new(peripherals.TIMG0).wdt;
    wdt.set_timeout(
        MwdtStage::Stage0,
        Duration::from_millis(HW_WATCHDOG_TIMEOUT_MS),
    );
    wdt.enable();
    wdt.feed();

    // Phase 1: feed every 50 ms for 1 s.
    let start = Instant::now();
    let mut last_feed = Instant::now();
    while start.elapsed() < Duration::from_millis(FEED_PHASE_MS) {
        if last_feed.elapsed() >= Duration::from_millis(FEED_PERIOD_MS) {
            wdt.feed();
            last_feed = Instant::now();
        }
    }
    println!("TEST hw_watchdog PASS fed for 1s, no reset");

    // Phase 2: stop feeding. Record the RTC time of the last feed.
    wdt.feed();
    let stop_rtc_us = rtc.time_since_power_up().as_micros();
    unsafe {
        core::ptr::write_volatile(&raw mut STOP_RTC_US, stop_rtc_us);
        core::ptr::write_volatile(&raw mut STOP_MAGIC, MAGIC);
    }
    let starve = Instant::now();
    while starve.elapsed() < Duration::from_millis(STARVE_LIMIT_MS) {
        core::hint::spin_loop();
    }

    // Still alive: the watchdog did not reset the chip.
    wdt.disable();
    unsafe { core::ptr::write_volatile(&raw mut STOP_MAGIC, 0) };
    println!(
        "TEST hw_watchdog FAIL no reset {} ms after feeding stopped",
        STARVE_LIMIT_MS
    );
    println!("TEST hw_watchdog DONE");
    idle_forever()
}
