//! Hardware test: panic recovery through `custom_halt` -> `software_reset`.
//!
//! First boot (power-on / external or USB reset): print START, put the motor
//! PWM channel at duty 0 exactly like the firmware does, then panic on
//! purpose. esp-backtrace prints the panic message and calls `custom_halt`,
//! which resets the chip like `src/main.rs`. Second boot: the PRO CPU reset
//! reason is a software reset, so print PASS and DONE, then idle.
//!
//! Limitation: the panic happens at duty 0, so this proves the
//! panic -> `custom_halt` -> software-reset path, not that a spinning
//! motor is cut. Raising the duty before the panic needs a bench setup
//! with the wheels off the ground and a current-limited supply, and must
//! be verified on hardware before it is trusted; until then the cut from
//! a nonzero duty rests on `motor_off_and_reset` forcing GPIO11/GPIO12
//! low and on the DRV8833 pull-downs after reset.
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
use esp_hal::ledc::Ledc;
use esp_hal::rtc_cntl::{reset_reason, SocResetReason};
use esp_hal::system::Cpu;
use esp_println::println;
use hal_adapters::LedcMotor;

esp_bootloader_esp_idf::esp_app_desc!();

const NAME: &str = "hw_panic";

#[esp_hal::main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    let reason = reset_reason(Cpu::ProCpu);

    match reason {
        // Power-on / EN pin (RTS) reset, or a reset requested over the
        // USB-Serial-JTAG port: this is the first boot of the test.
        Some(SocResetReason::ChipPowerOn)
        | Some(SocResetReason::CoreUsbUart)
        | Some(SocResetReason::CoreUsbJtag) => {
            println!("TEST {} START", NAME);
            println!(
                "hw_panic: reset reason {:?}, arming motor at duty 0",
                reason
            );
            let board = pins::BoardPins::take(peripherals);
            let mut ledc = Ledc::new(board.ledc);
            let motor_timer = match hal_adapters::motor_timer(&mut ledc) {
                Ok(t) => t,
                Err(e) => fail(&e),
            };
            let mut motor =
                match LedcMotor::new(&ledc, &motor_timer, board.motor_pwm, board.motor_dir) {
                    Ok(m) => m,
                    Err(e) => fail(&e),
                };
            motor.set_duty(0);
            panic!("deliberate test panic");
        }
        // `esp_hal::system::software_reset` sets RTC_CNTL_SW_SYS_RST
        // (CoreSw); CpuSw is accepted too as a software CPU reset.
        Some(r @ (SocResetReason::CoreSw | SocResetReason::CpuSw)) => {
            println!(
                "TEST {} PASS rebooted after panic via software_reset ({:?})",
                NAME, r
            );
            println!("TEST {} DONE", NAME);
        }
        other => {
            println!("TEST {} FAIL unexpected reset reason {:?}", NAME, other);
            println!("TEST {} DONE", NAME);
        }
    }

    loop {
        core::hint::spin_loop();
    }
}

/// Report an init failure and stop without panicking (a panic here would
/// reset and be misread as the deliberate one).
fn fail(err: &dyn core::fmt::Display) -> ! {
    println!("TEST {} FAIL motor init: {}", NAME, err);
    println!("TEST {} DONE", NAME);
    loop {
        core::hint::spin_loop();
    }
}

/// Same as `src/main.rs`: esp-backtrace calls this after printing the panic;
/// it forces the motor off and lets the panic text reach the log first.
#[no_mangle]
fn custom_halt() -> ! {
    hal_adapters::motor_off_and_reset()
}
