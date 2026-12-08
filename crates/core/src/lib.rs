//! Hardware-independent core of the Circuit Race car.
//!
//! Everything here is `no_std`, allocation-free and unit-testable on the host
//! with a plain `cargo test`. The firmware only supplies hardware adapters that
//! implement the traits in [`traits`] and calls [`control::Controller::step`]
//! once per control cycle.
//!
//! Module map:
//! - [`traits`]: hardware abstraction (clock, motor, input pin, line sensor, battery).
//! - [`input_map`]: physical pin-to-ground -> debounced application events.
//! - [`state`]: run state machine (IDLE -> RUNNING -> STOPPED).
//! - [`watchdog`]: agent-command watchdog (hold, then linear ramp to zero).
//! - [`line`]: IR sensor calibration and weighted-average line position.
//! - [`motor`]: speed (0..=1000) to PWM duty conversion.
//! - [`throttle`]: acceleration limit and minimum effective duty.
//! - [`protocol`]: wire types exchanged with the Decision API (JSON).
//! - [`http`]: HTTP/1.1 framing of `POST /v1/decide` for the WiFi agent.
//! - [`control`]: the main-loop body minus hardware.
//! - [`start_refusal`]: why a START press was refused (for the log).
#![cfg_attr(not(any(test, feature = "std")), no_std)]
#![forbid(unsafe_code)]

pub mod control;
pub mod http;
pub mod input_map;
pub mod line;
pub mod motor;
pub mod protocol;
pub mod start_refusal;
pub mod state;
pub mod throttle;
pub mod traits;
pub mod watchdog;
