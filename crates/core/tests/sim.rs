//! Host-side closed-loop simulation of the controller: a fake clock, button,
//! IR sensors, battery and agent drive `Controller::step` exactly like the
//! firmware main loop does (one call per 50 ms cycle).

use circuit_race_core::control::{
    ControlInputs, ControlOutput, Controller, ControllerConfig, BROWNOUT_MV, CONTROL_PERIOD_MS,
};
use circuit_race_core::input_map::InputEvent;
use circuit_race_core::motor::speed_to_duty;
use circuit_race_core::protocol::{
    decode_command, decode_state, encode_state, flags, Command, MAX_STATE_JSON_LEN,
};
use circuit_race_core::state::{RunState, StopReason};
use circuit_race_core::watchdog::{WatchdogStatus, HOLD_CYCLES, RAMP_CYCLES};

/// Duty that means 100 % on the firmware (10-bit LEDC PWM).
const DUTY_MAX: u16 = 1023;
/// Number of IR sensors on the v0 car.
const SENSORS: usize = 3;
/// Raw ADC value of a sensor over the dark surface (calibration minimum).
const RAW_LOW: u16 = 100;
/// Raw ADC value of a sensor over the line (calibration maximum).
const RAW_HIGH: u16 = 3000;
/// Cycles needed to pass the 30 ms debounce at 50 ms/cycle: the first cycle
/// starts the candidate timer, the second sees it settled.
const DEBOUNCE_CYCLES: usize = 2;
/// Healthy battery reading (mV), well above the brownout threshold.
const BATTERY_OK_MV: u16 = 3900;
/// Low battery reading (mV): 100 mV below the brownout threshold, so it
/// tracks `BROWNOUT_MV` if the threshold is ever retuned.
const BATTERY_LOW_MV: u16 = BROWNOUT_MV - 100;

struct Sim {
    ctl: Controller,
    now_ms: u64,
    button_low: bool,
    raw: [u16; SENSORS],
    battery: Option<u16>,
    /// `car_state.seq` of the previous cycle. Commands echo it, exactly like
    /// the firmware loop feeds the reply to cycle k-1 into cycle k.
    last_car_seq: u32,
}

impl Sim {
    /// Default config with the acceleration limit disabled (accel 0), so
    /// these scenarios keep testing the link, sequencing and the watchdog
    /// rather than the ramp-up. The shaping itself is covered by
    /// `throttle_shaping_with_real_defaults` and the controller unit tests.
    fn new() -> Self {
        let mut cfg = ControllerConfig::new(DUTY_MAX, SENSORS);
        cfg.throttle.accel_per_cycle = 0;
        Self::with(cfg)
    }

    fn with(cfg: ControllerConfig) -> Self {
        Self {
            ctl: Controller::new(cfg),
            now_ms: 0,
            button_low: false,
            raw: [RAW_LOW; SENSORS],
            battery: Some(BATTERY_OK_MV),
            last_car_seq: 0,
        }
    }

    /// One 50 ms control cycle.
    fn tick(&mut self, command: Option<Command>) -> ControlOutput {
        let out = self.ctl.step(&ControlInputs {
            now_ms: self.now_ms,
            button_low: self.button_low,
            raw_sensors: &self.raw,
            battery_mv: self.battery,
            distance_mm: None,
            command,
        });
        self.now_ms += u64::from(CONTROL_PERIOD_MS);
        self.last_car_seq = out.car_state.seq;
        out
    }

    /// The agent's reply to the previous snapshot (echoes its seq).
    fn cmd(&self, speed: u16) -> Command {
        Command {
            seq: self.last_car_seq,
            speed,
            flags: 0,
        }
    }

    fn tick_speed(&mut self, speed: u16) -> ControlOutput {
        let c = self.cmd(speed);
        self.tick(Some(c))
    }

    fn run_idle(&mut self, n: usize) {
        for _ in 0..n {
            let out = self.tick(None);
            assert_eq!(out.state, RunState::Idle);
            assert_eq!(out.duty, 0);
        }
    }

    fn release_button(&mut self) {
        self.button_low = false;
        for _ in 0..DEBOUNCE_CYCLES {
            self.tick(None);
        }
    }

    /// Sweep the sensors over line and surface while idle to calibrate.
    fn calibrate(&mut self) {
        for i in 0..4 {
            let v = if i % 2 == 0 { RAW_LOW } else { RAW_HIGH };
            self.raw = [v; SENSORS];
            self.tick(None);
        }
        self.raw = [RAW_LOW; SENSORS];
        assert!(self.ctl.calibration().is_valid());
    }

    /// Short press: press long enough to pass the debounce, then release.
    /// A STOP fires on the press (while running), a START on the release.
    /// If `feed` is set, a fresh command at that speed is sent on every
    /// cycle. Returns the output of the cycle that produced the one event.
    fn click(&mut self, feed: Option<u16>) -> ControlOutput {
        let mut event_out = None;
        for low in [true, false] {
            self.button_low = low;
            for _ in 0..DEBOUNCE_CYCLES {
                let c = feed.map(|s| self.cmd(s));
                let out = self.tick(c);
                if out.event.is_some() {
                    assert!(event_out.is_none(), "one click, one event");
                    event_out = Some(out);
                }
            }
        }
        event_out.expect("click produced no event")
    }

    /// Boot, calibrate and START; leaves the car Running with no command yet.
    fn start_running(&mut self) {
        self.release_button();
        self.calibrate();
        let out = self.click(None);
        assert_eq!(out.event, Some(InputEvent::Start));
        assert_eq!(out.state, RunState::Running);
    }
}

#[test]
fn full_lifecycle_idle_start_run_silence_hold_ramp_stop() {
    let mut sim = Sim::new();

    // (1) Boot with the button held: no Start, stays Idle with duty 0.
    sim.button_low = true;
    for _ in 0..5 {
        let out = sim.tick(Some(Command {
            seq: 1,
            speed: 1000,
            flags: 0,
        }));
        assert_eq!((out.state, out.duty, out.speed), (RunState::Idle, 0, 0));
        assert_eq!(out.event, None);
    }
    sim.release_button();
    sim.run_idle(3);

    // (2) Calibration while idle.
    sim.calibrate();

    // (3) Click -> Start.
    let out = sim.click(None);
    assert_eq!(out.event, Some(InputEvent::Start));
    assert_eq!(out.state, RunState::Running);

    // (4) Run at 600 with the line under the center sensor.
    sim.raw = [RAW_LOW, RAW_HIGH, RAW_LOW];
    let mut buf = [0u8; MAX_STATE_JSON_LEN];
    for _ in 0..10 {
        let out = sim.tick_speed(600);
        assert_eq!(out.speed, 600);
        assert_eq!(out.duty, speed_to_duty(600, DUTY_MAX));
        assert_eq!(out.duty, 613);
        assert_eq!(out.watchdog, WatchdogStatus::Fresh);
        assert_eq!(out.car_state.state, RunState::Running);
        let pos = out.car_state.line_position.expect("line must be seen");
        assert!(pos.abs() <= 50, "line should be centered, got {pos}");
        assert!(encode_state(&out.car_state, &mut buf).is_ok());
    }

    // (5) Agent goes silent: 6 holds, 9 ramp steps, then expiry at cycle 16.
    assert_eq!((HOLD_CYCLES, RAMP_CYCLES), (6, 10));
    let mut expected: Vec<u16> = vec![600; 6];
    expected.extend([540, 480, 420, 360, 300, 240, 180, 120, 60]);
    let mut prev_duty = u16::MAX;
    for (i, &want) in expected.iter().enumerate() {
        let out = sim.tick(None);
        assert_eq!(out.speed, want, "silent cycle {}", i + 1);
        assert_eq!(out.duty, speed_to_duty(want, DUTY_MAX));
        assert_eq!(out.state, RunState::Running);
        let status = if i < 6 {
            WatchdogStatus::Holding {
                missed: i as u16 + 1,
            }
        } else {
            WatchdogStatus::Ramping { step: i as u16 - 5 }
        };
        assert_eq!(out.watchdog, status);
        assert!(out.duty <= prev_duty, "duty must not increase");
        prev_duty = out.duty;
    }
    let out = sim.tick(None);
    assert_eq!((out.speed, out.duty), (0, 0));
    assert_eq!(out.state, RunState::Stopped);
    assert_eq!(out.stop_reason, Some(StopReason::AgentTimeout));
    assert_eq!(out.watchdog, WatchdogStatus::Expired);

    // (6) Late commands are ignored until a physical START.
    for _ in 0..5 {
        let out = sim.tick_speed(800);
        assert_eq!((out.state, out.duty), (RunState::Stopped, 0));
    }

    // (7) START again, run, then STOP with the button.
    let out = sim.click(Some(600));
    assert_eq!(out.event, Some(InputEvent::Start));
    for _ in 0..5 {
        let out = sim.tick_speed(600);
        assert_eq!((out.state, out.speed), (RunState::Running, 600));
    }
    let out = sim.click(Some(600));
    assert_eq!(out.event, Some(InputEvent::Stop));
    assert_eq!(out.state, RunState::Stopped);
    assert_eq!(out.stop_reason, Some(StopReason::Button));
    assert_eq!(out.duty, 0);
}

#[test]
fn agent_stop_flag_cuts_immediately() {
    let mut sim = Sim::new();
    sim.start_running();
    let out = sim.tick_speed(700);
    assert_eq!((out.speed, out.state), (700, RunState::Running));
    let seq = sim.last_car_seq;
    let out = sim.tick(Some(Command {
        seq,
        speed: 700,
        flags: flags::STOP,
    }));
    assert_eq!(out.state, RunState::Stopped);
    assert_eq!(out.stop_reason, Some(StopReason::AgentStop));
    assert_eq!(out.duty, 0);
}

#[test]
fn stale_seq_counts_as_missed() {
    let mut sim = Sim::new();
    sim.start_running();
    let fresh = sim.cmd(600);
    sim.tick(Some(fresh));
    // Same seq again, with a different speed: must be ignored.
    let out = sim.tick(Some(Command {
        speed: 900,
        ..fresh
    }));
    assert_eq!(out.speed, 600);
    assert_eq!(out.watchdog, WatchdogStatus::Holding { missed: 1 });
}

#[test]
fn brownout_while_running_cuts() {
    let mut sim = Sim::new();
    // Low battery while Idle does not change the state.
    sim.battery = Some(BATTERY_LOW_MV);
    sim.run_idle(3);
    sim.battery = Some(BATTERY_OK_MV);
    sim.start_running();
    sim.tick_speed(600);

    sim.battery = Some(BATTERY_LOW_MV);
    let out = sim.tick_speed(600);
    assert_eq!(out.state, RunState::Stopped);
    assert_eq!(out.stop_reason, Some(StopReason::Brownout));
    assert_eq!(out.duty, 0);
}

#[test]
fn restart_after_stop_needs_fresh_commands() {
    let mut sim = Sim::new();
    sim.start_running();
    sim.tick_speed(800);
    let out = sim.click(Some(800));
    assert_eq!(out.event, Some(InputEvent::Stop));

    // START: the watchdog is re-armed with last speed 0, so silence = 0.
    let out = sim.click(None);
    assert_eq!(out.event, Some(InputEvent::Start));
    assert_eq!(out.state, RunState::Running);
    assert_eq!(out.speed, 0);
    // START fires on the last release cycle of click(), so only the Start
    // cycle itself has been missed so far; expect the timeout on the 16th.
    let mut missed = 1;
    let mut last = out;
    while missed < usize::from(HOLD_CYCLES + RAMP_CYCLES) {
        last = sim.tick(None);
        missed += 1;
        assert_eq!(last.speed, 0);
    }
    assert_eq!(last.state, RunState::Stopped);
    assert_eq!(last.stop_reason, Some(StopReason::AgentTimeout));
}

#[test]
fn car_state_seq_increments_every_cycle() {
    let mut sim = Sim::new();
    let first = sim.tick(None).car_state.seq;
    for i in 1..=10u32 {
        assert_eq!(sim.tick(None).car_state.seq, first + i);
    }
}

#[test]
fn echoed_replies_keep_driving_and_late_ones_are_missed() {
    // (u32 wraparound of the seq is covered by the unit tests in control.rs,
    // which can preset the controller's private counter.)
    let mut sim = Sim::new();
    sim.start_running();
    let mut seqs = Vec::new();
    for _ in 0..6 {
        seqs.push(sim.last_car_seq);
        let out = sim.tick_speed(500);
        assert_eq!((out.state, out.speed), (RunState::Running, 500));
        assert_eq!(out.watchdog, WatchdogStatus::Fresh);
    }
    // A reply to an older snapshot of this session arriving late is missed.
    let out = sim.tick(Some(Command {
        seq: seqs[2],
        speed: 900,
        flags: 0,
    }));
    assert_eq!(out.speed, 500);
    assert_eq!(out.watchdog, WatchdogStatus::Holding { missed: 1 });
}

#[test]
fn late_reply_from_before_stop_cannot_drive_after_restart() {
    let mut sim = Sim::new();
    sim.start_running();
    let old = sim.cmd(1000);
    sim.tick(Some(old));
    assert_eq!(sim.click(None).event, Some(InputEvent::Stop));
    assert_eq!(sim.click(None).event, Some(InputEvent::Start));
    let out = sim.tick(Some(Command { speed: 1000, ..old }));
    assert_eq!((out.state, out.speed, out.duty), (RunState::Running, 0, 0));
    // A late STOP from the previous session does not stop the new one.
    let out = sim.tick(Some(Command {
        flags: flags::STOP,
        ..old
    }));
    assert_eq!((out.state, out.stop_reason), (RunState::Running, None));
}

#[test]
fn json_link_round_trip_drives_the_car() {
    let mut sim = Sim::new();
    sim.start_running();
    sim.raw = [RAW_HIGH, RAW_LOW, RAW_LOW];
    let mut buf = [0u8; MAX_STATE_JSON_LEN];

    // Car -> agent: the encoded state decodes to the same value.
    let out = sim.tick(None);
    let n = encode_state(&out.car_state, &mut buf).expect("state fits buffer");
    let decoded = decode_state(&buf[..n]).expect("state decodes");
    assert_eq!(decoded, out.car_state);
    let pos = decoded.line_position.expect("line under the left sensor");
    assert!(pos < 0, "line on the left must give a negative position");

    // Agent -> car: a command as the decision API would send it.
    let json = format!(r#"{{"seq":{},"speed":650,"flags":0}}"#, out.car_state.seq);
    let cmd = decode_command(json.as_bytes()).expect("command");
    let out = sim.tick(Some(cmd));
    assert_eq!((out.state, out.speed), (RunState::Running, 650));
    assert_eq!(out.duty, speed_to_duty(650, DUTY_MAX));

    // Agent STOP over the wire.
    let json = format!(r#"{{"seq":{},"speed":650,"flags":1}}"#, out.car_state.seq);
    let stop = decode_command(json.as_bytes()).expect("stop");
    let out = sim.tick(Some(stop));
    assert_eq!(out.state, RunState::Stopped);
    assert_eq!(out.stop_reason, Some(StopReason::AgentStop));
    assert_eq!(out.duty, 0);

    // Lost line is sent as JSON null.
    sim.raw = [RAW_LOW; SENSORS];
    let out = sim.tick(None);
    let n = encode_state(&out.car_state, &mut buf).expect("state fits buffer");
    let json = core::str::from_utf8(&buf[..n]).expect("utf-8");
    assert!(json.contains("\"line_position\":null"), "{json}");
}

#[test]
fn throttle_shaping_with_real_defaults() {
    let mut sim = Sim::with(ControllerConfig::new(DUTY_MAX, SENSORS));
    sim.start_running();

    // 0 -> 1000 in 10 cycles of 100 (0.5 s at 20 Hz); car_state reports the
    // applied speed, the duty follows it.
    for k in 1..=10u16 {
        let out = sim.tick_speed(1000);
        assert_eq!(out.speed, 100 * k);
        assert_eq!(out.car_state.speed, out.speed);
        assert_eq!(out.duty, speed_to_duty(100 * k, DUTY_MAX));
    }

    // Deceleration is immediate.
    assert_eq!(sim.tick_speed(400).speed, 400);

    // Physical STOP mid-ramp: duty 0 in the same cycle.
    sim.tick_speed(1000);
    let out = sim.click(Some(1000));
    assert_eq!(out.event, Some(InputEvent::Stop));
    assert_eq!((out.speed, out.duty), (0, 0));

    // The next START ramps from 0 again.
    let out = sim.click(None);
    assert_eq!(out.event, Some(InputEvent::Start));
    assert_eq!(sim.tick_speed(1000).speed, 100);
}
