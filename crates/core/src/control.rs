//! The main-loop body minus hardware.
//!
//! Firmware loop (20 Hz):
//! 1. Read button, IR sensors, battery, ultrasonic distance and the agent
//!    command received since the last cycle (if any) into [`ControlInputs`].
//! 2. `let out = controller.step(&inputs);`
//! 3. Apply `out.duty` to the motor (the shaped speed, see below).
//! 4. Send `out.car_state` to the agent.
//!
//! Precedence inside [`Controller::step`], highest first: brownout, obstacle
//! ahead, physical button, agent STOP flag, watchdog expiry, agent speed.
//!
//! Throttle shaping ([`crate::throttle`]) runs after all of that, on the
//! watchdog's speed: the applied speed rises by at most
//! [`ThrottleConfig::accel_per_cycle`] per cycle (only on a cycle with a fresh
//! accepted command; while the agent is silent it can only hold or drop),
//! drops at once, and is reset to 0 in the same cycle as any cut (any state
//! other than RUNNING after the steps above). The duty comes from the shaped
//! speed through the minimum-duty mapping
//! ([`crate::motor::speed_to_duty_min`]).
//!
//! Command sequencing: every [`Command`] must echo the `seq` of the
//! [`CarState`] it answers. On START the controller records the car's own
//! `seq` of that cycle as the session floor (`start_seq`):
//! - replies to snapshots produced before START (`seq < start_seq`, serial
//!   arithmetic) are ignored entirely, so a late reply from a previous session
//!   can neither drive nor re-stop the car;
//! - replies to snapshots not sent yet (`seq >= self.seq`) are ignored too;
//! - a STOP flag from the current session is honored even if its seq is a
//!   duplicate or out of order (stopping is always the safe side);
//! - a speed is used only if its seq is strictly newer than the last accepted
//!   one and at most [`MAX_CMD_AGE`] cycles old, otherwise the cycle counts
//!   as missed for the watchdog. A STOP flag is exempt from the age bound:
//!   stopping is always the safe side.

use crate::input_map::{InputEvent, InputMapper, DEBOUNCE_MS};
use crate::line::{line_position, Calibration, MAX_SENSORS};
use crate::motor::{clamp_speed, speed_to_duty_min};
use crate::protocol::{CarState, Command, WatchdogState, PROTOCOL_VERSION};
use crate::start_refusal::RefusalReason;
use crate::state::{RunState, StateEvent, StateMachine, StopReason};
use crate::throttle::{Throttle, ThrottleConfig};
use crate::ultrasonic::MAX_RANGE_MM;
use crate::watchdog::{SpeedWatchdog, WatchdogStatus, HOLD_CYCLES, RAMP_CYCLES};

/// Control period in milliseconds (20 Hz decision rate, SOFTWARE.md).
pub const CONTROL_PERIOD_MS: u32 = 50;

/// Default logic-rail brownout threshold (mV). The 1S LiPo feeds a buck-boost
/// to 3.3 V; below 3300 mV the cell is near empty and the regulator margin
/// is gone, so the car stops.
pub const BROWNOUT_MV: u16 = 3300;

/// Distance (mm, from the ultrasonic sensor face) below which a running car
/// is cut at once, and below which START is refused: the wall-crash guard.
/// 250 mm is a first guess for the coast distance at Mini 4WD speeds; tune it
/// on the track (issues.md). Must stay inside the sensor range, or every
/// reading would count as an obstacle (checked at compile time below).
pub const OBSTACLE_STOP_MM: u16 = 250;

const _: () = assert!(
    OBSTACLE_STOP_MM <= MAX_RANGE_MM,
    "OBSTACLE_STOP_MM must be inside the ultrasonic range"
);

/// Half of the u32 sequence space (2^31 - 1). A command whose forward distance
/// from the last accepted seq is within this range is "newer"; anything
/// further is treated as old (RFC 1982 serial-number comparison).
const SEQ_HALF_RANGE: u32 = u32::MAX / 2;

/// Oldest speed command (in control cycles) still accepted as fresh: the
/// age is `current seq - command seq`, so the normal reply to the previous
/// cycle's snapshot has age 1. 3 allows two extra cycles (100 ms) of
/// network/agent latency on top of that, while a reply stream lagging
/// further behind (each answer newer than the last, but describing a line
/// position from long ago) counts as missed and the watchdog holds, ramps
/// and stops instead of being kept fresh forever by stale speeds.
pub const MAX_CMD_AGE: u32 = 3;

/// Tunables for [`Controller`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ControllerConfig {
    /// Duty value that means 100 % (from [`crate::traits::MotorOutput::max_duty`]).
    pub duty_max: u16,
    /// Number of IR sensors fitted (clamped to [`MAX_SENSORS`]).
    pub sensor_count: usize,
    /// Watchdog hold cycles.
    pub hold_cycles: u16,
    /// Watchdog ramp cycles.
    pub ramp_cycles: u16,
    /// Button debounce time (ms).
    pub debounce_ms: u64,
    /// Brownout threshold (mV); a measured battery below this stops the car.
    pub brownout_mv: u16,
    /// Obstacle threshold (mm): a reading below this stops a running car and
    /// refuses START. See [`OBSTACLE_STOP_MM`].
    pub obstacle_stop_mm: u16,
    /// Car identifier sent in every [`CarState`] (the firmware derives it
    /// from the chip MAC; 0 when unknown).
    pub car_id: u32,
    /// Throttle shaping: acceleration limit and minimum effective duty.
    pub throttle: ThrottleConfig,
}

impl ControllerConfig {
    /// Defaults for the given motor duty range and sensor count.
    pub const fn new(duty_max: u16, sensor_count: usize) -> Self {
        Self {
            duty_max,
            sensor_count,
            hold_cycles: HOLD_CYCLES,
            ramp_cycles: RAMP_CYCLES,
            debounce_ms: DEBOUNCE_MS,
            brownout_mv: BROWNOUT_MV,
            obstacle_stop_mm: OBSTACLE_STOP_MM,
            car_id: 0,
            throttle: ThrottleConfig::new(),
        }
    }
}

/// Everything the controller needs for one cycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ControlInputs<'a> {
    /// Monotonic time (ms).
    pub now_ms: u64,
    /// Raw START/STOP button level (`true` = pressed / pin low).
    pub button_low: bool,
    /// Raw IR readings, left to right.
    pub raw_sensors: &'a [u16],
    /// Logic battery voltage, `None` if not measured.
    pub battery_mv: Option<u16>,
    /// Ultrasonic distance to the nearest obstacle ahead (mm), `None` when
    /// there is no echo in range or the sensor is not fitted.
    pub distance_mm: Option<u16>,
    /// Agent command received since the previous cycle, `None` if missed.
    pub command: Option<Command>,
}

/// Result of one cycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ControlOutput {
    /// Duty to apply to the motor (`0..=duty_max`).
    pub duty: u16,
    /// Speed actually applied this cycle (`0..=1000`): the watchdog's speed
    /// after throttle shaping. `duty` is derived from it.
    pub speed: u16,
    /// Run state after this cycle.
    pub state: RunState,
    /// Why the car is stopped, if it is.
    pub stop_reason: Option<StopReason>,
    /// Watchdog status after this cycle.
    pub watchdog: WatchdogStatus,
    /// Button event handled this cycle, if any. A START refused because the
    /// measured battery is below the brownout threshold, or because the IR
    /// calibration is not valid yet, is reported as `None`.
    pub event: Option<InputEvent>,
    /// Why a debounced START press was refused this cycle, if it was (once
    /// per press: it comes from the same debounced event as a START).
    pub refused: Option<RefusalReason>,
    /// Snapshot to send to the agent.
    pub car_state: CarState,
}

/// Pure controller: owns all non-hardware state of the car.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Controller {
    cfg: ControllerConfig,
    input: InputMapper,
    sm: StateMachine,
    wd: SpeedWatchdog,
    throttle: Throttle,
    calibration: Calibration,
    seq: u32,
    /// Car `seq` of the cycle in which the current RUNNING session started.
    start_seq: u32,
    /// Seq of the last accepted speed command (`start_seq - 1` right after START).
    last_cmd_seq: u32,
    /// A speed command has been accepted in the current RUNNING session.
    has_cmd: bool,
}

impl Controller {
    /// New controller in IDLE with motor duty 0.
    pub const fn new(cfg: ControllerConfig) -> Self {
        let mut wd = SpeedWatchdog::with_limits(cfg.hold_cycles, cfg.ramp_cycles);
        wd.cut();
        Self {
            cfg,
            input: InputMapper::with_debounce(cfg.debounce_ms),
            sm: StateMachine::new(),
            wd,
            throttle: Throttle::new(cfg.throttle.accel_per_cycle),
            calibration: Calibration::new(cfg.sensor_count),
            seq: 0,
            start_seq: 0,
            last_cmd_seq: u32::MAX,
            has_cmd: false,
        }
    }

    /// Current run state.
    pub const fn state(&self) -> RunState {
        self.sm.state()
    }

    /// Sensor calibration (auto-updated while IDLE).
    pub const fn calibration(&self) -> &Calibration {
        &self.calibration
    }

    /// Mutable calibration, e.g. to load stored values.
    pub fn calibration_mut(&mut self) -> &mut Calibration {
        &mut self.calibration
    }

    /// `true` when the ultrasonic reading is closer than the obstacle
    /// threshold. `None` (no echo in range) is never an obstacle.
    fn obstacle_ahead(&self, inputs: &ControlInputs<'_>) -> bool {
        inputs
            .distance_mm
            .is_some_and(|mm| mm < self.cfg.obstacle_stop_mm)
    }

    /// Run one control cycle.
    pub fn step(&mut self, inputs: &ControlInputs<'_>) -> ControlOutput {
        // Whether the car was running when this cycle began. The button is
        // interpreted against this, so a press that arrives in the same cycle
        // as a brownout stop is still a STOP press, never a START.
        let was_running = self.sm.state() == RunState::Running;

        // 0. Calibrate while IDLE, before the button is judged: a START
        // completing in the very cycle whose sample completes the sweep
        // then passes the calibration gate below, instead of being refused
        // while this same cycle's output already reports calibrated. The
        // sample is still a pre-START sweep sample (the car was IDLE when
        // it was taken). Observing again after the transitions below is
        // harmless (min/max of the same sample) and keeps the sample of a
        // calibration-reset cycle, which lands back in IDLE.
        if self.sm.state() == RunState::Idle {
            self.calibration.observe(inputs.raw_sensors);
        }

        // 1. Brownout: immediate cut, highest priority.
        if let Some(mv) = inputs.battery_mv {
            if mv < self.cfg.brownout_mv && self.sm.state() == RunState::Running {
                self.wd.cut();
                self.sm.handle(StateEvent::Stop(StopReason::Brownout));
            }
        }

        // 1b. Obstacle ahead: immediate cut, like brownout. The state machine
        // keeps the first stop reason, so a brownout in the same cycle wins.
        if self.obstacle_ahead(inputs) && self.sm.state() == RunState::Running {
            self.wd.cut();
            self.sm.handle(StateEvent::Stop(StopReason::Obstacle));
        }

        // 2. Physical button. While running, the first LOW sample is a STOP
        // (fast path in `InputMapper`, no debounce wait). It is judged against
        // `was_running`, so a press landing in the brownout cycle is a STOP
        // (the stop reason stays `Brownout`: the state machine keeps the first
        // reason) and the held press cannot turn into a START when the battery
        // recovers. A START is refused while a measured battery is below the
        // brownout threshold; the press is consumed by the debouncer and
        // `event` is reported as `None` for it.
        let low_battery = inputs
            .battery_mv
            .is_some_and(|mv| mv < self.cfg.brownout_mv);
        let obstacle = self.obstacle_ahead(inputs);
        let mut event = self
            .input
            .update(inputs.button_low, inputs.now_ms, was_running);
        // Same for an invalid IR calibration: every sensor would read 0, the
        // line would always be lost and the car would drive blind (or be
        // stopped at once by the agent). Sweep the sensors before START.
        let mut refused = None;
        if event == Some(InputEvent::Start) {
            // The raw slice must cover exactly the fitted array: a short
            // slice would remap the remaining sensors onto the wrong
            // positions, a long one does not match the calibration either.
            refused = if !self.calibration.is_valid()
                || inputs.raw_sensors.len() != self.calibration.sensor_count()
            {
                Some(RefusalReason::CalibrationInvalid)
            } else if low_battery {
                Some(RefusalReason::BatteryLow)
            } else if obstacle {
                Some(RefusalReason::ObstacleAhead)
            } else {
                None
            };
            if refused.is_some() {
                event = None;
            }
        }
        match event {
            Some(InputEvent::Stop) => {
                self.wd.cut();
                self.sm.handle(StateEvent::Stop(StopReason::Button));
            }
            Some(InputEvent::Start) => {
                self.wd.reset();
                // Session floor: only replies to this cycle's snapshot or later
                // ones count. `self.seq` is the seq of the CarState built below.
                self.start_seq = self.seq;
                self.last_cmd_seq = self.seq.wrapping_sub(1);
                self.has_cmd = false;
                self.sm.handle(StateEvent::Start);
            }
            Some(InputEvent::CalibrationReset) => {
                // Only emitted while not running: forget min/max and go back
                // to IDLE, where the calibration is learned again.
                self.calibration = Calibration::new(self.cfg.sensor_count);
                self.sm.handle(StateEvent::Reset);
            }
            None => {}
        }

        // 3. Agent command + watchdog, only while running.
        let mut speed = 0;
        let mut fresh_cmd = false;
        if self.sm.state() == RunState::Running {
            // Drop replies to snapshots from before START.
            let current = inputs.command.filter(|c| self.in_session(c.seq));
            if current.is_some_and(|c| c.is_stop()) {
                // STOP is honored even if duplicate / out of order.
                self.wd.cut();
                self.sm.handle(StateEvent::Stop(StopReason::AgentStop));
            } else {
                // Age bound (STOP above is exempt): `self.seq` is the
                // snapshot being built, so a reply to the previous one has
                // age 1. Older replies count as missed even when newer
                // than the last accepted one (a constant-lag trickle).
                let fresh = current.filter(|c| {
                    self.is_newer(c.seq) && self.seq.wrapping_sub(c.seq) <= MAX_CMD_AGE
                });
                if let Some(c) = fresh {
                    self.last_cmd_seq = c.seq;
                    self.has_cmd = true;
                    fresh_cmd = true;
                }
                speed = self.wd.tick(fresh.map(|c| clamp_speed(c.speed)));
                if self.wd.is_expired() {
                    self.sm.handle(StateEvent::Stop(StopReason::AgentTimeout));
                    speed = 0;
                }
            }
        }

        // 3b. Throttle shaping on the watchdog's speed. Any cut above (state
        // not RUNNING) resets the shaper in this same cycle: applied speed 0
        // now, and the next START ramps from 0. Acceleration only on a fresh
        // accepted command; during a watchdog hold/ramp the applied speed can
        // only hold or drop, so the watchdog ramp-down is never slowed.
        let speed = if self.sm.state() != RunState::Running {
            self.throttle.reset();
            0
        } else if fresh_cmd {
            self.throttle.step(speed)
        } else {
            self.throttle.step_no_rise(speed)
        };

        // 4. Sensors: calibrate while idle, then normalize and locate the line.
        if self.sm.state() == RunState::Idle {
            self.calibration.observe(inputs.raw_sensors);
        }
        // Until every sensor is calibrated, report no sensor data and no line:
        // a position computed from a partly calibrated array means nothing.
        let mut sensors = [0u16; MAX_SENSORS];
        let n = self.calibration.normalize(inputs.raw_sensors, &mut sensors);
        // A raw slice that does not cover exactly the fitted array cannot
        // be located on it: report uncalibrated (no sensors, no line)
        // rather than a position remapped from the wrong sensors.
        let calibrated = self.calibration.is_valid()
            && inputs.raw_sensors.len() == self.calibration.sensor_count();
        let line = if calibrated {
            line_position(&sensors[..n])
        } else {
            sensors = [0; MAX_SENSORS];
            None
        };

        let car_state = CarState {
            version: PROTOCOL_VERSION,
            car_id: self.cfg.car_id,
            seq: self.seq,
            // Wraps after ~49 days of uptime (documented in the protocol).
            uptime_ms: inputs.now_ms as u32,
            state: self.sm.state(),
            stop_reason: self.sm.stop_reason(),
            watchdog: WatchdogState::from(self.wd.status()),
            calibrated,
            line_position: line,
            sensors,
            sensor_count: n as u8,
            speed,
            // Only meaningful inside a RUNNING session (protocol docs).
            last_cmd_seq: (self.has_cmd && self.sm.state() == RunState::Running)
                .then_some(self.last_cmd_seq),
            battery_mv: inputs.battery_mv,
            distance_mm: inputs.distance_mm,
        };
        self.seq = self.seq.wrapping_add(1);

        ControlOutput {
            duty: speed_to_duty_min(
                speed,
                self.cfg.duty_max,
                self.cfg.throttle.min_duty_permille,
            ),
            speed,
            state: self.sm.state(),
            stop_reason: self.sm.stop_reason(),
            watchdog: self.wd.status(),
            event,
            refused,
            car_state,
        }
    }

    /// `true` if `seq` answers a snapshot already sent in the current RUNNING
    /// session: at or after `start_seq` and strictly before `self.seq` (the
    /// snapshot being built this cycle, not sent yet). Serial arithmetic:
    /// distance `seq - start_seq` mod 2^32 must be below `self.seq - start_seq`.
    /// A seq "from the future" is rejected: accepting it would raise
    /// `last_cmd_seq` past every real reply and starve the watchdog.
    fn in_session(&self, seq: u32) -> bool {
        seq.wrapping_sub(self.start_seq) < self.seq.wrapping_sub(self.start_seq)
    }

    /// `true` if `seq` is newer than the last accepted command (right after
    /// START that is `start_seq - 1`, so the reply to the START snapshot is
    /// the first one accepted). Serial-number arithmetic (RFC 1982 style): the
    /// distance `seq - last` (mod 2^32) must be in `1..=SEQ_HALF_RANGE`, so
    /// the comparison keeps working across the u32 wraparound. A distance of 0
    /// is a duplicate; a distance above half the range means "older".
    fn is_newer(&self, seq: u32) -> bool {
        let distance = seq.wrapping_sub(self.last_cmd_seq);
        (1..=SEQ_HALF_RANGE).contains(&distance)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    use crate::throttle::{ACCEL_PER_CYCLE, MIN_DUTY_PERMILLE};

    const DUTY_MAX: u16 = 1000;

    /// Default config with the acceleration limit disabled (`accel 0`), so
    /// tests about precedence, sequencing and the watchdog keep testing that
    /// and not the ramp-up. Throttle tests use [`ControllerConfig::new`].
    fn test_cfg(duty_max: u16, sensor_count: usize) -> ControllerConfig {
        let mut cfg = ControllerConfig::new(duty_max, sensor_count);
        cfg.throttle.accel_per_cycle = 0;
        cfg
    }

    /// Controller whose IR calibration is already valid (START is refused
    /// otherwise).
    fn calibrated(cfg: ControllerConfig) -> Controller {
        let mut c = Controller::new(cfg);
        c.calibration_mut().observe(&[0; MAX_SENSORS]);
        c.calibration_mut().observe(&[1000; MAX_SENSORS]);
        c
    }

    #[test]
    fn car_state_v2_fields_track_the_controller() {
        let mut cfg = test_cfg(DUTY_MAX, 3);
        cfg.car_id = 0xBEEF;
        let mut s = Sim::with(cfg);
        let out = s.step(false, GOOD_MV, None);
        let cs = out.car_state;
        assert_eq!(cs.car_id, 0xBEEF);
        assert_eq!(cs.uptime_ms, 0);
        assert!(cs.calibrated);
        assert_eq!(cs.stop_reason, None);
        assert_eq!(cs.watchdog, WatchdogState::Expired);
        assert_eq!(cs.last_cmd_seq, None);

        let mut s = Sim::with(cfg);
        s.press(GOOD_MV, None); // START
        let out = s.step(false, GOOD_MV, None);
        assert_eq!(out.car_state.last_cmd_seq, None, "no command yet");
        assert_eq!(out.car_state.watchdog, WatchdogState::Holding);
        let out = s.step(false, GOOD_MV, Some(500));
        let accepted = out.car_state.seq - 1;
        assert_eq!(out.car_state.last_cmd_seq, Some(accepted));
        assert_eq!(out.car_state.watchdog, WatchdogState::Fresh);
        assert_eq!(out.car_state.uptime_ms as u64, s.t - STEP_MS);

        let out = s.press(GOOD_MV, None); // STOP
        assert_eq!(out.car_state.stop_reason, Some(StopReason::Button));
        assert_eq!(out.car_state.watchdog, WatchdogState::Expired);
        assert_eq!(out.car_state.last_cmd_seq, None, "no session while stopped");
    }

    #[test]
    fn no_line_reported_while_calibration_invalid() {
        let mut c = Controller::new(test_cfg(DUTY_MAX, 3));
        // Only the left sensor sees a full span: the array is not calibrated.
        let mut i = inputs(0, false, None);
        i.raw_sensors = &[0, 500, 500];
        c.step(&i);
        i.raw_sensors = &[3000, 500, 500];
        let out = c.step(&i);
        assert!(!c.calibration().is_valid());
        assert_eq!(out.car_state.line_position, None);
        assert_eq!(out.car_state.sensors, [0; MAX_SENSORS]);
    }

    #[test]
    fn start_refused_while_calibration_invalid() {
        let mut c = Controller::new(test_cfg(DUTY_MAX, 3));
        c.step(&inputs(0, false, None));
        c.step(&inputs(50, false, None));
        c.step(&inputs(100, true, None));
        c.step(&inputs(150, true, None));
        c.step(&inputs(200, false, None));
        let out = c.step(&inputs(250, false, None));
        assert_eq!(out.event, None);
        assert_eq!(out.refused, Some(RefusalReason::CalibrationInvalid));
        assert_eq!(out.state, RunState::Idle);
        // Reported once per press, not on every following cycle.
        assert_eq!(c.step(&inputs(300, false, None)).refused, None);
    }

    #[test]
    fn start_refused_with_zero_sensors() {
        // Regression: sensor_count = 0 used to be vacuously "calibrated",
        // so a sensorless car passed the START gate and drove blind.
        let mut c = Controller::new(test_cfg(DUTY_MAX, 0));
        let step = |c: &mut Controller, now_ms: u64, button_low: bool| {
            c.step(&ControlInputs {
                now_ms,
                button_low,
                raw_sensors: &[],
                battery_mv: Some(3900),
                distance_mm: None,
                command: None,
            })
        };
        step(&mut c, 0, false);
        step(&mut c, 50, false);
        step(&mut c, 100, true);
        step(&mut c, 150, true);
        step(&mut c, 200, false);
        let out = step(&mut c, 250, false);
        assert_eq!(out.event, None);
        assert_eq!(out.refused, Some(RefusalReason::CalibrationInvalid));
        assert_eq!(out.state, RunState::Idle);
        assert!(!out.car_state.calibrated);
        assert_eq!(out.car_state.sensor_count, 0);
        assert_eq!(out.car_state.line_position, None);
    }

    #[test]
    fn short_raw_slice_while_running_reports_uncalibrated_no_line() {
        // Regression: a raw slice shorter than the fitted array used to be
        // located as if those were all the sensors (positions remapped).
        let mut c = calibrated(test_cfg(DUTY_MAX, 5));
        let step = |c: &mut Controller, now_ms: u64, button_low: bool, raw: &[u16]| {
            c.step(&ControlInputs {
                now_ms,
                button_low,
                raw_sensors: raw,
                battery_mv: Some(3900),
                distance_mm: None,
                command: None,
            })
        };
        step(&mut c, 0, false, &[0; 5]);
        step(&mut c, 50, false, &[0; 5]);
        step(&mut c, 100, true, &[0; 5]);
        step(&mut c, 150, true, &[0; 5]);
        step(&mut c, 200, false, &[0; 5]);
        let out = step(&mut c, 250, false, &[0; 5]);
        assert_eq!(out.state, RunState::Running);
        // 3 readings for a 5-sensor array, the leftmost at full scale.
        let out = step(&mut c, 300, false, &[1000, 0, 0]);
        assert!(!out.car_state.calibrated);
        assert_eq!(out.car_state.line_position, None);
        assert_eq!(out.car_state.sensors, [0; MAX_SENSORS]);
        // A longer slice does not match the array either.
        let out = step(&mut c, 350, false, &[0, 0, 1000, 0, 0, 0]);
        assert!(!out.car_state.calibrated);
        assert_eq!(out.car_state.line_position, None);
    }

    #[test]
    fn start_completing_calibration_in_the_same_cycle_is_accepted() {
        // The sweep sample that completes the calibration arrives in the
        // very cycle the START press completes: the gate must see it
        // (observe before judging the button while IDLE), not refuse the
        // START while reporting calibrated = true for the same cycle.
        let mut c = Controller::new(test_cfg(DUTY_MAX, 3));
        c.step(&inputs(0, false, None));
        c.step(&inputs(50, false, None));
        c.step(&inputs(100, true, None));
        c.step(&inputs(150, true, None));
        c.step(&inputs(200, false, None));
        let mut i = inputs(250, false, None);
        i.raw_sensors = &[1000, 1000, 1000];
        let out = c.step(&i);
        assert_eq!(out.event, Some(InputEvent::Start));
        assert_eq!(out.refused, None);
        assert_eq!(out.state, RunState::Running);
        assert!(out.car_state.calibrated);
    }

    #[test]
    fn start_refused_while_battery_low_reports_reason() {
        let mut c = calibrated(test_cfg(DUTY_MAX, 3));
        c.step(&inputs(0, false, None));
        c.step(&inputs(50, false, None));
        let mut i = inputs(100, true, None);
        i.battery_mv = Some(3000);
        c.step(&i);
        i.now_ms = 150;
        c.step(&i);
        i.button_low = false;
        i.now_ms = 200;
        c.step(&i);
        i.now_ms = 250;
        let out = c.step(&i);
        assert_eq!(out.refused, Some(RefusalReason::BatteryLow));
        assert_eq!(out.state, RunState::Idle);
    }

    fn inputs(now_ms: u64, button_low: bool, command: Option<Command>) -> ControlInputs<'static> {
        ControlInputs {
            now_ms,
            button_low,
            raw_sensors: &[0, 0, 0],
            battery_mv: Some(3900),
            distance_mm: None,
            command,
        }
    }

    fn cmd(seq: u32, speed: u16) -> Option<Command> {
        Some(Command {
            seq,
            speed,
            flags: 0,
        })
    }

    fn started() -> (Controller, u64) {
        let mut c = calibrated(test_cfg(DUTY_MAX, 3));
        c.step(&inputs(0, false, None));
        c.step(&inputs(50, false, None));
        c.step(&inputs(100, true, None));
        c.step(&inputs(150, true, None));
        c.step(&inputs(200, false, None));
        // START fires on the debounced release (short press).
        let out = c.step(&inputs(250, false, None));
        assert_eq!(out.event, Some(InputEvent::Start));
        assert_eq!(out.state, RunState::Running);
        // START happened in the cycle with car seq 5, so seq 5 is the first
        // reply of the session.
        c.step(&inputs(300, false, cmd(5, 0)));
        (c, 350)
    }

    #[test]
    fn boots_idle_with_zero_duty() {
        let mut c = calibrated(test_cfg(DUTY_MAX, 3));
        let out = c.step(&inputs(0, false, cmd(1, 1000)));
        assert_eq!(out.state, RunState::Idle);
        assert_eq!(out.duty, 0);
    }

    #[test]
    fn follows_agent_speed() {
        let (mut c, t) = started();
        let out = c.step(&inputs(t, false, cmd(6, 600)));
        assert_eq!((out.speed, out.duty), (600, 600));
    }

    #[test]
    fn stale_command_counts_as_missed() {
        let (mut c, t) = started();
        c.step(&inputs(t, false, cmd(6, 600)));
        let out = c.step(&inputs(t + 50, false, cmd(6, 900)));
        assert_eq!(out.speed, 600);
        assert_eq!(out.watchdog, WatchdogStatus::Holding { missed: 1 });
    }

    #[test]
    fn agent_silence_holds_ramps_and_stops() {
        let (mut c, mut t) = started();
        c.step(&inputs(t, false, cmd(6, 1000)));
        let mut last = c.step(&inputs(t, false, None));
        for _ in 1..(HOLD_CYCLES + RAMP_CYCLES) {
            t += 50;
            last = c.step(&inputs(t, false, None));
        }
        assert_eq!(last.state, RunState::Stopped);
        assert_eq!(last.stop_reason, Some(StopReason::AgentTimeout));
        assert_eq!(last.duty, 0);
    }

    #[test]
    fn button_stop_is_immediate() {
        let (mut c, t) = started();
        c.step(&inputs(t, false, cmd(6, 1000)));
        c.step(&inputs(t + 50, false, cmd(7, 1000)));
        // First LOW sample while running: STOP in this very step.
        let out = c.step(&inputs(t + 100, true, cmd(8, 1000)));
        assert_eq!(out.event, Some(InputEvent::Stop));
        assert_eq!(out.refused, None);
        assert_eq!((out.state, out.duty), (RunState::Stopped, 0));
    }

    #[test]
    fn brownout_is_immediate() {
        let (mut c, t) = started();
        c.step(&inputs(t, false, cmd(6, 1000)));
        let mut i = inputs(t + 50, false, cmd(7, 1000));
        i.battery_mv = Some(3000);
        let out = c.step(&i);
        assert_eq!(out.stop_reason, Some(StopReason::Brownout));
        assert_eq!(out.duty, 0);
    }

    /// Inputs with an ultrasonic reading; everything else as [`inputs`].
    fn inputs_with_distance(
        now_ms: u64,
        button_low: bool,
        command: Option<Command>,
        distance_mm: Option<u16>,
    ) -> ControlInputs<'static> {
        ControlInputs {
            distance_mm,
            ..inputs(now_ms, button_low, command)
        }
    }

    #[test]
    fn obstacle_inside_threshold_cuts_running_car_at_once() {
        let (mut c, t) = started();
        c.step(&inputs(t, false, cmd(6, 1000)));
        let near = Some(OBSTACLE_STOP_MM - 1);
        let out = c.step(&inputs_with_distance(t + 50, false, cmd(7, 1000), near));
        assert_eq!(out.state, RunState::Stopped);
        assert_eq!(out.stop_reason, Some(StopReason::Obstacle));
        assert_eq!((out.speed, out.duty), (0, 0));
    }

    #[test]
    fn obstacle_at_threshold_does_not_cut() {
        // The threshold is exclusive: a reading equal to it is not an obstacle.
        let (mut c, t) = started();
        let out = c.step(&inputs_with_distance(
            t,
            false,
            cmd(6, 1000),
            Some(OBSTACLE_STOP_MM),
        ));
        assert_eq!(out.state, RunState::Running);
        assert_eq!(out.stop_reason, None);
    }

    #[test]
    fn missing_echo_never_cuts() {
        let (mut c, t) = started();
        let out = c.step(&inputs_with_distance(t, false, cmd(6, 1000), None));
        assert_eq!(out.state, RunState::Running);
        assert_eq!(out.car_state.distance_mm, None);
    }

    #[test]
    fn brownout_wins_over_obstacle_in_the_same_cycle() {
        let (mut c, t) = started();
        let mut i = inputs_with_distance(t, false, cmd(6, 1000), Some(100));
        i.battery_mv = Some(3000);
        let out = c.step(&i);
        assert_eq!(out.stop_reason, Some(StopReason::Brownout));
    }

    #[test]
    fn car_state_reports_distance() {
        let (mut c, t) = started();
        let out = c.step(&inputs_with_distance(t, false, cmd(6, 1000), Some(1234)));
        assert_eq!(out.car_state.distance_mm, Some(1234));
    }

    #[test]
    fn start_refused_with_obstacle_ahead() {
        let mut c = calibrated(test_cfg(DUTY_MAX, 3));
        let near = Some(100);
        c.step(&inputs_with_distance(0, false, None, near));
        c.step(&inputs_with_distance(50, false, None, near));
        c.step(&inputs_with_distance(100, true, None, near));
        c.step(&inputs_with_distance(150, true, None, near));
        c.step(&inputs_with_distance(200, false, None, near));
        let out = c.step(&inputs_with_distance(250, false, None, near));
        assert_eq!(out.event, None);
        assert_eq!(out.refused, Some(RefusalReason::ObstacleAhead));
        assert_eq!((out.state, out.duty), (RunState::Idle, 0));
    }

    #[test]
    fn start_accepted_once_obstacle_is_gone() {
        let mut c = calibrated(test_cfg(DUTY_MAX, 3));
        let near = Some(100);
        c.step(&inputs_with_distance(0, false, None, near));
        c.step(&inputs_with_distance(50, false, None, near));
        c.step(&inputs_with_distance(100, true, None, near));
        c.step(&inputs_with_distance(150, true, None, near));
        c.step(&inputs_with_distance(200, false, None, near));
        c.step(&inputs_with_distance(250, false, None, near)); // refused
                                                               // Obstacle cleared (no echo): the next press starts the car.
        c.step(&inputs_with_distance(300, true, None, None));
        c.step(&inputs_with_distance(350, true, None, None));
        c.step(&inputs_with_distance(400, false, None, None));
        let out = c.step(&inputs_with_distance(450, false, None, None));
        assert_eq!(out.event, Some(InputEvent::Start));
        assert_eq!(out.state, RunState::Running);
    }

    #[test]
    fn obstacle_stop_reason_is_reported_in_car_state() {
        let (mut c, t) = started();
        let out = c.step(&inputs_with_distance(t, false, None, Some(10)));
        assert_eq!(out.car_state.stop_reason, Some(StopReason::Obstacle));
        assert_eq!(out.car_state.state, RunState::Stopped);
    }

    #[test]
    fn agent_stop_flag_stops() {
        let (mut c, t) = started();
        let out = c.step(&inputs(
            t,
            false,
            Some(Command {
                seq: 6,
                speed: 800,
                flags: crate::protocol::flags::STOP,
            }),
        ));
        assert_eq!(out.stop_reason, Some(StopReason::AgentStop));
        assert_eq!(out.duty, 0);
    }

    #[test]
    fn seq_increments() {
        let mut c = calibrated(test_cfg(DUTY_MAX, 3));
        let a = c.step(&inputs(0, false, None)).car_state.seq;
        let b = c.step(&inputs(50, false, None)).car_state.seq;
        assert_eq!(b, a + 1);
    }

    // ---- Scripted-simulation helpers (50 ms per step, CONTROL_PERIOD_MS) ----

    const STEP_MS: u64 = CONTROL_PERIOD_MS as u64;
    /// Battery level that is healthy (above the 3300 mV brownout threshold).
    const GOOD_MV: Option<u16> = Some(3900);

    struct Sim {
        c: Controller,
        t: u64,
        /// `car_state.seq` of the previous step; commands echo it, exactly
        /// like the firmware loop (reply to step k-1 is fed into step k).
        last_car_seq: u32,
        sensors: [u16; 3],
    }

    fn stop_cmd(seq: u32) -> Option<Command> {
        Some(Command {
            seq,
            speed: 900,
            flags: crate::protocol::flags::STOP,
        })
    }

    impl Sim {
        fn with(cfg: ControllerConfig) -> Self {
            Self {
                c: calibrated(cfg),
                t: 0,
                last_car_seq: 0,
                sensors: [0; 3],
            }
        }

        fn new() -> Self {
            Self::with(test_cfg(DUTY_MAX, 3))
        }

        /// One step with an explicit (possibly absent) command.
        fn step_cmd(
            &mut self,
            button_low: bool,
            battery_mv: Option<u16>,
            command: Option<Command>,
        ) -> ControlOutput {
            let sensors = self.sensors;
            let out = self.c.step(&ControlInputs {
                now_ms: self.t,
                button_low,
                raw_sensors: &sensors,
                battery_mv,
                distance_mm: None,
                command,
            });
            self.t += STEP_MS;
            self.last_car_seq = out.car_state.seq;
            out
        }

        /// One step with a command echoing the previous snapshot if `speed` is `Some`.
        fn step(
            &mut self,
            button_low: bool,
            battery_mv: Option<u16>,
            speed: Option<u16>,
        ) -> ControlOutput {
            let seq = self.last_car_seq;
            let command = speed.map(|speed| Command {
                seq,
                speed,
                flags: 0,
            });
            self.step_cmd(button_low, battery_mv, command)
        }

        /// Steps with the button released (long enough to settle the debouncer).
        fn release(&mut self, battery_mv: Option<u16>, speed: Option<u16>) {
            self.step(false, battery_mv, speed);
            self.step(false, battery_mv, speed);
        }

        /// Full short press: 2 released steps, then 2 low steps (30 ms
        /// debounce < 2 steps). While running the first low step is the STOP
        /// (fast path); otherwise START fires on the debounced release, so 2
        /// released steps follow. Returns the output of the last step.
        fn press(&mut self, battery_mv: Option<u16>, speed: Option<u16>) -> ControlOutput {
            self.release(battery_mv, speed);
            let running = self.c.state() == RunState::Running;
            self.step(true, battery_mv, speed);
            let out = self.step(true, battery_mv, speed);
            if running {
                return out;
            }
            self.step(false, battery_mv, speed);
            self.step(false, battery_mv, speed)
        }

        /// Boot, press START with a healthy battery, assert RUNNING.
        fn running() -> Self {
            let mut s = Self::new();
            let out = s.press(GOOD_MV, None);
            assert_eq!(out.event, Some(InputEvent::Start));
            assert_eq!(out.state, RunState::Running);
            s
        }
    }

    // (1) Boot state.
    #[test]
    fn boots_expired_and_ignores_commands() {
        let mut s = Sim::new();
        for _ in 0..5 {
            let out = s.step(false, GOOD_MV, Some(1000));
            assert_eq!(out.state, RunState::Idle);
            assert_eq!(out.duty, 0);
            assert_eq!(out.watchdog, WatchdogStatus::Expired);
        }
    }

    #[test]
    fn button_held_from_boot_never_starts() {
        let mut s = Sim::new();
        // 2 s of low level = 40 steps.
        for _ in 0..40 {
            let out = s.step(true, GOOD_MV, Some(1000));
            assert_eq!(out.event, None);
            assert_eq!(out.state, RunState::Idle);
            assert_eq!(out.duty, 0);
            assert_eq!(out.watchdog, WatchdogStatus::Expired);
        }
    }

    // (2) Commands ignored while IDLE / STOPPED.
    #[test]
    fn commands_ignored_while_stopped() {
        let mut s = Sim::running();
        s.step(false, GOOD_MV, Some(800));
        let out = s.press(GOOD_MV, Some(800));
        assert_eq!(out.state, RunState::Stopped);
        for _ in 0..5 {
            let out = s.step(false, GOOD_MV, Some(1000));
            assert_eq!(out.state, RunState::Stopped);
            assert_eq!(out.duty, 0);
        }
    }

    // (3) Clamping and zero speed.
    #[test]
    fn speed_above_max_is_clamped_to_full_duty() {
        let mut s = Sim::with(test_cfg(1023, 3));
        s.press(GOOD_MV, None);
        let out = s.step(false, GOOD_MV, Some(5000));
        assert_eq!((out.speed, out.duty), (1000, 1023));
    }

    #[test]
    fn zero_speed_command_keeps_running() {
        let mut s = Sim::running();
        s.step(false, GOOD_MV, Some(700));
        let out = s.step(false, GOOD_MV, Some(0));
        assert_eq!((out.duty, out.state), (0, RunState::Running));
        assert_eq!(out.watchdog, WatchdogStatus::Fresh);
    }

    // (4) Hold, ramp, expire, restart only by physical START.
    #[test]
    fn watchdog_hold_ramp_zero_then_needs_physical_start() {
        let mut s = Sim::running();
        let out = s.step(false, GOOD_MV, Some(1000));
        assert_eq!(out.duty, 1000);
        for _ in 0..HOLD_CYCLES {
            let out = s.step(false, GOOD_MV, None);
            assert_eq!(out.duty, 1000);
            assert_eq!(out.state, RunState::Running);
        }
        let mut prev = 1000;
        for _ in 0..(RAMP_CYCLES - 1) {
            let out = s.step(false, GOOD_MV, None);
            assert!(out.duty > 0 && out.duty < prev, "ramp must decrease");
            assert_eq!(out.state, RunState::Running);
            prev = out.duty;
        }
        let out = s.step(false, GOOD_MV, None);
        assert_eq!(out.duty, 0);
        assert_eq!(out.state, RunState::Stopped);
        assert_eq!(out.stop_reason, Some(StopReason::AgentTimeout));

        // A fresh command alone does not restart.
        let out = s.step(false, GOOD_MV, Some(1000));
        assert_eq!((out.state, out.duty), (RunState::Stopped, 0));

        // Physical START restarts; commands work again.
        let out = s.press(GOOD_MV, None);
        assert_eq!(out.state, RunState::Running);
        assert_eq!(out.stop_reason, None);
        let out = s.step(false, GOOD_MV, Some(500));
        assert_eq!(out.duty, 500);
    }

    // (5) Instant cut on button STOP.
    #[test]
    fn button_stop_cuts_in_the_same_step() {
        let mut s = Sim::running();
        s.release(GOOD_MV, Some(1000));
        let out = s.step(false, GOOD_MV, Some(1000));
        assert_eq!(out.duty, 1000);
        // A single LOW sample (one 50 ms cycle) is enough: no debounce wait.
        let out = s.step(true, GOOD_MV, Some(1000));
        assert_eq!(out.event, Some(InputEvent::Stop));
        assert_eq!(out.duty, 0);
        assert_eq!(out.stop_reason, Some(StopReason::Button));
        assert_eq!(out.watchdog, WatchdogStatus::Expired);
        // Holding the button does not restart the car.
        let out = s.step(true, GOOD_MV, Some(1000));
        assert_eq!(
            (out.event, out.state, out.duty),
            (None, RunState::Stopped, 0)
        );
    }

    #[test]
    fn short_press_starts_only_on_release() {
        let mut s = Sim::new();
        s.release(GOOD_MV, None);
        // Held for 1 s (under LONG_PRESS_MS): still IDLE, no event.
        for _ in 0..20 {
            let out = s.step(true, GOOD_MV, None);
            assert_eq!(out.event, None);
            assert_eq!(out.state, RunState::Idle);
        }
        assert_eq!(s.step(false, GOOD_MV, None).event, None);
        let out = s.step(false, GOOD_MV, None);
        assert_eq!(out.event, Some(InputEvent::Start));
        assert_eq!(out.state, RunState::Running);
    }

    #[test]
    fn long_press_resets_calibration_and_returns_to_idle() {
        let mut s = Sim::running();
        s.press(GOOD_MV, None); // STOP
        assert_eq!(s.c.state(), RunState::Stopped);
        assert!(s.c.calibration().is_valid());
        s.release(GOOD_MV, None);
        // Hold 2.5 s while STOPPED: one CalibrationReset, never a START.
        let mut resets = 0;
        for _ in 0..50 {
            let out = s.step(true, GOOD_MV, None);
            if out.event == Some(InputEvent::CalibrationReset) {
                resets += 1;
                assert_eq!(out.state, RunState::Idle);
                assert_eq!(out.stop_reason, None);
            }
            assert_ne!(out.event, Some(InputEvent::Start));
        }
        assert_eq!(resets, 1);
        assert!(!s.c.calibration().is_valid(), "calibration forgotten");
        // The release after a long press does not START.
        s.step(false, GOOD_MV, None);
        let out = s.step(false, GOOD_MV, None);
        assert_eq!(out.event, None);
        assert_eq!(out.state, RunState::Idle);
        // A new sweep in IDLE makes calibration valid again.
        s.sensors = [0, 0, 0];
        s.step(false, GOOD_MV, None);
        s.sensors = [3000, 3000, 3000];
        s.step(false, GOOD_MV, None);
        assert!(s.c.calibration().is_valid());
    }

    // (6) Brownout.
    #[test]
    fn brownout_threshold_is_exclusive() {
        let mut s = Sim::running();
        let out = s.step(false, Some(BROWNOUT_MV), Some(1000));
        assert_eq!((out.state, out.duty), (RunState::Running, 1000));
        let out = s.step(false, Some(BROWNOUT_MV - 1), Some(1000));
        assert_eq!(out.duty, 0);
        assert_eq!(out.state, RunState::Stopped);
        assert_eq!(out.stop_reason, Some(StopReason::Brownout));
    }

    #[test]
    fn brownout_while_idle_does_nothing() {
        let mut s = Sim::new();
        let out = s.step(false, Some(3000), None);
        assert_eq!((out.state, out.stop_reason), (RunState::Idle, None));
    }

    #[test]
    fn unmeasured_battery_never_browns_out() {
        let mut s = Sim::running();
        let out = s.step(false, None, Some(900));
        assert_eq!((out.state, out.duty), (RunState::Running, 900));
        assert_eq!(out.car_state.battery_mv, None);
    }

    // (7) Bug 2 regressions.
    #[test]
    fn press_completing_with_brownout_does_not_restart() {
        let mut s = Sim::running();
        s.release(GOOD_MV, Some(1000));
        // The press starts in the same cycle the battery drops: it is a STOP
        // press (the car was running), and the reason stays Brownout.
        let out = s.step(true, Some(3000), Some(1000));
        assert_eq!(out.event, Some(InputEvent::Stop));
        assert_eq!(out.state, RunState::Stopped);
        assert_eq!(out.stop_reason, Some(StopReason::Brownout));
        assert_eq!(out.duty, 0);
        assert_eq!(out.watchdog, WatchdogStatus::Expired);
        // The battery recovers once the motor is cut; the held press must
        // still not turn into a START.
        for _ in 0..10 {
            let out = s.step(true, GOOD_MV, Some(1000));
            assert_eq!(out.event, None);
            assert_eq!((out.state, out.duty), (RunState::Stopped, 0));
        }
    }

    #[test]
    fn start_refused_while_battery_low() {
        let mut s = Sim::new();
        let out = s.press(Some(3000), Some(1000));
        assert_eq!(out.event, None);
        assert_eq!((out.state, out.duty), (RunState::Idle, 0));
        assert_eq!(out.watchdog, WatchdogStatus::Expired);
        // A second press with a good battery works.
        let out = s.press(GOOD_MV, None);
        assert_eq!(out.event, Some(InputEvent::Start));
        assert_eq!(out.state, RunState::Running);
    }

    #[test]
    fn start_refused_from_stopped_while_battery_low() {
        let mut s = Sim::running();
        s.step(false, Some(3000), Some(500)); // brownout stop
        let out = s.press(Some(3000), None);
        assert_eq!(out.event, None);
        assert_eq!(out.state, RunState::Stopped);
        assert_eq!(out.stop_reason, Some(StopReason::Brownout));
        assert_eq!(out.refused, Some(RefusalReason::BatteryLow));
    }

    #[test]
    fn start_allowed_with_unmeasured_or_threshold_battery() {
        let mut s = Sim::new();
        assert_eq!(s.press(None, None).state, RunState::Running);
        let mut s = Sim::new();
        let out = s.press(Some(BROWNOUT_MV), None);
        assert_eq!(out.state, RunState::Running);
        assert_eq!(out.event, Some(InputEvent::Start));
    }

    // (8) Agent STOP.
    #[test]
    fn agent_stop_flag_cuts_even_with_speed() {
        let mut s = Sim::running();
        let seq = s.last_car_seq;
        let out = s.step_cmd(false, GOOD_MV, stop_cmd(seq));
        assert_eq!(out.duty, 0);
        assert_eq!(out.stop_reason, Some(StopReason::AgentStop));
        assert_eq!(out.state, RunState::Stopped);
    }

    #[test]
    fn duplicate_or_older_stop_in_session_still_stops_at_once() {
        // Session floor is car seq 5 (START cycle); seq 7 is accepted first.
        for stop_seq in [7, 6] {
            let mut s = Sim::running();
            assert_eq!(s.c.start_seq, 5);
            // Echo replies to snapshots 5 and 6 so that snapshot 7 has been sent.
            s.step(false, GOOD_MV, Some(600));
            s.step(false, GOOD_MV, Some(600));
            let out = s.step_cmd(false, GOOD_MV, cmd(7, 600));
            assert_eq!(out.speed, 600);
            let out = s.step_cmd(false, GOOD_MV, stop_cmd(stop_seq));
            assert_eq!(out.duty, 0, "stop seq {stop_seq}");
            assert_eq!(out.state, RunState::Stopped);
            assert_eq!(out.stop_reason, Some(StopReason::AgentStop));
            assert_eq!(out.watchdog, WatchdogStatus::Expired);
        }
    }

    #[test]
    fn pre_start_stop_reply_does_not_stop_new_session() {
        let mut s = Sim::new();
        s.release(GOOD_MV, None);
        s.step(true, GOOD_MV, None);
        s.step(true, GOOD_MV, None);
        s.step(false, GOOD_MV, None);
        // START completes (on release) in this cycle while the agent's reply
        // to the previous (IDLE) snapshot carries the STOP flag.
        let pre_start = s.last_car_seq;
        let out = s.step_cmd(false, GOOD_MV, stop_cmd(pre_start));
        assert_eq!(out.event, Some(InputEvent::Start));
        assert_eq!(out.state, RunState::Running);
        // The same stale reply arriving late again is still ignored.
        let out = s.step_cmd(false, GOOD_MV, stop_cmd(pre_start));
        assert_eq!(out.state, RunState::Running);
        assert_eq!(out.stop_reason, None);
        assert_eq!(out.watchdog, WatchdogStatus::Holding { missed: 2 });
    }

    #[test]
    fn first_reply_to_start_snapshot_is_fresh() {
        let mut s = Sim::running();
        let start = s.c.start_seq;
        assert_eq!(s.last_car_seq, start);
        let out = s.step_cmd(false, GOOD_MV, cmd(start, 450));
        assert_eq!(out.speed, 450);
        assert_eq!(out.watchdog, WatchdogStatus::Fresh);
    }

    // (9) Sequence handling.
    #[test]
    fn duplicate_and_older_seq_count_as_missed() {
        let mut s = Sim::running();
        // Echo replies to snapshots 5..=11 so that snapshot 12 has been sent.
        for _ in 5..=11 {
            s.step(false, GOOD_MV, Some(600));
        }
        s.step_cmd(false, GOOD_MV, cmd(12, 600));
        let out = s.step_cmd(false, GOOD_MV, cmd(12, 900));
        assert_eq!(out.watchdog, WatchdogStatus::Holding { missed: 1 });
        assert_eq!(out.speed, 600);
        let out = s.step_cmd(false, GOOD_MV, cmd(11, 900));
        assert_eq!(out.watchdog, WatchdogStatus::Holding { missed: 2 });
        assert_eq!(out.speed, 600);
    }

    #[test]
    fn constant_lag_trickle_counts_as_missed_and_times_out() {
        // Regression: replies arriving with a constant 10-cycle lag are
        // each newer than the last accepted one, so without an age bound
        // they kept the watchdog fresh forever on 500 ms-old speeds.
        assert_eq!(MAX_CMD_AGE, 3);
        let mut s = Sim::running();
        assert_eq!(s.step(false, GOOD_MV, Some(600)).speed, 600);
        // Silence while the lagged queue builds up: hold, then ramp.
        for _ in 0..9 {
            s.step(false, GOOD_MV, None);
        }
        // Now a reply every cycle, always 10 cycles old, asking full speed.
        let mut last = None;
        for _ in 0..20 {
            let current = s.last_car_seq + 1;
            let out = s.step_cmd(false, GOOD_MV, cmd(current - 10, 1000));
            assert_ne!(out.watchdog, WatchdogStatus::Fresh);
            assert!(out.speed < 600, "stale speed applied: {}", out.speed);
            let stopped = out.state == RunState::Stopped;
            last = Some(out);
            if stopped {
                break;
            }
        }
        let last = last.unwrap();
        assert_eq!(last.state, RunState::Stopped);
        assert_eq!(last.stop_reason, Some(StopReason::AgentTimeout));
        assert_eq!(last.duty, 0);
    }

    #[test]
    fn very_old_reply_after_ramp_does_not_resurrect() {
        let mut s = Sim::running();
        s.step(false, GOOD_MV, Some(600));
        // 14 missed cycles: deep in the ramp (600 -> 120).
        let mut out = None;
        for _ in 0..14 {
            out = Some(s.step(false, GOOD_MV, None));
        }
        assert_eq!(out.unwrap().speed, 120);
        // A reply to snapshot 6 arrives at cycle 21: age 15, newer than
        // the last accepted (5) but far too old to drive on.
        let out = s.step_cmd(false, GOOD_MV, cmd(6, 1000));
        assert_eq!(out.state, RunState::Running);
        assert_eq!(out.speed, 60, "ramp continues, no resurrection");
        let out = s.step(false, GOOD_MV, None);
        assert_eq!(out.state, RunState::Stopped);
        assert_eq!(out.stop_reason, Some(StopReason::AgentTimeout));
    }

    #[test]
    fn reply_within_age_bound_is_accepted_beyond_it_is_missed() {
        // Age exactly MAX_CMD_AGE (reply to snapshot 6 at cycle 9).
        let mut s = Sim::running();
        s.step(false, GOOD_MV, Some(600));
        s.step(false, GOOD_MV, None);
        s.step(false, GOOD_MV, None);
        let out = s.step_cmd(false, GOOD_MV, cmd(6, 700));
        assert_eq!((out.speed, out.watchdog), (700, WatchdogStatus::Fresh));
        // Age MAX_CMD_AGE + 1 (same reply one cycle later) counts as missed.
        let mut s = Sim::running();
        s.step(false, GOOD_MV, Some(600));
        for _ in 0..3 {
            s.step(false, GOOD_MV, None);
        }
        let out = s.step_cmd(false, GOOD_MV, cmd(6, 700));
        assert_eq!(out.speed, 600);
        assert_eq!(out.watchdog, WatchdogStatus::Holding { missed: 4 });
    }

    #[test]
    fn old_stop_in_session_is_still_honored() {
        // STOP is exempt from the age bound: an old STOP from this session
        // stops the car even deep in the watchdog ramp.
        let mut s = Sim::running();
        let start = s.c.start_seq;
        s.step(false, GOOD_MV, Some(600));
        for _ in 0..8 {
            s.step(false, GOOD_MV, None);
        }
        let out = s.step_cmd(false, GOOD_MV, stop_cmd(start));
        assert_eq!((out.state, out.duty), (RunState::Stopped, 0));
        assert_eq!(out.stop_reason, Some(StopReason::AgentStop));
    }

    #[test]
    fn seq_wraparound_is_accepted() {
        let mut s = Sim::new();
        // START lands on car seq u32::MAX - 2 (press takes 6 steps).
        s.c.seq = u32::MAX - 7;
        assert_eq!(s.press(GOOD_MV, None).state, RunState::Running);
        assert_eq!(s.c.start_seq, u32::MAX - 2);
        // Each reply echoes the snapshot sent in the previous cycle.
        for (i, seq) in [u32::MAX - 2, u32::MAX - 1, u32::MAX, 0]
            .into_iter()
            .enumerate()
        {
            let speed = 100 + i as u16;
            let out = s.step_cmd(false, GOOD_MV, cmd(seq, speed));
            assert_eq!(out.speed, speed, "seq {seq} must be accepted");
            assert_eq!(out.watchdog, WatchdogStatus::Fresh);
        }
    }

    #[test]
    fn future_seq_is_rejected_and_does_not_starve_real_replies() {
        let mut s = Sim::running();
        let base = s.c.start_seq;
        s.step_cmd(false, GOOD_MV, cmd(base, 300));
        // A reply to a snapshot the car has not sent yet is ignored (missed)...
        let ahead = s.last_car_seq.wrapping_add(1000);
        let out = s.step_cmd(false, GOOD_MV, cmd(ahead, 900));
        assert_eq!(out.speed, 300);
        assert_eq!(out.watchdog, WatchdogStatus::Holding { missed: 1 });
        // ...and does not block the next genuine echo.
        let out = s.step(false, GOOD_MV, Some(400));
        assert_eq!(out.speed, 400);
        assert_eq!(out.watchdog, WatchdogStatus::Fresh);
    }

    #[test]
    fn late_reply_from_previous_session_is_rejected_after_restart() {
        let mut s = Sim::running();
        // Accept a command, remember a snapshot seq from before the STOP.
        let out = s.step(false, GOOD_MV, Some(500));
        assert_eq!(out.speed, 500);
        let old_snapshot = out.car_state.seq;
        s.press(GOOD_MV, None); // STOP
        let out = s.press(GOOD_MV, None); // START
        assert_eq!(out.state, RunState::Running);
        // A late full-speed reply to the pre-STOP snapshot must not drive.
        let out = s.step_cmd(false, GOOD_MV, cmd(old_snapshot, 1000));
        // (The START cycle itself already counted as missed #1.)
        assert_eq!(out.speed, 0);
        assert_eq!(out.watchdog, WatchdogStatus::Holding { missed: 2 });
        assert_eq!(out.state, RunState::Running);
        // A reply to a post-START snapshot works.
        let out = s.step(false, GOOD_MV, Some(700));
        assert_eq!(out.speed, 700);
        assert_eq!(out.watchdog, WatchdogStatus::Fresh);
    }

    // (10) car_state contents.
    #[test]
    fn car_state_seq_increments_and_wraps() {
        let mut s = Sim::new();
        s.c.seq = u32::MAX - 1;
        let seqs: Vec<u32> = (0..4)
            .map(|_| s.step(false, GOOD_MV, None).car_state.seq)
            .collect();
        assert_eq!(seqs, [u32::MAX - 1, u32::MAX, 0, 1]);
    }

    #[test]
    fn car_state_fields_mirror_output() {
        let mut s = Sim::new();
        let out = s.step(false, None, None);
        assert_eq!(out.car_state.version, PROTOCOL_VERSION);
        assert_eq!(out.car_state.battery_mv, None);
        assert_eq!(out.car_state.sensor_count, 3);
        assert_eq!(out.car_state.state, out.state);
        let mut s = Sim::running();
        let out = s.step(false, GOOD_MV, Some(640));
        assert_eq!(out.car_state.battery_mv, Some(3900));
        assert_eq!(out.car_state.speed, 640);
        assert_eq!(out.car_state.state, RunState::Running);
    }

    // (11) Calibration only while IDLE.
    #[test]
    fn calibration_only_observed_while_idle() {
        let mut s = Sim::new();
        s.sensors = [0, 0, 0];
        s.step(false, GOOD_MV, None);
        s.sensors = [1000, 1000, 1000];
        s.step(false, GOOD_MV, None);
        let before = *s.c.calibration();
        assert!(before.is_valid());

        s.press(GOOD_MV, None);
        assert_eq!(s.c.state(), RunState::Running);
        s.sensors = [4000, 4000, 4000];
        s.step(false, GOOD_MV, Some(100));
        assert_eq!(*s.c.calibration(), before);
    }

    #[test]
    fn line_position_follows_calibrated_sensors() {
        let mut s = Sim::new();
        s.sensors = [0, 0, 0];
        s.step(false, GOOD_MV, None);
        s.sensors = [1000, 1000, 1000];
        s.step(false, GOOD_MV, None);

        s.sensors = [1000, 0, 0];
        let left = s.step(false, GOOD_MV, None).car_state.line_position;
        assert!(left.is_some_and(|p| p < 0), "left line gives {left:?}");
        s.sensors = [0, 1000, 0];
        assert_eq!(
            s.step(false, GOOD_MV, None).car_state.line_position,
            Some(0)
        );
        s.sensors = [0, 0, 0];
        assert_eq!(s.step(false, GOOD_MV, None).car_state.line_position, None);
    }

    // (12) Config.
    #[test]
    fn config_defaults_match_documented_constants() {
        let cfg = ControllerConfig::new(1023, 3);
        assert_eq!(cfg.duty_max, 1023);
        assert_eq!(cfg.sensor_count, 3);
        assert_eq!(cfg.hold_cycles, HOLD_CYCLES);
        assert_eq!(cfg.ramp_cycles, RAMP_CYCLES);
        assert_eq!(cfg.debounce_ms, DEBOUNCE_MS);
        assert_eq!(cfg.brownout_mv, BROWNOUT_MV);
        assert_eq!(cfg.obstacle_stop_mm, OBSTACLE_STOP_MM);
        assert_eq!(cfg.throttle, ThrottleConfig::new());
        assert_eq!(cfg.throttle.accel_per_cycle, ACCEL_PER_CYCLE);
        assert_eq!(cfg.throttle.min_duty_permille, MIN_DUTY_PERMILLE);
    }

    #[test]
    fn custom_hold_and_ramp_are_honoured() {
        let mut cfg = test_cfg(DUTY_MAX, 3);
        cfg.hold_cycles = 2;
        cfg.ramp_cycles = 2;
        let mut s = Sim::with(cfg);
        s.press(GOOD_MV, None);
        s.step(false, GOOD_MV, Some(1000));
        assert_eq!(s.step(false, GOOD_MV, None).duty, 1000);
        assert_eq!(s.step(false, GOOD_MV, None).duty, 1000);
        assert_eq!(s.step(false, GOOD_MV, None).duty, 500);
        let out = s.step(false, GOOD_MV, None);
        assert_eq!((out.duty, out.state), (0, RunState::Stopped));
    }

    #[test]
    fn custom_brownout_threshold_is_honoured() {
        let mut cfg = test_cfg(DUTY_MAX, 3);
        cfg.brownout_mv = 3000;
        let mut s = Sim::with(cfg);
        s.press(Some(3100), None);
        let out = s.step(false, Some(3100), Some(500));
        assert_eq!(out.duty, 500);
        let out = s.step(false, Some(2999), Some(500));
        assert_eq!(out.stop_reason, Some(StopReason::Brownout));
    }

    #[test]
    fn custom_debounce_is_honoured() {
        let mut cfg = test_cfg(DUTY_MAX, 3);
        cfg.debounce_ms = 100; // two control periods
        let mut s = Sim::with(cfg);
        for _ in 0..3 {
            s.step(false, GOOD_MV, None); // settle released (t = 0, 50, 100)
        }
        assert_eq!(s.step(true, GOOD_MV, None).event, None); // low since t=150
        assert_eq!(s.step(true, GOOD_MV, None).event, None); // 50 ms < 100
        assert_eq!(s.step(true, GOOD_MV, None).event, None); // pressed at t=250
        assert_eq!(s.step(false, GOOD_MV, None).event, None); // high since t=300
        assert_eq!(s.step(false, GOOD_MV, None).event, None); // 50 ms < 100
        assert_eq!(s.step(false, GOOD_MV, None).event, Some(InputEvent::Start));
    }

    // (13) Throttle shaping (default config: accel 100/cycle, min duty 0).

    /// Sim with the real default throttle, started (RUNNING, applied 0).
    fn shaped_running() -> Sim {
        let mut s = Sim::with(ControllerConfig::new(DUTY_MAX, 3));
        let out = s.press(GOOD_MV, None);
        assert_eq!(out.state, RunState::Running);
        assert_eq!((out.speed, out.duty), (0, 0));
        s
    }

    #[test]
    fn throttle_ramps_0_to_1000_over_10_cycles() {
        let mut s = shaped_running();
        for k in 1..=10u16 {
            let out = s.step(false, GOOD_MV, Some(1000));
            assert_eq!(out.speed, 100 * k, "cycle {k}");
            assert_eq!(out.car_state.speed, out.speed);
            assert_eq!(out.duty, 100 * k);
            assert_eq!(out.watchdog, WatchdogStatus::Fresh);
        }
        let out = s.step(false, GOOD_MV, Some(1000));
        assert_eq!((out.speed, out.duty), (1000, 1000));
    }

    #[test]
    fn throttle_decelerates_at_once() {
        let mut s = shaped_running();
        for _ in 0..10 {
            s.step(false, GOOD_MV, Some(1000));
        }
        assert_eq!(s.step(false, GOOD_MV, Some(200)).speed, 200);
        assert_eq!(s.step(false, GOOD_MV, Some(0)).speed, 0);
        assert_eq!(s.step(false, GOOD_MV, Some(1000)).speed, 100);
    }

    #[test]
    fn button_stop_mid_ramp_cuts_in_the_same_step() {
        let mut s = shaped_running();
        for _ in 0..4 {
            s.step(false, GOOD_MV, Some(1000));
        }
        let out = s.step(true, GOOD_MV, Some(1000));
        assert_eq!(out.event, Some(InputEvent::Stop));
        assert_eq!((out.state, out.speed, out.duty), (RunState::Stopped, 0, 0));
        assert_eq!(out.car_state.speed, 0);
    }

    #[test]
    fn agent_stop_mid_ramp_cuts_in_the_same_step() {
        let mut s = shaped_running();
        for _ in 0..3 {
            s.step(false, GOOD_MV, Some(1000));
        }
        let seq = s.last_car_seq;
        let out = s.step_cmd(false, GOOD_MV, stop_cmd(seq));
        assert_eq!(out.stop_reason, Some(StopReason::AgentStop));
        assert_eq!((out.speed, out.duty), (0, 0));
    }

    #[test]
    fn brownout_mid_ramp_cuts_at_once() {
        let mut s = shaped_running();
        for _ in 0..2 {
            s.step(false, GOOD_MV, Some(1000));
        }
        let out = s.step(false, Some(BROWNOUT_MV - 1), Some(1000));
        assert_eq!(out.stop_reason, Some(StopReason::Brownout));
        assert_eq!((out.speed, out.duty), (0, 0));
    }

    #[test]
    fn watchdog_hold_keeps_the_shaped_speed() {
        let mut s = shaped_running();
        for _ in 0..3 {
            s.step(false, GOOD_MV, Some(1000));
        }
        // Agent silent at applied 300 (commanded 1000): no further rise.
        for i in 1..=HOLD_CYCLES {
            let out = s.step(false, GOOD_MV, None);
            assert_eq!(out.watchdog, WatchdogStatus::Holding { missed: i });
            assert_eq!(out.speed, 300, "hold cycle {i}");
        }
        // Watchdog ramp from 1000: 900, 800, ... 100. Applied = min(ramp, 300).
        let mut got = Vec::new();
        for _ in 1..RAMP_CYCLES {
            got.push(s.step(false, GOOD_MV, None).speed);
        }
        assert_eq!(got, [300, 300, 300, 300, 300, 300, 300, 200, 100]);
        let out = s.step(false, GOOD_MV, None);
        assert_eq!((out.state, out.speed, out.duty), (RunState::Stopped, 0, 0));
        assert_eq!(out.stop_reason, Some(StopReason::AgentTimeout));
    }

    #[test]
    fn watchdog_ramp_down_is_not_slowed_by_the_throttle() {
        let silent_run = |cfg: ControllerConfig| {
            let mut s = Sim::with(cfg);
            s.press(GOOD_MV, None);
            for _ in 0..10 {
                s.step(false, GOOD_MV, Some(1000));
            }
            assert_eq!(s.step(false, GOOD_MV, Some(1000)).speed, 1000);
            (0..(HOLD_CYCLES + RAMP_CYCLES))
                .map(|_| {
                    let out = s.step(false, GOOD_MV, None);
                    (out.speed, out.duty, out.state)
                })
                .collect::<Vec<_>>()
        };
        let shaped = silent_run(ControllerConfig::new(DUTY_MAX, 3));
        let plain = silent_run(test_cfg(DUTY_MAX, 3));
        assert_eq!(shaped, plain);
        assert_eq!(shaped.last(), Some(&(0, 0, RunState::Stopped)));
    }

    #[test]
    fn next_start_after_any_cut_ramps_from_zero() {
        type Cut = fn(&mut Sim) -> ControlOutput;
        let cuts: [(Cut, StopReason); 4] = [
            (|s| s.step(true, GOOD_MV, Some(1000)), StopReason::Button),
            (
                |s| {
                    let seq = s.last_car_seq;
                    s.step_cmd(false, GOOD_MV, stop_cmd(seq))
                },
                StopReason::AgentStop,
            ),
            (
                |s| s.step(false, Some(BROWNOUT_MV - 1), Some(1000)),
                StopReason::Brownout,
            ),
            (
                |s| {
                    let mut out = s.step(false, GOOD_MV, None);
                    while out.state == RunState::Running {
                        out = s.step(false, GOOD_MV, None);
                    }
                    out
                },
                StopReason::AgentTimeout,
            ),
        ];
        for (cut, reason) in cuts {
            let mut s = shaped_running();
            for _ in 0..10 {
                s.step(false, GOOD_MV, Some(1000));
            }
            s.release(GOOD_MV, Some(1000));
            let out = cut(&mut s);
            assert_eq!(out.stop_reason, Some(reason));
            assert_eq!((out.speed, out.duty), (0, 0), "{reason:?}");
            // The cut cycle itself must reset the shaper: the START cycle
            // below would hide a missing reset (watchdog speed is 0 there).
            assert_eq!(s.c.throttle.applied(), 0, "{reason:?}: shaper reset");
            let out = s.press(GOOD_MV, Some(1000));
            assert_eq!(out.state, RunState::Running, "{reason:?}");
            assert_eq!(out.speed, 0, "{reason:?}: START cycle applies 0");
            assert_eq!(s.step(false, GOOD_MV, Some(1000)).speed, 100, "{reason:?}");
            assert_eq!(s.step(false, GOOD_MV, Some(1000)).speed, 200, "{reason:?}");
        }
    }

    #[test]
    fn refused_start_keeps_the_motor_off() {
        let mut s = Sim::with(ControllerConfig::new(DUTY_MAX, 3));
        let out = s.press(Some(BROWNOUT_MV - 1), Some(1000));
        assert_eq!(out.refused, Some(RefusalReason::BatteryLow));
        assert_eq!((out.state, out.speed, out.duty), (RunState::Idle, 0, 0));
    }

    #[test]
    fn min_duty_maps_speed_1_to_min_and_0_to_zero() {
        let mut cfg = test_cfg(1023, 3);
        cfg.throttle.min_duty_permille = 200;
        let mut s = Sim::with(cfg);
        assert_eq!(s.step(false, GOOD_MV, None).duty, 0, "IDLE");
        s.press(GOOD_MV, None);
        assert_eq!(s.step(false, GOOD_MV, Some(0)).duty, 0);
        let out = s.step(false, GOOD_MV, Some(1));
        assert_eq!((out.speed, out.duty), (1, 204));
        let out = s.step(false, GOOD_MV, Some(1000));
        assert_eq!((out.speed, out.duty), (1000, 1023));
        let out = s.step(true, GOOD_MV, Some(1000));
        assert_eq!((out.state, out.duty), (RunState::Stopped, 0));
    }
}
