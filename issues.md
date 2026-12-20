# Open Issues

## Watchdog: hold last valid command, no hard cut

**Status:** RESOLVED (implemented in `crates/core/src/watchdog.rs`; precedence in `crates/core/src/control.rs`)
**Priority:** high

**Resolution:** `HOLD_CYCLES = 6` (300 ms at 20 Hz), then a linear ramp over `RAMP_CYCLES = 10` (500 ms), then STOPPED (`AgentTimeout`). Physical STOP and brownout cut with no ramp (STOP is detected on the first LOW sample, 0-50 ms after the press: see "STOP button latency" below). After expiry a physical START is required.

Original problem (historical, kept for context). Docs disagreed on failure behavior:

- SOFTWARE.md: hold last known-safe command for bounded cycles, then stop.
- HARDWARE.md / README: hard motor cut if agent unreachable.

Hard cut is unsafe mid-corner or mid-pack. Adopt SOFTWARE.md behavior:

1. On API timeout, hold last valid speed for N cycles (tune, e.g. 5-10 at 20 Hz).
2. Ramp duty to zero gradually, not instant.
3. Brownout path stays immediate (separate, correct).
4. Physical START/STOP always overrides with instant cut.

**Files updated:** HARDWARE.md Layer 4, README safety bullet and SOFTWARE.md safety section now describe the hold-then-ramp behavior.

**Decided:** hold count 6, linear ramp over 10 cycles (both configurable through `ControllerConfig`).

**Still open:** tune the values on the track after latency measurement (ROADMAP Milestone 4); faster ramp in multi-car racing.

## STOP button latency: short presses could be missed

**Status:** RESOLVED (STOP fast path in `crates/core/src/input_map.rs`, `InputMapper::update`; judged against the state at the start of the cycle in `crates/core/src/control.rs`)
**Priority:** high (safety)

Problem: the button is sampled once per 50 ms control cycle and the debouncer (`DEBOUNCE_MS = 30`) can only confirm a level at the next sample, so a debounced press needed two consecutive LOW samples (about a 100 ms hold). A quick tap on STOP could leave the car running.

Resolution (option 2 of the original proposal): while RUNNING, the first LOW sample after a debounced release is a STOP, with no debounce wait. Extra STOPs are harmless, so STOP needs no bounce rejection. START stays debounced (two LOW samples, hold about 100 ms). A button still held from the START press does not trigger the fast path: a debounced release must be seen first. A press that lands in the same cycle as a brownout stop is treated as a STOP, so it cannot become a START when the battery recovers.

Trade-off: a single noisy LOW sample on GPIO13 now stops the car (fail-safe). The bench test must confirm that motor PWM noise does not cause false stops with only the internal pull-up; if it does, add an external pull-up (for example 4.7 kOhm) and a small capacitor to GND.

Residual: a tap shorter than one control period (50 ms) that falls between two samples is still not seen. Sampling the button faster than the loop (option 1) would close that gap; not needed for v0.

## IR calibration is never reset

**Status:** RESOLVED (long press, `LONG_PRESS_MS = 2000`, in `crates/core/src/input_map.rs`; handled in `crates/core/src/control.rs`; START moved to the release of a short press so a long press can be told apart)
**Priority:** medium

**Resolution:** holding the button 2 s while not RUNNING emits `CalibrationReset`: the controller forgets min/max and returns to IDLE, where the calibration is learned again. Rejecting single-sample outliers is still an option once the real IR array is on the bench.

**Original problem:**

`Calibration` (`crates/core/src/line.rs`) records min/max only while IDLE and only widens. The car enters IDLE only at boot, so a reading spike (reflection, the car held off the track) skews min/max for the whole session until a reboot, and `line_position` may stay `None`.

**Options:** reset on a long button press while not RUNNING; or recalibrate while STOPPED; or reject single-sample outliers. Pick one after the bench test of the IR array.

## Minimum motor duty not calibrated

**Status:** OPEN (needs the real motor on the bench)
**Priority:** medium

A DC motor does not turn below some duty: with a plain linear mapping, low agent speeds produce a duty that only heats the motor and the car does not move. `ThrottleConfig::min_duty_permille` (`crates/core/src/throttle.rs`, mapping in `motor::speed_to_duty_min`) maps speeds 1..=1000 onto `min_duty..=duty_max`, but its default is `MIN_DUTY_PERMILLE = 0` (no change in behaviour) because the value depends on the motor, the gearing, the battery and the load.

**To do:** with the motor wired and the wheels on the track (loaded, not spinning in the air), raise the duty from 0 until the car starts moving reliably from standstill, repeat a few times, add a small margin, and set `min_duty_permille` to that duty in permille of `duty_max`. Also check that the acceleration limit (`accel_per_cycle = 100`) gives a launch without wheel slip and without a brownout dip.

## Ultrasonic: obstacle threshold, trigger level and mounting untested

**Status:** OPEN (needs the HC-SR04 wired and the car on the track)
**Priority:** high (safety)

The obstacle guard is code-complete and host-tested, but three values are guesses:

- `OBSTACLE_STOP_MM = 250` (`crates/core/src/control.rs`). It must exceed the distance the car travels after the motor is cut (coast plus any wheel slip) at the top speed the agent uses. Measure the coast distance on the track at a few speeds, then set the threshold with a margin.
- The trigger is driven at 3.3 V, the module is specified for 5 V logic. If `hw_ultrasonic` shows no echo at all with the module powered and an obstacle in range, add a level shifter (for example an NPN transistor with a pull-up on the trigger line) before debugging anything else.
- The sensor reads from its face, so a recessed mount adds the recess depth to every real distance. Check the mount against HARDWARE.md, Layer 5.

Also open: the cone is about +/-15 degrees, so a steep side-on approach to a wall may read no obstacle. Decide later whether a second sensor or the agent covers it.

**To do:** wire the module, run `hw_ultrasonic`, set `ULTRASONIC_FITTED = true`, measure the coast distance, tune `OBSTACLE_STOP_MM`.
