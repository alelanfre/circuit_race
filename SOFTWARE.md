# Software Architecture (Rust)

The ESP32-S3 firmware is bare-metal Rust: `esp-hal` 1.2, `no_std`, no ESP-IDF, no `std`. Target `xtensa-esp32s3-none-elf`; logs go through `esp-println` on UART0 (CP210x). The controller is an executor, not a thinker: driving decisions come from the remote Decision API. All control logic lives in a host-testable `no_std` crate.

See [pins.md](pins.md) for the pin map and [CONTRIBUTING.md](CONTRIBUTING.md) for build and flash steps.

## Module layout

```
crates/core/src/          (circuit-race-core, no_std, zero heap)
  traits.rs       Hardware abstraction: Clock, MotorOutput, InputPin, LineSensor, BatteryMonitor
  input_map.rs    Pin-to-ground -> debounced START/STOP events (30 ms, active low)
  state.rs        State machine IDLE -> RUNNING -> STOPPED, with stop reasons
  watchdog.rs     Hold-then-ramp speed watchdog (HOLD_CYCLES, RAMP_CYCLES)
  line.rs         Calibration + weighted-average line position (None when lost)
  motor.rs        Speed 0..=1000 -> PWM duty, clamped, forward-only (plain and with minimum duty)
  throttle.rs     Throttle shaping: acceleration limit, minimum effective duty
  protocol.rs     CarState / Command JSON types (serde, PROTOCOL_VERSION 3)
  http.rs         HTTP/1.1 framing of POST /v1/decide for the WiFi agent (no heap)
  control.rs      Controller::step: the main loop body minus hardware
  battery.rs      Battery mV from the calibrated sense-pin mV (x2 divider, plausibility bounds)
  font.rs         Hand-made 5x7 ASCII font (0x20..=0x7E) for the OLED
  display.rs      1024-byte OLED frame buffer, text rows, status page (render_status)
  start_refusal.rs RefusalReason: why a START press was refused (log text)
firmware/src/             (not in the workspace)
  main.rs         Init, 20 Hz loop, ~1 Hz status log
  pins.rs         Single source of pin constants
  hal_adapters.rs Core traits on esp-hal LEDC PWM / GPIO / ADC1 (AnalogInputs: IR + battery)
  oled.rs         SSD1306 on I2C0, one page per cycle (feature oled)
  agent_client.rs AgentClient trait + LocalStubAgent (+ SerialAgent, feature serial-agent)
  wifi_agent.rs   WifiAgent: WiFi + embassy-net + HTTP on core 1 (feature wifi-agent)
decision-api/src/         (axum server)
  main.rs         Bind from DECISION_API_ADDR, RUST_LOG, optional DECISION_API_TOKEN
  lib.rs          Router: GET /health, POST /v1/decide (optional Bearer token check)
  policy.rs       Rule-based policy
  strategist.rs   Optional LLM strategist (OpenRouter), retunes policy params
  telemetry.rs    In-memory telemetry aggregates for the strategist
  session_log.rs  Opt-in JSON Lines session log + offline replay summary
  bin/session-replay.rs  Replay summary CLI for session logs
tools/serial-bridge/  USB serial <-> Decision API relay for bench runs
```

## Main loop

Runs at 20 Hz (`CONTROL_PERIOD_MS = 50`):

1. Read button, IR sensors, battery (not fitted yet, reads as unknown; see "Battery sense") and the ultrasonic distance (see "Ultrasonic").
2. `Controller::step(inputs)`, where inputs include the command received since the last cycle.
3. `motor.set_duty(out.duty)`. `out.duty` comes from the shaped speed (see "Throttle shaping"), not straight from the agent command.
4. `agent.send(&out.car_state)` queues the snapshot; the next cycle starts with `agent.poll()`, which returns the newest reply received (non-blocking).
5. Log status about once per second (every 20 cycles; every 100 cycles = 5 s with `wifi-agent`).
6. With feature `oled`: push one 128-byte page to the status display (see "Status display").

The firmware boots in IDLE with motor duty 0.

## Step precedence

Highest first:

1. Brownout: only while RUNNING, battery below `BROWNOUT_MV` (3300 mV). Immediate cut, STOPPED.
2. Obstacle: only while RUNNING, ultrasonic distance below `OBSTACLE_STOP_MM` (250 mm). Immediate cut, STOPPED with reason `obstacle`; a missing reading never cuts.
3. Physical button: while RUNNING the first LOW sample is a STOP (see "State machine and button") and the motor is cut in that same cycle, with no ramp; START re-arms the watchdog and sets the sequence session floor. A START is refused while a measured battery is below `BROWNOUT_MV`, while an obstacle is closer than `OBSTACLE_STOP_MM`, and while the IR calibration is not valid yet (sweep the sensors over line and background first). The reason is reported in `ControlOutput::refused` and logged on the serial port as `START refused: <reason>` once per debounced press.
4. Agent STOP flag: STOPPED (reason `AgentStop`).
5. Watchdog expiry: STOPPED (reason `AgentTimeout`); needs a physical START.
6. Agent speed.

After these steps the watchdog's speed goes through throttle shaping (see "Throttle shaping"). Shaping never overrides the precedence above: any cut (states other than RUNNING after the steps) resets the shaper to 0 in the same cycle.

Sequence rules (`crates/core/src/control.rs`):

- `Command.seq` MUST echo the `CarState.seq` it answers. `CarState.seq` increases by one every cycle (wrapping). An agent that uses its own counter is ignored and the car stops with `AgentTimeout` after about 800 ms.
- START sets a session floor (`start_seq` = the car seq of the START cycle). Replies to snapshots from before START are dropped entirely, both speed and STOP flag, so a late reply cannot drive or stop the car right after a restart. Replies whose seq is ahead of the last snapshot actually sent are dropped too (counted as missed), so a corrupted seq cannot starve later genuine replies.
- A speed is used only if its `seq` is strictly newer than the last accepted one; a duplicate or older reply counts as a missed cycle for the watchdog.
- A STOP flag from the current session is honored even if its `seq` is a duplicate or out of order.
- "Newer" uses serial-number arithmetic: the distance `seq - last` modulo 2^32 must be in `1..=2^31-1` (`SEQ_HALF_RANGE = u32::MAX / 2`), so it keeps working when `seq` wraps around.

## Battery sense

The 1S LiPo logic battery goes to GPIO7 (ADC1_CH6) through a 2:1 divider (two equal resistors). `hal_adapters::AnalogInputs` owns the single ADC1 driver and reads both the three IR pins (raw counts, no calibration) and, when fitted, GPIO7. GPIO7 uses 11 dB attenuation and esp-hal's curve calibration (`AdcCalCurve`: eFuse line fit plus Espressif's error polynomial), so `read_blocking` returns the pin voltage in mV. `read_mv` takes `BATTERY_SAMPLES = 3` conversions back to back and `circuit_race_core::battery::battery_mv_from_pin_samples` uses their median, so one noisy, near-0 or wrapped conversion cannot fake (or hide) a brownout; the brownout stop itself stays immediate. `battery_mv_from_pin_mv` then multiplies by `DIVIDER_RATIO = 2` (saturating) and returns `None` outside `MIN_PLAUSIBLE_MV..=MAX_PLAUSIBLE_MV` (2500..=4500 mV): an open divider (near 0 mV) or a calibration underflow (wraps to ~65535) reads as unknown, never as a fake brownout. A real but sagging cell (2500-3299 mV) is reported and stops the car through `BROWNOUT_MV`.

Status today: not fitted (`pins::BATTERY_SENSE_FITTED = false`). `main.rs` then passes `None` to `AnalogInputs::new`, GPIO7 is never configured, `read_mv()` returns `None`, and the brownout path cannot trigger. The fitted branch is still type-checked in every build (a plain `if` on the constant). To enable it after soldering the divider: set the constant to `true`, rebuild, and compare the `battery_mv` the car reports with a multimeter.

ADC note: esp-hal writes the calibration init code before each conversion when it changes between pins. With the battery fitted, the IR reads (init code 0) and the battery read (eFuse code) alternate, costing two short regi2c writes per cycle; `AnalogInputs::new` does one warm-up read so every cycle, the first included, sees the same sequence.

## Ultrasonic

HC-SR04 front sensor for wall detection (the Christmas-crash problem). Trigger on GPIO14, echo on GPIO15 through a 1k/2k divider. Wiring and mounting: HARDWARE.md, Layer 5.

- Core (`crates/core/src/ultrasonic.rs`, host-tested): `distance_mm_from_echo_us` turns the echo high time into millimetres with integer math (343 m/s, round trip, so 0.1715 mm/us). Readings outside `MIN_RANGE_MM..=MAX_RANGE_MM` (20..=2000 mm) are `None`.
- Firmware (`hal_adapters::Ultrasonic`, implements `traits::DistanceSensor`): one blocking reading per cycle. 10 us trigger, then the echo must rise within 1 ms and fall within `ECHO_TIMEOUT_US` (12 ms). Worst case about 13 ms, inside the 50 ms cycle. The range is capped at 2 m on purpose: a 4 m echo waits up to 23 ms per cycle, which would eat the cycle budget.
- Controller: `ControlInputs::distance_mm` goes into `CarState::distance_mm` (protocol v3). While RUNNING a reading below `OBSTACLE_STOP_MM` (250 mm) cuts the motor in the same cycle, with no ramp. START is refused (`ObstacleAhead`) while the reading is that close, so a press cannot drive the car into the wall. There is no filter: a single false close echo stops the car. That is deliberate (fail-safe, same trade-off as the STOP fast path).
- Agent: the snapshot carries the distance. The rule-based policy does not use it yet.
- Not fitted: `pins::ULTRASONIC_FITTED = false` by default. Then GPIO14/15 are never configured, every reading is `None` and the obstacle path cannot trigger, so a floating echo pin cannot stop the car. Set it to `true` after the wiring check.
- Trigger level: the module is specified for 5 V logic, the ESP32-S3 drives 3.3 V. Many modules still trigger; if the bench shows no echo at all, check this first (level shifter, see issues.md).
- Bench: `hw_ultrasonic` checks the timing of a blocking reading and prints the distances for 10 s. It passes only with at least one reading in range, otherwise SKIP.

## Status display

Optional SSD1306 128x64 OLED on I2C0 (SDA GPIO8, SCL GPIO9, 400 kHz, address 0x3C), behind the Cargo feature `oled` (off by default; combines with the default build, `serial-agent` and `wifi-agent`). Dependencies: `ssd1306` 0.10.0 without its `graphics` feature, `display-interface` / `display-interface-i2c` 0.5.0. No embedded-graphics: the font (`crates/core/src/font.rs`, hand-made 5x7) and the 1024-byte frame (`crates/core/src/display.rs`) are our own and host-tested.

- Boot: the panel is initialised once, before the TIMG0 watchdog is armed. If it does not answer, the log shows `oled: not found (...)` once and the loop runs without it.
- Every 10 cycles (500 ms) the status text is rendered into the RAM frame (no I2C).
- Every cycle exactly one 128-byte page is sent (page start, column 0, 8 writes of 16 data bytes): ~3.5 ms on the bus, a full screen every 8 cycles (400 ms).
- Each I2C write has a 5 ms software timeout. The first bus error at run time logs `oled: lost (...)` and disables the display for the rest of the session.

See [DISPLAY.md](DISPLAY.md) for the page layout.

## Line sensing

While IDLE the controller records min/max per sensor (calibration). Calibration only widens; to start over, hold the button 2 s while the car is not running (calibration reset, see "State machine and button" below), then sweep the bumper over line and background again before the next START. Use the same reset if a reading spike skewed the calibration (see issues.md). A sensor whose span is below `MIN_CALIBRATION_SPAN` (1000 raw counts, ~25 % of full scale) reads as 0; the value sits well above what a floating, disconnected ADC pin produces on its own (~700 counts measured on the bench), so a loose sensor wire cannot pass the START gate. Until every sensor is calibrated the car reports no sensor data and `line_position: null`. Normalized values are 0..=1000; the line position is a weighted average from -1000 (left) to 1000 (right), and `None` when every sensor is below `LINE_DETECT_THRESHOLD` (300). The core expects the raw value to rise over the line; `IR_INVERT_RAW` in `firmware/src/hal_adapters.rs` flips it if the sensor module works the other way (unverified until the bench test).

## State machine and button

IDLE -> RUNNING -> STOPPED, and STOPPED -> IDLE on a calibration reset. START works from IDLE or STOPPED; STOP from IDLE or RUNNING. One button: a press while running is STOP; otherwise a short press is START (on release) and a long press (`LONG_PRESS_MS = 2000`) is a calibration reset.

Button timing (real behavior): the firmware samples the button once per control cycle (20 Hz, every 50 ms).

- STOP (while RUNNING): fast path, no debounce. The first LOW sample after a debounced release stops the car in that same cycle, so STOP takes effect 0-50 ms after the press. A press that lands in the brownout cycle is still a STOP (it never turns into a START). The release of a STOP press, however long it was held, does nothing. Trade-off: one noisy LOW sample stops the car (fail-safe); check for false stops on the bench. **Hold the button for more than 50 ms (until the car stops):** a tap shorter than the 50 ms sample period can fall entirely between two samples and be missed. Latching such a tap would need a GPIO interrupt; that is future hardware work, not implemented.
- START (IDLE or STOPPED): short press, fired on the debounced release (`DEBOUNCE_MS = 30`). A level is accepted only when it is unchanged after 30 ms, which can be confirmed only at the next sample, so the press needs LOW on two consecutive samples (about 100 ms) and START comes 50-100 ms after the release.
- Calibration reset (IDLE or STOPPED): hold the button 2 s. The car forgets the IR min/max, goes to IDLE (stop reason cleared) and learns the calibration again; the release then does nothing. Sweep the sensors before the next START.

History: [issues.md](issues.md) ("STOP button latency").

At boot the button is treated as already pressed, so a held or shorted button never starts the car; a release must be seen first.

## Safety: watchdog

On a missed or late agent command:

1. Hold the last valid speed for `HOLD_CYCLES = 6` cycles (300 ms at 20 Hz).
2. Ramp linearly to zero over `RAMP_CYCLES = 10` cycles (500 ms).
3. Then the watchdog is Expired and the car goes to STOPPED (`AgentTimeout`) until a physical START.

Physical STOP and brownout cut the motor with no ramp, in the cycle where they are detected (a STOP press is detected on the first LOW sample, 0-50 ms, see above). Rationale and history: [issues.md](issues.md).

## Throttle shaping

`crates/core/src/throttle.rs`, settings in `ControllerConfig::throttle` (`ThrottleConfig`), applied in `Controller::step` after the watchdog. The firmware prints both values once at boot (`throttle: accel=... min_duty=...`).

- Acceleration limit `accel_per_cycle`, default `ACCEL_PER_CYCLE = 100` speed units per cycle: 0 to 1000 in 10 cycles (0.5 s at 20 Hz). It limits the motor inrush current (which sags the battery) and wheel slip on launch. `0` means no limit.
- The applied speed rises only on a cycle with a fresh accepted agent command. While the agent is silent (watchdog holding or ramping) it can only hold or drop: the car never keeps accelerating on a stale command, and the watchdog ramp-down is never slowed (the applied speed is always at or below the watchdog's speed). A single lost reply therefore pauses the ramp-up for one cycle.
- Deceleration is immediate: the applied speed drops to the target at once.
- Every cut (physical STOP, agent STOP, brownout, watchdog expiry, refused START, any state other than RUNNING) resets the shaper: applied speed and duty are 0 in the same cycle, and the next START ramps from 0.
- Minimum effective duty `min_duty_permille`, default `MIN_DUTY_PERMILLE = 0`: speeds 1..=1000 map linearly onto `min_duty..=duty_max` with `min_duty = duty_max * min_duty_permille / 1000`; speed 0 is always duty 0 (`motor::speed_to_duty_min`). With 0 the mapping is the plain `speed_to_duty`. **Not calibrated yet:** measure on the bench, with the real motor under load, the lowest duty at which the wheels turn reliably, then set it (see [issues.md](issues.md), "Minimum motor duty not calibrated").

`ControlOutput::speed` and `CarState.speed` report the shaped (applied) speed, so they lag the commanded speed while accelerating.

## Safety: hardware watchdog and panic

The software watchdog above only works while the main loop runs. Two firmware mechanisms cover a hung or crashed loop (`firmware/src/main.rs`):

- Hardware watchdog: the TIMG0 main watchdog (MWDT) is armed right before the control loop with `HW_WATCHDOG_TIMEOUT_MS = 200` (4 control periods) and fed once per finished cycle. If the loop stalls for more than 200 ms, stage 0 resets the whole chip. A loop that is merely slow (each cycle overruns its 50 ms slot but still feeds the watchdog) is caught separately: after `MAX_CONSECUTIVE_OVERRUNS = 3` overruns in a row the firmware cuts the duty and deliberately stops feeding the hardware watchdog, so the chip resets into IDLE. One or two overruns (a status line on UART0, a WiFi interrupt burst) do not reset anything.
- Panic: `esp-backtrace` prints the panic message and backtrace on UART0, then `custom_halt` (`hal_adapters::motor_off_and_reset`) takes GPIO11/GPIO12 back as plain outputs driven low (motor off), waits `PANIC_FLUSH_MS` (50 ms) so the end of the panic text leaves the UART FIFO, and calls `esp_hal::system::software_reset()`. Without the wait the bench showed the message cut off.

After either reset, GPIO11/GPIO12 return to inputs and the DRV8833 internal pull-downs keep the motor off; the firmware boots again in IDLE with duty 0 and needs a physical START. Init failures before the watchdog is armed park in `halt()` with the motor never enabled (no reset loop).

Both resets were verified on the bench with the self-tests below (`hw_watchdog`: reset 335 ms after the last feed, boot time included; `hw_panic`: software reset after a deliberate panic).

## Protocol

JSON, integers only, `PROTOCOL_VERSION = 3` (the API rejects any other version with `400`). Encoded with `serde-json-core` on the device and `serde_json` on the host. Line lost is `line_position: null`. Command flags: bit `STOP = 1`. The v0 policy answers speed 0 while the line is lost and adds the STOP flag only after `LOST_LINE_STOP_AFTER` (3) consecutive RUNNING snapshots without it, so a gap or one noisy read does not end the run. The API keeps one count per `car_id` (without `DECISION_API_TOKEN` any device on the LAN can send snapshots with another car's id; the optional token is one shared secret, not a per-car identity): only snapshots with a newer `seq` count, so retries and late snapshots are ignored, and a non-RUNNING snapshot resets the count. An older non-RUNNING snapshot is taken as a reboot (count and `seq` baseline reset) if its `uptime_ms` is at least 1 s behind the last accepted one, if it arrives at least 1 s after the last accepted one, or if its `seq` is below 100 while the last one was at least 100 higher and at least 200 ms have passed since the last accepted snapshot. Up to 64 cars are tracked; a new one evicts an entry with no count in progress or not updated for 1 s, and if none can be evicted (all cars racing) it is served fail-safe: STOP on its first RUNNING snapshot without the line. Fields out of range (`sensor_count` > 5, `line_position` outside -1000..=1000, `speed` > 1000) get `422`.

CarState (device to agent):

```json
{"version":3,"car_id":7,"seq":42,"uptime_ms":12345,"state":"running","stop_reason":null,"watchdog":"fresh","calibrated":true,"line_position":-250,"sensors":[0,120,900,40,0],"sensor_count":5,"speed":600,"last_cmd_seq":41,"battery_mv":3900,"distance_mm":1250}
```

Command (agent to device):

```json
{"seq":42,"speed":700,"flags":0}
```

CarState fields (v3):

| Field | Meaning |
|---|---|
| `version` | `PROTOCOL_VERSION` (3) |
| `car_id` | last 4 bytes of the chip MAC (printed at boot as `car_id xxxxxxxx`) |
| `seq` | snapshot number, wraps at `u32::MAX`; every command echoes it |
| `uptime_ms` | milliseconds since boot, wraps after ~49 days |
| `state` | `idle`, `running` or `stopped` |
| `stop_reason` | `button`, `agent_stop`, `agent_timeout`, `brownout`, `obstacle`, or `null` when not stopped |
| `watchdog` | `fresh`, `holding`, `ramping` or `expired` |
| `calibrated` | every IR sensor calibrated; while `false`, START is refused, `sensors` are 0 and `line_position` is `null`, and the policy answers 0 without STOP |
| `line_position` | -1000..=1000, `null` when the line is lost or not calibrated |
| `sensors`, `sensor_count` | normalized readings 0..=1000, left to right |
| `speed` | speed actually applied (after the watchdog and throttle shaping; lags the command while accelerating), 0..=1000 |
| `last_cmd_seq` | `seq` of the last speed command accepted since START, `null` before the first one |
| `battery_mv` | logic battery in mV, `null` when not measured |
| `distance_mm` | ultrasonic distance to the obstacle ahead in mm (20..=2000), `null` when there is no echo or the sensor is not fitted |

The firmware link to the agent is non-blocking (`AgentClient::poll` at the start of a cycle, `AgentClient::send` at the end): a slow agent shows up as missed cycles for the watchdog, never as a stalled loop.

## Agent link

The Decision API binds to `DECISION_API_ADDR` (default `127.0.0.1:8080`, loopback only). For the car to reach it over WiFi, set `DECISION_API_ADDR=0.0.0.0:8080`. Authentication is optional (`DECISION_API_TOKEN`, see "WiFi agent"); traffic is plain HTTP, so expose the API only on a trusted LAN.

USB serial bridge (bench, before WiFi): build the firmware with `cargo build --release --features serial-agent` and flash it. The car then prints `S {CarState}` on UART0 every cycle and reads `C {Command}` lines on UART0 RX (GPIO44); human logs stay on the same port. On the PC run the Decision API and `cargo run -p serial-bridge --release -- --port COM4 --api 127.0.0.1:8080` (any free port: set the same one in `DECISION_API_ADDR`). If the API runs with `DECISION_API_TOKEN` set, set the same variable in the bridge's environment: the bridge sends it as `Authorization: Bearer <token>` and never prints it (boot shows only `token=set/unset`). The bridge prints the car's log lines as `[car] ...` and every 5 s a `stats:` line (relayed, rejected, HTTP errors, superseded, stale, overlong serial lines dropped, latency). The status line's `agent_rx=ok/bad` counts the commands the car received. Bench result: 20 states/s relayed, ~1 ms mean round trip, `agent_rx` +20/s, `overruns=0`.

The bridge never relays stale work. Within one serial batch only the newest `S` line is POSTed (older ones count as superseded); one HTTP exchange has a single total deadline of 100 ms (`MAX_REPLY_AGE`, connect + write + read), the reply is capped at 4 KiB, `Content-Length` is respected exactly and chunked replies are rejected. After the exchange the port is drained once: if a newer state arrived meanwhile, or the reply is older than 100 ms, it is discarded (counted as stale) and the newer state is relayed instead. A 200 body is written to the car only if it is a valid single-line command JSON fitting the car's 80-byte input line (`LINE_MAX` in `agent_client.rs`, `C ` prefix included) and echoes the sent state's `seq`; anything else counts as rejected. On the car side, `SerialAgent` likewise accepts a speed only as a recent echo (at most `MAX_CMD_AGE` = 3 cycles behind the newest sent state; a STOP is age-exempt but must not be from the future), and a pending STOP command is never overwritten by a speed command drained in the same poll.

Default build: `LocalStubAgent` echoes the state `seq` and returns speed 300/1000 while the line is seen, so Milestones 1 and 2 run without WiFi. Like the Decision API policy it answers speed 0 while the line is lost and adds the STOP flag after 3 consecutive RUNNING snapshots without it (`STUB_LOST_LINE_STOP_AFTER`).

## WiFi agent

Feature `wifi-agent` (`cargo build --release --features wifi-agent`), mutually exclusive with `serial-agent` (a `compile_error!` stops a build with both). It links Espressif's binary-only Wi-Fi libraries through `esp-radio`; the default build contains none of them. Licensing: [LICENSE-EXCEPTION.md](LICENSE-EXCEPTION.md) (GPL section 7 permission).

Architecture (`firmware/src/wifi_agent.rs`):

- Core 0 runs the unchanged blocking 50 ms control loop. `WifiAgent::send` stores the newest `CarState` in an `embassy_sync` `Signal` (latest wins, never waits); `WifiAgent::poll` takes the newest `Command` from a second `Signal` (`try_take`). The status line's `agent_rx=ok/err` counts valid commands and failed exchanges or connects.
- Core 1 runs the `esp-radio` WiFi driver (station mode, power saving off), the `embassy-net` stack (DHCP) and an `esp-rtos` embassy executor with four tasks: link (associate, retry every 5 s after a failed connect, 1 s pause after a disconnect), net (packet pump), http, status.
- The HTTP task keeps one keep-alive TCP connection to `AGENT_API_ADDR` (Nagle off). For each new state it sends `POST /v1/decide` with `Content-Type: application/json`, `Content-Length` and, when `CAR_TOKEN` is set, `Authorization: Bearer <token>`, then reads the reply. The whole exchange must finish in 40 ms (`REPLY_TIMEOUT`, under one control period); a reply whose command does not echo the sent state's `seq` is an error (the stream is desynchronized). Then the command goes to the `Signal`, with one exception: a STOP command latches in the HTTP task and speed commands are suppressed until a non-RUNNING state (or a state `MAX_CMD_AGE` cycles newer) shows the STOP was consumed, because the latest-wins `Signal` could otherwise let the next speed overwrite a STOP the control loop has not polled yet. On any error (timeout, non-200 status such as 401, bad JSON, seq mismatch, connection closed) the socket is reset and reopened with a backoff of 10 ms doubling to 2 s (the first retry is quick so a single hiccup fits inside the watchdog's 300 ms hold; repeated failures still back off to seconds): a late reply is never read as the answer to a newer state. The failure cause (connect, timeout, HTTP status such as 401, malformed reply, ...) is logged once per change of cause, reset by the next success, so a misconfigured car does not spam the shared UART. After a reconnect only states taken from then on are sent. Framing (request builder, response parser) is `crates/core/src/http.rs`, host-tested.
- Startup, before the motor watchdog is armed: heap, then `esp_rtos::start` on core 0 with TIMG1 timer 0 and `FROM_CPU_INTR0`, then `esp_rtos::start_second_core` with `CPU_CTRL`, `FROM_CPU_INTR1` and a 16 KiB stack. Core 0 waits up to 5 s for core 1 to report ready, which it does only after the core-1 tasks are actually spawned (`wifi: radio ready on core 1 after N ms`, ~55 ms on the bench; a failed spawn reports init failure instead), then continues with the normal init. TIMG0 stays the motor watchdog.
- esp-rtos runs on both cores: its "second core only" mode does not support the WiFi driver. The control loop is therefore the esp-rtos main task of core 0, raised to the top priority (31), so it is never time-sliced and unpinned RTOS threads (the esp-radio timer thread) go to core 1. The WiFi MAC interrupt stays bound to core 0 by esp-radio, so core 0 also runs that short ISR. Bench result in scan mode: `overruns=0`.
- Logs: one link status line every 5 s (`wifi: link=up ip=... api=up ok=N err=M rtt_ms=last/max`), one line per association change, one line per change of HTTP failure cause, and one-time boot warnings for a WPA2 password under 8 characters or a `CAR_TOKEN` under 16 bytes / too long for the request buffer. UART0 is shared with the control loop, so nothing is printed per request. With `wifi-agent` the control loop's own status line is printed every 5 s instead of every 1 s (`LOG_EVERY_CYCLES` in main.rs): esp-println keeps interrupts off on the printing core for the whole line, core 0 also serves the WiFi MAC interrupt and the esp-rtos timer alarm, and a ~200-char line at 115200 baud holds them for ~18 ms. An exchange in flight at that moment can miss `REPLY_TIMEOUT` when the round trip is above ~20 ms; it is counted in `err`, the socket reconnects after the backoff, and the speed watchdog holds then ramps down the car (fail-safe).

Numbers (all in `wifi_agent.rs`): heap 100 KiB (`HEAP_RECLAIMED_BYTES` 64 KiB in bootloader-reclaimed RAM + `HEAP_DRAM_BYTES` 36 KiB, the esp-radio quick-start sizes), core-1 stack 16 KiB (`CORE1_STACK_BYTES`; the esp-radio docs warn 8 KiB is often too small), TCP buffers 1 KiB each, connect timeout 1 s, idle socket timeout 5 s. `esp-radio` is built at `opt-level = 3` (its docs require 2 or 3).

Credentials, build time only (`option_env!`, read when the firmware is compiled; an empty value counts as unset):

| Variable | Meaning |
|---|---|
| `WIFI_SSID` | network name; unset = scan-only mode (below) |
| `WIFI_PASSWORD` | WPA2 passphrase; unset = open network. Never printed |
| `AGENT_API_ADDR` | Decision API as `ip:port` (no DNS on the car) |
| `CAR_TOKEN` | optional Bearer token. Never printed (boot shows only `token=set/unset`) |

Copy `firmware/.env.example` to `firmware/.env` (untracked, `.env` is in `.gitignore`), fill it in, load it into the shell and build in the same shell:

```powershell
# PowerShell, in firmware/
Get-Content .env | Where-Object { $_ -match '^\s*[A-Z_]+=' } | ForEach-Object {
    $k, $v = $_ -split '=', 2; Set-Item "env:$($k.Trim())" $v.Trim() }
cargo build --release --features wifi-agent
```

```sh
# bash, in firmware/
set -a; . ./.env; set +a
cargo build --release --features wifi-agent
```

Cargo rebuilds when one of these variables changes. The values are stored in plain text in the firmware image: never share an ELF/BIN built with real values. Clear them (`Remove-Item env:WIFI_*,env:AGENT_API_ADDR,env:CAR_TOKEN` or a new shell) before building an image to share.

Scan-only mode: without `WIFI_SSID` the radio never connects. It scans every 10 s and prints `wifi: scan found <n> networks`, which checks the radio without credentials. The car then never receives a command, so the core watchdog keeps it stopped (a START leads to `AgentTimeout`).

Token: when the Decision API runs with `DECISION_API_TOKEN` set (not blank), `POST /v1/decide` requires `Authorization: Bearer <token>` and answers `401` otherwise, before the body is parsed; `/health` stays open. The server refuses to start with a token shorter than 16 bytes, so a guessable secret is never silently in force. The comparison is constant-time and the token is never logged (the server logs only "car token check enabled/disabled" and a rate-limited warning, at most once per minute, when a request is rejected). Set the same value as `CAR_TOKEN` in the firmware. It is one shared secret for all cars, not a per-car identity, and plain HTTP means it does not authenticate the API to the car: the token protects against other devices on a trusted LAN, not against someone sniffing the WiFi traffic or impersonating the API on that LAN.

Failure behaviour: WiFi down, no DHCP lease, API unreachable, timeouts, 401 or bad replies all mean no command for that cycle. The core watchdog then holds the last speed for 300 ms, ramps to zero in 500 ms and stops the car (`AgentTimeout`); a physical START is needed after the link comes back. The control loop never waits on the network. If the radio does not come up at boot (`wifi: radio init failed` or `timeout`), the car boots normally and behaves the same way.

## Driving policy

Rule-based, in `decision-api/src/policy.rs`, evaluated per snapshot at
20 Hz. Parameters (`PolicyParams`, defaults in parentheses):
`fast_speed` (800), `slow_speed` (400), `center_band` (250),
`lost_line_stop_after` (3) and `derivative_gain` (100). The LLM strategist
may retune all but `lost_line_stop_after`, inside the safety clamps below.

Commanded speed while the line is seen is continuous in the line position
(no fast/slow jump at the band edge):

```text
base(position) = fast_speed                                  |position| <= center_band
               = fast_speed - (fast_speed - slow_speed)
                   * (|position| - center_band) / (1000 - center_band)
                                                             otherwise
penalty        = derivative_gain * outward_rate / 1000
speed          = max(slow_speed, base(position) - penalty)
```

`outward_rate` is how fast `|line_position|` grew since the previous
accepted RUNNING snapshot of the same car, in position units per second,
over the car-uptime gap between the snapshots (dropped snapshots make a
longer, averaged gap; gaps are floored at 25 ms and history older than
250 ms, a line-lost episode, a non-RUNNING snapshot or a reboot resets it).
Only outward motion is penalized: returning toward the center, or crossing
it without `|position|` growing, costs nothing. It is a magnitude
derivative, so `-100 -> +500` counts as moving out by 400 while
`-500 -> +500` counts as no outward motion. Retries never advance the
history and are answered with the same command.

Defaults reproduce the old character at the ends (800 centered and
throughout the band, 400 at `|position| = 1000`) and interpolate between:
625 commands 600, 900 commands 453, and 1 unit past the band edge costs
1 speed unit instead of dropping straight to 400. The derivative term
brakes earlier when the line is leaving fast: 250 -> 500 in one 50 ms
cycle is 5000 units/s, a 500 penalty floored at `slow_speed`; a gentle
1000 units/s drift costs exactly the gain, 100. Line lost is unchanged:
speed 0, plus the STOP flag after `lost_line_stop_after` consecutive
RUNNING snapshots without the line. The command never exceeds
`fast_speed`, and while the line is seen it never drops below `slow_speed`.

Safety clamps (`PolicyParams::clamped`, applied to every strategist
proposal): speeds 0..=900 with `slow_speed <= fast_speed`, `center_band`
50..=600, `lost_line_stop_after` 1..=10, `derivative_gain` 0..=300
(0 disables the derivative term).

Tuning from session logs (below): if the car leaves the line in fast
curves, raise `derivative_gain` or lower `fast_speed`; if commands sag on
sensor noise while the line is roughly steady, lower the gain; if it
crawls mid-curve, raise `slow_speed` or widen `center_band`. Known limits:
single-sample derivative (no smoothing, so noisy position steps show up as
small penalties), no active line-loss recovery beyond slowing to the STOP
threshold, and no steering model: this is still a speed-only policy for a
car that follows the line mechanically.

## LLM strategist (OpenRouter)

Optional, off by default. The rule-based policy reads its parameters (`PolicyParams`: `fast_speed`, `slow_speed`, `center_band`, `lost_line_stop_after`, `derivative_gain`; defaults 800, 400, 250, 3, 100) from shared state. When `OPENROUTER_API_KEY` is set and not blank, `decision-api` also starts a strategist task (`decision-api/src/strategist.rs`) that every 5 s (`STRATEGY_PERIOD`) takes the telemetry window (decisions, RUNNING snapshots, RUNNING snapshots without the line, STOP commands sent, mean `|line_position|` over RUNNING snapshots with the line, mean speed reported by the car over RUNNING snapshots), buffered until at least 40 RUNNING snapshots have accumulated. Two backends share that cadence, buffering and the safety clamps below; the LLM is never on the 20 Hz path, so a slow or failing model only delays the next tuning.

**Chat backend (default).** POSTs the window with the current parameters to `{OPENROUTER_BASE_URL}/chat/completions`. The model must answer only `{"fast_speed":int,"slow_speed":int,"center_band":int,"derivative_gain":int}`; the first `{...}` in the answer is parsed, so prose or code fences around it are tolerated, and an answer without `derivative_gain` keeps the current gain.

**Decisions backend (opt-in, alpha).** With `OPENROUTER_STRATEGIST=decisions`, the same window is sent as aggregate state (no secrets, no per-car identifiers) to OpenRouter's alpha Decisions endpoint, `POST /api/alpha/decisions` (derived from `OPENROUTER_BASE_URL`), with four typed questions: `stability` and `caution` as `score` on a 0..2 scale, `regime` as `choice` (`stable_fast`/`balanced`/`unstable_slow`/`line_losing`), and `line_loss_risk` as `noul` (probability 0..1). Answers are validated strictly (exact types, confidence and probability maps required and in range, the named choice must be a most-probable one) and mapped deterministically by `decisions_to_params`: with `t = stability/2` and `u = caution/2` clamped to 0..1, the targets are `fast = 650 + 250t - 100u`, `slow = 300 + 150t - 50u`, `center_band = 150 + 250t - 50u`, `derivative_gain = 250 - 150t + 50u`, shifted by the regime (`unstable_slow`: fast -50, gain +50; `line_losing`: fast -100, slow -50, band -50, gain +100), with a line-loss risk of at least 0.8 capping the fast target at 650 and raising the gain target to at least 200. Each parameter then moves at most 50 per call toward its target, so one judgment cannot swing the car between extremes; repeated agreeing judgments walk to the target. From the defaults, a fully stable low-risk judgment steps 800/400/250/100 to 850/450/300/100, and a fully unstable line-losing one to 750/350/200/150. Each call logs the reported `usage` (input/output tokens and exact `cost`) at info level, at most once per period, so the backends can be compared on cost. The endpoint is alpha and this backend has not been exercised against real OpenRouter from this codebase: verify the model id, answer shapes and cost with a real key before relying on it.

| Env var | Default | Meaning |
|---|---|---|
| `OPENROUTER_API_KEY` | unset | enables the strategist; read from the environment only, sent only in the `Authorization: Bearer` header, never logged or written to files |
| `OPENROUTER_STRATEGIST` | `chat` | backend: `chat` or `decisions`; any other value disables the strategist instead of silently falling back |
| `OPENROUTER_MODEL` | `perplexity/sonar` | chat model id |
| `OPENROUTER_DECISIONS_MODEL` | `typesafe/jev-1.14` | Decisions model id (alpha; verify with a real key) |
| `OPENROUTER_BASE_URL` | `https://openrouter.ai/api/v1` | API root (tests point it to a local mock); the Decisions endpoint is derived as `<root>/api/alpha/decisions` |

See `decision-api/.env.example`; the real `.env` is untracked.

Safety limits (`PolicyParams::clamped`, applied to every proposal and every Decisions mapping): speeds 0..=900 (`SPEED_LIMIT_MAX` = `FAST_SPEED` + 100, so the model can never drive at full throttle) with `slow_speed <= fast_speed` (a too-high `slow_speed` is lowered, never `fast_speed` raised), `center_band` 50..=600, `lost_line_stop_after` 1..=10, `derivative_gain` 0..=300. The model cannot change `lost_line_stop_after` nor the calibration and STOP rules; an untracked car (64-client table full) still gets STOP on its first RUNNING snapshot without the line.

Failure behaviour: an HTTP error, a non-2xx status, a timeout (10 s, `REQUEST_TIMEOUT`), an oversized or non-JSON body, or an answer that does not validate (chat: no JSON object or missing fields; Decisions: refusal, missing key, wrong type, missing/out-of-range confidence or probabilities) logs a rate-limited warning and keeps the previous parameters, and the telemetry window is kept for the next attempt. Scores outside 0..2 are clamped by the mapping; probabilities and confidences outside 0..1 are rejected. A window below 40 RUNNING snapshots makes no request (debug log). Each update logs one info line with the old and new parameters.

Cost note: `perplexity/sonar` is a web-search model billed per request; at one call every 5 s while the car runs that is up to 720 calls per hour. A non-search model set via `OPENROUTER_MODEL` may be cheaper. Decisions models bill by their own pricing; the logged `usage.cost` is the exact amount charged per call.

## Session log and replay

Opt-in, off by default: set `DECISION_API_SESSION_LOG` to a file path and
the Decision API appends one JSON Lines record per decision to it
(`decision-api/src/session_log.rs`). Unset or blank creates no file and
changes nothing. Records are written by a dedicated thread through a bounded
queue, so a request never waits for the disk: a full queue, a failed write or
a file past the 256 MiB cap (`MAX_LOG_BYTES`; the writer then stops and warns
once) drops the record and counts it, visible as `session_log_dropped` in
`GET /health`. Each record (`log_version: 1`) carries the arrival time
(`ts_unix_ms`, wall clock of the API host), the snapshot fields that matter
for tuning (`car_id`, `seq`, `uptime_ms`, `state`, `stop_reason`,
`watchdog`, `calibrated`, `line_position`, `sensors`, `sensor_count`,
reported `speed`, `last_cmd_seq`, `battery_mv`, `lost_streak`), the command
answered and the policy parameters in force (including `derivative_gain`;
logs written before that field existed still replay, with the default gain
assumed). The car token and the
`Authorization` header are never recorded. Treat the file as bench data:
it contains raw sensor readings and timings, so do not commit it (the
repository security rules ban raw sensor dumps in git) and delete or
archive it deliberately.

Fail-open: the log is a tuning aid, never part of the safety path. If the
path cannot be opened at startup the server logs an error and runs without
recording; a write error mid-run is warned about at most once per minute
and never changes the `/v1/decide` answer. Every record is flushed (cheap
at 20 Hz per car, and a crash loses at most the record being written), but
there is no `fsync` per record, so an OS crash can lose the tail. The file
is append-only and grows by roughly one short line per snapshot: rotate or
rename it between sessions, there is no built-in rotation.

Offline summary with the `session-replay` binary:

```text
DECISION_API_SESSION_LOG=session.jsonl cargo run -p decision-api
cargo run -p decision-api --bin session-replay -- session.jsonl
```

Per car it prints duration, running and line-lost snapshots and episodes,
the commanded-speed distribution and mean, STOP commands and stop reasons,
and snapshot-gap statistics (min/mean/max, gaps over 100 ms = two control
cycles). Malformed lines are counted and reported by line number, never
fatal. Use it to tune the policy band, speeds and derivative gain, the lost-line
STOP threshold and the watchdog timing on recorded runs instead of feel.


## Hardware self-tests

`firmware/examples/` holds self-checking test firmwares for the ESP32-S3. Each one prints `TEST <name> START`, one `PASS`/`FAIL`/`INFO`/`SKIP` line per check and `TEST <name> DONE` on UART0. Run them with `firmware/hwtest.ps1` (PowerShell, board on COM4, nothing else using the port): `.\hwtest.ps1 -All` builds, flashes, resets via RTS, captures and judges every test, then flashes the main firmware back; `.\hwtest.ps1 -Name hw_pwm` runs one. Logs go to `firmware/target/hwtests/`. A test passes only with `DONE`, at least one `PASS` and no `FAIL` and no `SKIP` (a skipped check was not verified; e.g. `hw_watchdog` prints `SKIP` when the reset timing could not be measured). The script exits 0 only if everything requested passed (and the main firmware was confirmed back for `-All`/`-Main`), 1 on `FAIL`/`SKIP`/`NOT_RUN`, 2 on usage errors.

| Example | Checks | Wiring |
|---|---|---|
| `hw_watchdog` | TIMG0 MWDT armed like `main.rs` resets the chip when not fed (reset reason and 170..500 ms delay incl. boot) | none |
| `hw_panic` | a panic goes through `custom_halt` and reboots by software reset (at duty 0: proves the reset path, not cutting a spinning motor; raising the duty needs a wheels-off-ground, current-limited bench setup verified on hardware) | none |
| `hw_pwm` | LEDC PWM through `LedcMotor` read back on the GPIO11 pad at 0/25/50/75/99.9 % (+/- 5 pp), GPIO12 low, watchdog armed | none; wheels off the ground if a motor is wired |
| `hw_inputs` | GPIO13 pull-up level; 10 s window recording debounced presses (PASS only if pressed and released, otherwise SKIP) | button on GPIO13, a person pressing it |
| `hw_adc_timing` | ADC1 range on GPIO4/5/6, read time, 100 cycles of the real loop work (status line included) without overruns, duty 0 | none |
| `hw_ultrasonic` | HC-SR04 blocking reading within 14 ms (50 readings); 10 s window printing distances, PASS only with an in-range echo, otherwise SKIP | HC-SR04 on GPIO14/15 with the divider, an obstacle 10-150 cm in front |

## Open questions

Resolved: the control loop stays a blocking 20 Hz loop on core 0 (as the
esp-rtos main task in `wifi-agent` builds), while the WiFi/network stack runs
as Embassy tasks on core 1; see "WiFi agent" above.

- [ ] Compact binary protocol instead of JSON, if payload size matters.
- [ ] OTA update strategy for field firmware updates.
- [ ] Where the Decision API runs beyond a trusted LAN (hosting, TLS and
  per-car identity are undecided; today it is plain HTTP with one optional
  shared token).
