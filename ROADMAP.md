# Roadmap

Status notes: "code done" means the software is written and its logic is covered by host tests (`cargo test`). "Bench-verified" means checked on the ESP32-S3 with the self-tests in `firmware/examples/` (`firmware/hwtest.ps1`, see SOFTWARE.md). Hardware wiring and bench tests are tracked separately and are still pending unless marked otherwise.

## Milestone 0 - Foundation (done)

- [x] Repository created, public, GPL-3.0.
- [x] README with vision and glossary.
- [x] CLAUDE.md with security and contribution rules.
- [x] HARDWARE.md with layered chassis design.
- [x] .gitignore for Rust/embedded artifacts and secrets.

## Milestone 1 - Breadboard prototype

- [ ] Wire ESP32-S3 + DRV8833 + one TCRT5000 sensor + button on a breadboard.
- [x] Rust firmware: PWM motor control from a hardcoded speed value (code done, host-tested; PWM duty on GPIO11 bench-verified with `hw_pwm` at 25/50/75/99.9 %, no motor wired yet).
- [ ] Verify motor response and sensor reading over serial (ADC1 reads and loop timing bench-verified with `hw_adc_timing`; real motor and TCRT5000 still to wire).
- [x] Document pin mapping in `pins.md` (mirrors `firmware/src/pins.rs`).

## Milestone 2 - Physical input mapping

- [x] Button pin-to-ground = START/STOP events in firmware (code done, host-tested; GPIO13 pull-up bench-verified, button not wired yet: `hw_inputs` reports SKIP).
- [x] State machine: IDLE -> RUNNING -> STOPPED (code done, host-tested).
- [x] Throttle shaping: acceleration limit (default 100/cycle, 0 to full in 0.5 s, only on fresh commands), immediate deceleration, reset to 0 on every cut, optional minimum effective duty (code done, host-tested; minimum duty still 0 until calibrated with the real motor, see issues.md).
- [x] Safety: speed watchdog holds the last speed for 300 ms, ramps to zero over 500 ms, then stays stopped until a physical START (code done, host-tested; bench test pending). Physical STOP and brownout cut the motor with no ramp (STOP acts on the first 50 ms button sample). Hardware watchdog 200 ms and motor-off reset on panic bench-verified with `hw_watchdog` and `hw_panic`; speed watchdog on a real motor still pending.

## Milestone 3 - Sensor fusion

- [ ] 3-sensor IR array on printed bumper.
- [x] Line position calculation (weighted average) (code done, host-tested).
- [x] Sensor calibration routine: min/max learned while IDLE by sweeping the sensors (minimum span 1000 counts, START refused until calibrated), reset with a 2 s button press while not running (code done, host-tested; real IR array still to wire).

## Milestone 4 - Agent integration

- [x] Decision API endpoint: local axum server skeleton with `POST /v1/decide`, `GET /health` and a rule-based policy (code done, tested). Hosting choice (cloud function or local server) still open.
- [x] Protocol v2: `CarState` carries `car_id`, `uptime_ms`, `stop_reason`, `watchdog`, `calibrated`, `last_cmd_seq` and a nullable `battery_mv`; the API keeps its line-lost count per `car_id`; the firmware agent link is non-blocking (`send`/`poll`) (code done, host-tested).
- [ ] Agent client in firmware: POST sensor state, receive speed command. WiFi client done behind feature `wifi-agent` (station mode, HTTP keep-alive to `POST /v1/decide`, network stack on core 1, optional Bearer token checked by the API with `DECISION_API_TOKEN`); bench-verified in scan-only mode (radio up, `overruns=0`). Open: first run with real credentials and the API on the LAN (round trip, error rate, reconnects). The default build keeps the local stub agent.
- [x] USB serial bridge (`firmware` feature `serial-agent` + `tools/serial-bridge`): car and Decision API exchange states and commands end to end without WiFi (bench-verified: 20 Hz, ~1 ms round trip).
- [x] Optional LLM strategist: every 5 s an OpenRouter model (default `perplexity/sonar`) retunes the policy parameters from a telemetry window, clamped to fixed safety limits; per-cycle decisions stay local (code done, tested against a mock; never run against the real API yet).
- [ ] End-to-end: first autonomous lap on a simple taped track.
- [ ] Latency measurement and watchdog tuning.

## Milestone 5 - Chassis integration

- [ ] 3D printed adapter plate + bumper (PETG).
- [ ] Dual-battery architecture wired (alkalines motor, LiPo logic).
- [ ] HC-SR04 front sensor wired and mounted (driver, obstacle stop and protocol v3 done, host-tested; bench test `hw_ultrasonic` and `ULTRASONIC_FITTED = true` pending).
- [ ] Vertical stack inside stock Mini 4WD dimensions.
- [ ] Weight check under 150g.
- [ ] Logic battery sense: firmware done (GPIO7, calibrated ADC, plausibility bounds, host-tested; `BATTERY_SENSE_FITTED = false`). Open: solder the 2:1 divider, enable the flag, check against a multimeter.
- [ ] Status OLED (DISPLAY.md): firmware done behind feature `oled` (SSD1306 on I2C0, own font and frame buffer, one page per cycle); bench-verified with no panel wired (`oled: not found`, `overruns=0`). Open: wire a panel, check the picture and measure the per-cycle I2C time; body-shell mount.

## Milestone 6 - Race ready

- [ ] 5-sensor array if space allows.
- [ ] Tune the wall-crash stop (`OBSTACLE_STOP_MM`, 250 mm guess) on the track; ToF stays an option if the HC-SR04 cone proves too wide.
- [ ] Public demo video and community build guide.
- [ ] First mini race event.

## Nice to have (post-v1)

- [ ] Steering servo upgrade (Ackermann).
- [ ] OTA firmware updates.
- [ ] Multi-car racing with shared track state.
- [ ] Simulation environment for agent training.
