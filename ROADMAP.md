# Roadmap

Status notes: "code done" means the software is written and its logic is covered by host tests (`cargo test`). Hardware wiring and bench tests are tracked separately and are still pending unless marked otherwise.

## Milestone 0 - Foundation (done)

- [x] Repository created, public, GPL-3.0.
- [x] README with vision and glossary.
- [x] CLAUDE.md with security and contribution rules.
- [x] HARDWARE.md with layered chassis design.
- [x] .gitignore for Rust/embedded artifacts and secrets.

## Milestone 1 - Breadboard prototype

- [ ] Wire ESP32-S3 + DRV8833 + one TCRT5000 sensor + button on a breadboard.
- [x] Rust firmware: PWM motor control from a hardcoded speed value (code done, speed-to-duty mapping host-tested; bench test pending).
- [ ] Verify motor response and sensor reading over serial.
- [x] Document pin mapping in `pins.md` (mirrors `firmware/src/pins.rs`).

## Milestone 2 - Physical input mapping

- [x] Button pin-to-ground = START/STOP events in firmware (code done, host-tested; hardware wiring pending).
- [x] State machine: IDLE -> RUNNING -> STOPPED (code done, host-tested).
- [x] Safety: speed watchdog holds the last speed for 300 ms, ramps to zero over 500 ms, then stays stopped until a physical START (code done, host-tested; bench test pending). Physical STOP and brownout cut the motor with no ramp (STOP acts on the first 50 ms button sample; hardware watchdog 200 ms and reset on panic; bench test pending).

## Milestone 3 - Sensor fusion

- [ ] 3-sensor IR array on printed bumper.
- [x] Line position calculation (weighted average) (code done, host-tested).
- [ ] Sensor calibration routine. Today: implicit min/max that accumulates while IDLE and is only reset by a reboot (code done, host-tested). Pending: explicit sweep procedure and a reset, so one noise spike cannot skew a whole session.

## Milestone 4 - Agent integration

- [x] Decision API endpoint: local axum server skeleton with `POST /v1/decide`, `GET /health` and a rule-based policy (code done, tested). Hosting choice (cloud function or local server) still open.
- [ ] Agent client in firmware: POST sensor state, receive speed command. Only a local stub agent exists so far (fixed speed 300); the WiFi client is open.
- [ ] End-to-end: first autonomous lap on a simple taped track.
- [ ] Latency measurement and watchdog tuning.

## Milestone 5 - Chassis integration

- [ ] 3D printed adapter plate + bumper (PETG).
- [ ] Dual-battery architecture wired (alkalines motor, LiPo logic).
- [ ] Vertical stack inside stock Mini 4WD dimensions.
- [ ] Weight check under 150g.

## Milestone 6 - Race ready

- [ ] 5-sensor array if space allows.
- [ ] ToF wall sensor (Christmas-crash prevention).
- [ ] Public demo video and community build guide.
- [ ] First mini race event.

## Nice to have (post-v1)

- [ ] Steering servo upgrade (Ackermann).
- [ ] OTA firmware updates.
- [ ] Multi-car racing with shared track state.
- [ ] Simulation environment for agent training.
