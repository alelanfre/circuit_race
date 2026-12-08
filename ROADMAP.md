# Roadmap

## Milestone 0 - Foundation (done)

- [x] Repository created, public, GPL-3.0.
- [x] README with vision and glossary.
- [x] CLAUDE.md with security and contribution rules.
- [x] HARDWARE.md with layered chassis design.
- [x] .gitignore for Rust/Python/embedded artifacts.

## Milestone 1 - Breadboard prototype

- [ ] Wire ESP32 + DRV8833 + one TCRT5000 sensor + button on a breadboard.
- [ ] Rust firmware: PWM motor control from a hardcoded speed value.
- [ ] Verify motor response and sensor reading over serial.
- [ ] Document pin mapping in `pins.md`.

## Milestone 2 - Physical input mapping

- [ ] Button pin-to-ground = START/STOP events in firmware.
- [ ] State machine: IDLE -> RUNNING -> STOPPED.
- [ ] Safety: motor cut on any fault.

## Milestone 3 - Sensor fusion

- [ ] 3-sensor IR array on printed bumper.
- [ ] Line position calculation (weighted average).
- [ ] Sensor calibration routine at startup.

## Milestone 4 - Agent integration

- [ ] Decision API endpoint (cloud function or local server).
- [ ] Agent client in firmware: POST sensor state, receive speed command.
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
