# Circuit Race

**Mini 4WD meets AI. Autonomous racing cars driven by an AI agent, built on the smallest possible scale.**

## Vision

Circuit Race is an open-source project to build a miniature autonomous race car, starting from Tamiya-style Mini 4WD platforms. The goal is to prove that a tiny microcontroller can act as the execution layer for an AI agent that makes real-time driving decisions, just like a full-scale self-driving car, but small enough to fit in a child's hand.

The philosophy: build the brain small, test it safely, and design the architecture so it can scale up to a real vehicle without rewriting it from scratch.

## Glossary

- **Agent**: The AI system (LLM or decision API) that receives sensor data and returns driving commands (v0: a speed 0-1000 plus a STOP flag; steering only on future platforms).
- **Handler / Controller**: The onboard microcontroller (the v0 board is an ESP32-S3; RP2040 remains a possible alternative) that executes the agent's commands on the physical actuators.
- **Actuator**: Any output device: motors, servos, LEDs.
- **Sensor input**: Any physical reading: infrared track sensors, encoders, analog force sensors.
- **Physical input mapping**: A digital pin pulled to ground translated into a software event (e.g. START, STOP). Abstraction layer between raw GPIO and application logic.
- **Decision API**: The remote endpoint the agent calls to decide the next action.
- **Vibe coding**: Building software by describing intent to an AI assistant rather than writing every line by hand.
- **Digital twin**: The principle of developing and testing the control logic on a miniature platform before porting it to a larger one.
- **Servo**: A motor with an internal feedback loop that rotates its shaft to a commanded angle and holds it. Used for steering on RC platforms with Ackermann geometry. Not present on a stock Mini 4WD, which has no steering: it goes straight by design.

## Hardware (planned)

- **Chassis**: Mini 4WD or similar small RC platform (recyclable from existing kits).
- **Controller**: ESP32-S3 board as the onboard handler (v0 target), programmed in Rust `no_std` with bare-metal esp-hal. RP2040 remains a possible alternative.
- **Actuators**: DC motor for propulsion (primary, always present). Servo for steering is **optional and future**: it belongs to a later upgrade or to non-Mini-4WD platforms (e.g. a 1/10 RC car with Ackermann steering). Version zero has no steering at all.
- **Sensors**: Infrared line sensors for track following, optional encoders.
- **Power**: Dual-battery architecture: alkalines for the motor rail, 1S LiPo for the logic rail, common ground. See HARDWARE.md Layer 3.
- **API key storage**: Credentials live only on the chip, never in source code or the repository.

## Software (planned)

- **Firmware**: Rust on the controller. Reads sensors, exposes a physical input mapping layer, sends state to the agent, receives commands, drives actuators. No interpreter, no garbage collection pauses: hard real-time on a fast chassis.
- **Agent loop**: Periodic cycle: collect state -> call Decision API -> parse command -> act.
- **Safety**: Watchdog on agent commands. A missed or late command holds the last applied speed (after throttle shaping, see SOFTWARE.md "Throttle shaping") for 300 ms, then ramps linearly to zero over 500 ms, and the car stays stopped until a physical START. A physical STOP or a brownout cuts the motor with no ramp (brownout is disabled until the battery sense on GPIO7 is wired: `BATTERY_SENSE_FITTED = false`) (STOP acts on the first button sample, within 50 ms; a 200 ms hardware watchdog resets the chip if the loop hangs; see SOFTWARE.md). See `crates/core/src/watchdog.rs`.

## Repository layout and getting started

- `crates/core/` (crate `circuit-race-core`): `no_std` control logic (state machine, input mapping, watchdog, line position, protocol). Tested on the host with `cargo test`.
- `firmware/`: ESP32-S3 firmware (esp-hal, bare-metal, `no_std`). Not a workspace member; built with the ESP Rust toolchain.
- `decision-api/`: axum Decision API. `POST /v1/decide` takes the car state and returns a command; `GET /health` is a liveness check. An optional LLM strategist (OpenRouter, enabled by `OPENROUTER_API_KEY`) retunes the policy every few seconds; see SOFTWARE.md.

Documentation:

- [CONTRIBUTING.md](CONTRIBUTING.md): build, test and flash steps.
- [SOFTWARE.md](SOFTWARE.md): software design.
- [pins.md](pins.md): full ESP32-S3 pin table and the reason for each pin.
- [HARDWARE.md](HARDWARE.md): chassis and electronics design.
- [ROADMAP.md](ROADMAP.md): milestones and their status.

## Roadmap

1. Glossary and architecture freeze (done).
2. Breadboard prototype: motor + one IR sensor + DRV8833 driver. The servo appears here only as an optional extra to validate the PWM channel for a future steering upgrade; it is not required for v0 and is absent from the Mini 4WD itself, which has no steering by design.
3. Firmware v0: manual control via physical input mapping, written in Rust.
4. Agent integration: first autonomous lap on a simple track.
5. Mini 4WD chassis integration and race events.
6. Optional steering servo integration on a non-Mini-4WD platform.

## License

GNU General Public License v3.0. See [LICENSE](LICENSE).

The optional WiFi firmware build links Espressif's binary-only Wi-Fi libraries; an additional permission under GPL section 7 allows that combination. See [LICENSE-EXCEPTION.md](LICENSE-EXCEPTION.md).

## Contributing

Pull requests welcome. Read CLAUDE.md before contributing.
