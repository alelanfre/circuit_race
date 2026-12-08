# Circuit Race

**Mini 4WD meets AI. Autonomous racing cars driven by an AI agent, built on the smallest possible scale.**

## Vision

Circuit Race is an open-source project to build a miniature autonomous race car, starting from Tamiya-style Mini 4WD platforms. The goal is to prove that a tiny microcontroller can act as the execution layer for an AI agent that makes real-time driving decisions, just like a full-scale self-driving car, but small enough to fit in a child's hand.

The philosophy: build the brain small, test it safely, and design the architecture so it can scale up to a real vehicle without rewriting it from scratch.

## Glossary

- **Agent**: The AI system (LLM or decision API) that receives sensor data and returns driving commands (steer, throttle, brake).
- **Handler / Controller**: The onboard microcontroller (e.g. ESP32 or RP2040) that executes the agent's commands on the physical actuators.
- **Actuator**: Any output device: motors, servos, LEDs.
- **Sensor input**: Any physical reading: infrared track sensors, encoders, analog force sensors.
- **Physical input mapping**: A digital pin pulled to ground translated into a software event (e.g. START, STOP). Abstraction layer between raw GPIO and application logic.
- **Decision API**: The remote endpoint the agent calls to decide the next action.
- **Vibe coding**: Building software by describing intent to an AI assistant rather than writing every line by hand.
- **Digital twin**: The principle of developing and testing the control logic on a miniature platform before porting it to a larger one.

## Hardware (planned)

- **Chassis**: Mini 4WD or similar small RC platform (recyclable from existing kits).
- **Controller**: ESP32 or RP2040-based board as the onboard handler, written in Rust.
- **Actuators**: DC motor for propulsion, servo for steering.
- **Sensors**: Infrared line sensors for track following, optional encoders.
- **Power**: Small LiPo battery, regulated to the controller and motors.
- **API key storage**: Credentials live only on the chip, never in source code or the repository.

## Software (planned)

- **Firmware**: Rust on the controller. Reads sensors, exposes a physical input mapping layer, sends state to the agent, receives commands, drives actuators. No interpreter, no garbage collection pauses: hard real-time on a fast chassis.
- **Agent loop**: Periodic cycle: collect state -> call Decision API -> parse command -> act.
- **Safety**: Watchdog and timeout so the car stops if the agent is unreachable.

## Roadmap

1. Glossary and architecture freeze (this commit).
2. Hardware prototype: motor + servo + one sensor on a breadboard.
3. Firmware v0: manual control via physical input mapping, written in Rust.
4. Agent integration: first autonomous lap on a simple track.
5. Mini 4WD chassis integration and race events.

## License

GNU General Public License v3.0. See [LICENSE](LICENSE).

## Contributing

Pull requests welcome. Read CLAUDE.md before contributing.
