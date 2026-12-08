# Software Architecture (Rust)

Firmware for the ESP32 handler, written in Rust `no_std` with the `esp-hal` / `esp-idf-hal` ecosystem. The controller is an executor, not a thinker: all driving decisions come from the remote Decision API.

## Module layout (planned)

```
firmware/
├── src/
│   ├── main.rs           # Entry point, init, main loop
│   ├── sensors.rs        # IR line array reading + calibration
│   ├── input_map.rs      # Physical pin-to-ground -> software events
│   ├── agent_client.rs   # HTTP client for the Decision API
│   ├── actuators.rs      # PWM motor control via LEDC
│   ├── watchdog.rs       # Timeout + safe stop
│   └── power.rs          # Battery monitoring (optional ADC)
├── Cargo.toml
└── build.rs
```

## Main loop

1. Read IR sensors (blocking, <1ms).
2. Check physical inputs (START/STOP button).
3. If running: serialize sensor state -> POST to Decision API.
4. Parse response (target speed 0-1000, optional flags).
5. Apply PWM duty cycle to motor driver.
6. Reset watchdog timer.
7. Sleep to target period (e.g. 50ms for 20Hz decision rate).

## Safety rules

- If the API call fails or times out, the watchdog trips and the motor is cut.
- Last known-safe command is held only for a bounded number of cycles, then full stop.
- Brownout detection: if logic voltage drops below threshold, enter safe state.

## Dependencies (planned)

- `esp-hal` for peripheral access (LEDC, GPIO, ADC).
- `esp-wifi` + `smoltcp` or `reqwless` for HTTPS to the Decision API.
- `serde` for state serialization (JSON).
- `embassy` for async if the 20Hz loop proves too tight.

## Open questions

- [ ] Blocking loop vs Embassy async runtime.
- [ ] JSON vs compact binary protocol for the API payload.
- [ ] OTA update strategy for field firmware updates.
