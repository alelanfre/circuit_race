# Hardware Design: Modified Mini 4WD Chassis

## Goal

Evolve a standard Tamiya Mini 4WD chassis into a platform that hosts the full intelligence stack: microcontroller (Rust firmware), sensors, power regulation, and radio link to the Decision API. The car must remain Mini 4WD-scale: small, light, fast.

## Design constraints

- **Weight budget**: keep total mass under ~150g to preserve the Mini 4WD driving feel.
- **Footprint**: must fit within the standard Mini 4WD wheelbase (~110mm) and track width.
- **Modularity**: the intelligence layer (controller + radio) must be swappable without touching the drivetrain.
- **3D printable**: custom parts designed for FDM printing (PLA or PETG), no exotic materials required.

## Layered architecture (bottom to top)

### Layer 1: Drivetrain (stock Mini 4WD)

- Stock Tamiya motor (e.g. Plasma Dash or equivalent) or upgraded brushless.
- Stock or aftermarket wheels and tires.
- No modification to the gearbox; the controller taps the motor leads.
- The original tab-connector switch board is removed; the driver takes its place in the circuit.

### Layer 2: Chassis adapter plate (3D printed)

- A flat plate that bolts onto the existing Mini 4WD screw points.
- Provides M2/M3 mounting holes for the electronics stack.
- Integrated cable routing channels to keep wiring tidy and low.
- Optional: integrated mount for a future Ackermann steering servo (not part of the stock Mini 4WD v0, which has no steering).
- Vertical stacking: ESP32-S3 mounted upright on the plate to save footprint; sensors on the printed front bumper.
- A central recess in the plate houses the controller below roof level.

### Layer 3: Power

**Dual-battery architecture (two separate sources, common ground):**

- **Motor rail**: alkaline AA cells (stock Mini 4WD battery holder) feeding the motor driver. High current, no regulation needed. Alkalines are acceptable here because the motor tolerates voltage sag.
- **Logic rail**: single-cell LiPo (1S, 3.7V) dedicated to the ESP32-S3, kept at stable voltage via a buck-boost regulator to 3.3V. Alkalines are NOT suitable for the logic side: under high load their voltage collapses and the ESP32-S3 browns out mid-corner. Battery sense on GPIO7 (2:1 divider, two equal resistors) is supported in firmware but not fitted yet: set `pins::BATTERY_SENSE_FITTED = true` once it is soldered (SOFTWARE.md, "Battery sense").
- **Common ground**: the negative terminals of both batteries MUST be tied together. Without a shared reference, the PWM signals from the ESP32-S3 have no ground path to the driver and commands are not interpreted.
- **Motor driver**: DRV8833 (Adafruit breakout, ~7 EUR) or TB6612FNG. H-bridge, up to 1.5A per channel, short-circuit protection. The brushed motor's two poles connect to the driver's output; direction reversal is possible by swapping polarity, but for Mini 4WD forward-only is enough, so PWM is used purely for speed.
- **PWM**: ESP32-S3 LEDC peripheral on GPIO11 (DRV8833 AIN1) generates a 20 kHz, 10-bit PWM signal. The agent speed 0-1000 is mapped to duty 0-1023 (0-100%). GPIO12 (AIN2) is held low, so the motor only runs forward. The v0 rule-based policy asks 800 with the line centered and 400 off-center; smarter agents can use the full range (e.g. slow in corners, full speed on straights).
- **Physical input mapping**: a single START/STOP button on GPIO13, wired pin-to-ground (internal pull-up, active low). While RUNNING a press is STOP; otherwise a short press is START (on release) and a 2 s hold resets the IR calibration. The press is handled in firmware before reaching the agent loop. A button held at power-on is ignored until it is released. The button is sampled at 20 Hz (every 50 ms). While RUNNING, STOP acts on the first LOW sample (0-50 ms); START is debounced and fires 50-100 ms after the release (see SOFTWARE.md).
- Battery compartment integrated into the 3D printed plate with a slide-in tray for quick swaps (both packs).

### Layer 4: Intelligence (the brain)

- **Controller**: ESP32-S3 (the board already at home, rev v0.2, 8 MB flash, CP210x USB-UART for flashing and logs; the v0 target). Programmed in Rust `no_std` with bare-metal esp-hal, not ESP-IDF. Mounted on standoffs above the plate. Full pin table: [pins.md](pins.md).
- **Radio**: ESP32-S3 built-in WiFi for the Decision API link. The WiFi client is implemented behind the firmware feature `wifi-agent` (network stack on core 1, HTTP keep-alive, 40 ms exchange timeout; see SOFTWARE.md, "WiFi agent") and bench-verified in scan-only mode only: a first run with real credentials against the API on the LAN is still open (Milestone 4). The default build keeps the local stub agent, and `serial-agent` covers bench runs over USB. Latency is the critical factor; target sub-50ms round trip. That budget fits the rule-based v0 Decision API on a local network, not an LLM call (typically hundreds of ms to seconds): an LLM, if used, would set strategy at a slower rate while a fast local policy answers each 20 Hz cycle.
- **API token (current state)**: one optional shared secret, not a per-device key. The firmware reads `CAR_TOKEN` (plus `WIFI_SSID`/`WIFI_PASSWORD`/`AGENT_API_ADDR`) at build time via `option_env!`, so the values end up in plain text inside the firmware image: never commit them and never share an ELF/BIN built with real values. The Decision API checks the same value from `DECISION_API_TOKEN` (minimum 16 bytes; shorter refuses to start) and answers `401` otherwise. Traffic is plain HTTP, so this only fits a trusted LAN and does not authenticate the API to the car. **Future direction (undecided)**: per-device tokens stored on the chip (e.g. NVS flash, ideally with flash encryption) would remove the secret from the image; any stored secret must stay rotatable, so it must not go into eFuse / OTP: those are write-once, and CLAUDE.md requires rotating a leaked secret immediately.
- **Watchdog**: firmware-level timeout on agent commands. A missed or late command holds the last applied speed (after throttle shaping, see SOFTWARE.md "Throttle shaping") for 6 control cycles (300 ms at 20 Hz), then ramps linearly to zero over 10 cycles (500 ms), and the car stays stopped until a physical START. A physical STOP or a brownout (logic below 3300 mV while running; active only once the GPIO7 battery sense is fitted) cuts the motor with no ramp, in the cycle where it is detected (a STOP press is detected on the first LOW sample, 0-50 ms). Implemented in `crates/core/src/watchdog.rs`. A hardware watchdog (TIMG0 MWDT, 200 ms) resets the chip if the control loop hangs, and a panic cuts the motor pins and resets the chip; after a reset the DRV8833 pull-downs keep the motor off (see SOFTWARE.md).

### Layer 5: Sensing

- Front-facing infrared line sensor array: start with 3 TCRT5000-class sensors on the printed bumper (5 if space allows; each is ~6x6mm, five fit in under 4cm).
- Sensor pins: GPIO4 (left), GPIO5 (center), GPIO6 (right), all on ADC1. GPIO1 and GPIO2 are reserved for the 5-sensor bumper. See [pins.md](pins.md).
- Front HC-SR04 ultrasonic for wall detection (the Christmas-crash problem): trigger on GPIO14, echo on GPIO15, both digital pins. 5V module powered from the logic rail; the echo line is divided to 3.3V with a resistive divider (e.g. 1k/2k) before the ESP32-S3 input. Measured range 2 cm to 2 m (firmware cap, see SOFTWARE.md "Ultrasonic"). Driver and obstacle stop are in the firmware and core; mounting below.
- Optional: ToF sensor (VL53L0X) as alternative to the HC-SR04 if I2C bandwidth allows.
- Optional: wheel encoders on the rear axle for odometry.

#### Ultrasonic mounting (decided)

The HC-SR04 is about 45 x 20 x 15 mm, so it is not a surface-mount part: it needs a pocket in the printed bumper. Position chosen for the wall-crash guard:

- **Where:** front nose, centered on the car's longitudinal axis. A centered, straight-ahead beam has no steering bias and sees the wall the car is actually driving into.
- **Orientation:** module plane vertical, the two transducer cans pointing straight forward, no tilt. The 45 mm length runs across the car, the 20 mm height is vertical. Tilting down makes the floor echo; tilting up misses walls.
- **Height:** transducer axis about 15 to 25 mm above the track, above the IR sensor row. Below that the beam skims the floor and track markings; above it the body roof and the wall base may be missed.
- **Protrusion:** the transducer faces should be the front-most part of the car (flush with the nose or up to about 2 mm proud). The distance is measured from the sensor face, so a recessed sensor reads longer than the nose: add the recess depth to `OBSTACLE_STOP_MM` if you cannot make it flush.
- **Clear cone:** the beam is about +/-15 degrees. Keep wires, plate edges and tape out of that cone in front of the transducers, and route the cable back along the chassis channel. Do not cover the transducers with foam or tape, and keep the bumper wall in front of them thin (about 1 mm of PETG, two perimeters), or the echo gets weaker.
- **Printing:** a pocket of about 46 x 21 mm behind the front wall for the PCB and two holes of about 17 mm for the transducer cans. The sizes are nominal: check them against the real module before printing.
- **Limit to know:** the cone is narrow, so a wall hit at a steep angle (cornering into a wall) can reflect the echo away and the sensor reads no obstacle. The guard covers head-on hits; a side-on approach needs the agent or a second sensor.

Weight is about 8 to 9 g with the module, inside the 150 g budget.

### Layer 6: Actuation outputs

- Motor driver output to the stock brushed motor (PWM speed control).
- Servo output reserved for future steering upgrade; not populated in v0.
- Onboard RGB LED (WS2812 on GPIO48, reserved, not driven yet) and the physical START/STOP button on GPIO13.

## 3D printing notes

- Print the adapter plate and bumper in PETG for flexibility; PLA is fine for rigid mounts.
- Layer height 0.2mm, 3 perimeters, 20% infill.
- Design files will live in `hardware/cad/` (STL + source).
- Vertical stack keeps length and width at stock Mini 4WD dimensions; only height increases by ~5mm for the controller recess.

## Open questions

- [ ] Brushed (stock Plasma Dash) vs brushless motor for the first build.
- [x] 1S LiPo for logic + alkalines for motor (dual pack, common ground) - decided.
- [ ] Whether to keep 4WD or drop to 2WD for weight.
- [x] Radio: ESP32-S3 built-in WiFi - decided for v0.
- [ ] 3 vs 5 IR sensors on the front bumper.
- [x] Front obstacle sensor: HC-SR04 ultrasonic chosen over ToF for v1 - decided.
- [x] Ultrasonic mounting: front nose, centered, horizontal, transducers 15-25 mm above the track - decided (see Layer 5).
