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
- Optional: integrated mount for a steering servo if differential steering is abandoned in favor of Ackermann.
- Vertical stacking: ESP32 mounted upright on the plate to save footprint; sensors on the printed front bumper.
- A central recess in the plate houses the controller below roof level.

### Layer 3: Power

**Dual-battery architecture (two separate sources, common ground):**

- **Motor rail**: alkaline AA cells (stock Mini 4WD battery holder) feeding the motor driver. High current, no regulation needed. Alkalines are acceptable here because the motor tolerates voltage sag.
- **Logic rail**: single-cell LiPo (1S, 3.7V) dedicated to the ESP32, kept at stable voltage via a buck-boost regulator to 3.3V. Alkalines are NOT suitable for the logic side: under high load their voltage collapses and the ESP32 browns out mid-corner.
- **Common ground**: the negative terminals of both batteries MUST be tied together. Without a shared reference, the PWM signals from the ESP32 have no ground path to the driver and commands are not interpreted.
- **Motor driver**: DRV8833 (Adafruit breakout, ~7 EUR) or TB6612FNG. H-bridge, up to 1.5A per channel, short-circuit protection. The brushed motor's two poles connect to the driver's output; direction reversal is possible by swapping polarity, but for Mini 4WD forward-only is enough, so PWM is used purely for speed.
- **PWM**: ESP32 LEDC peripheral generates the duty cycle (0-1000 mapped to 0-100%). Agent requests 20% in corners, 100% on straights.
- **Physical input mapping**: a button wired pin-to-ground on a GPIO = START event; handled in firmware before reaching the agent loop.
- Battery compartment integrated into the 3D printed plate with a slide-in tray for quick swaps (both packs).

### Layer 4: Intelligence (the brain)

- **Controller**: ESP32 (the one already at home for bring-up) or ESP32-S3, programmed in Rust `no_std`. Mounted on standoffs above the plate.
- **Radio**: ESP32 built-in WiFi for the Decision API link. Latency is the critical factor; target sub-50ms round trip.
- **API key**: stored in eFuse / OTP on the chip, never in flash that could be dumped casually.
- **Watchdog**: firmware-level timeout; if the agent is unreachable, the car stops instead of continuing blind.

### Layer 5: Sensing

- Front-facing infrared line sensor array: start with 3 TCRT5000-class sensors on the printed bumper (5 if space allows; each is ~6x6mm, five fit in under 4cm).
- Optional: front ToF or ultrasonic for wall detection (the Christmas-crash problem).
- Optional: wheel encoders on the rear axle for odometry.

### Layer 6: Actuation outputs

- Motor driver output to the stock brushed motor (PWM speed control).
- Servo output reserved for future steering upgrade; not populated in v0.
- Status LED and the physical START button.

## 3D printing notes

- Print the adapter plate and bumper in PETG for flexibility; PLA is fine for rigid mounts.
- Layer height 0.2mm, 3 perimeters, 20% infill.
- Design files will live in `hardware/cad/` (STL + source).
- Vertical stack keeps length and width at stock Mini 4WD dimensions; only height increases by ~5mm for the controller recess.

## Open questions

- [ ] Brushed (stock Plasma Dash) vs brushless motor for the first build.
- [x] 1S LiPo for logic + alkalines for motor (dual pack, common ground) - decided.
- [ ] Whether to keep 4WD or drop to 2WD for weight.
- [x] Radio: ESP32 built-in WiFi - decided for v0.
- [ ] 3 vs 5 IR sensors on the front bumper.
