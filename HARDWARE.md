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

### Layer 2: Chassis adapter plate (3D printed)

- A flat plate that bolts onto the existing Mini 4WD screw points.
- Provides M2/M3 mounting holes for the electronics stack.
- Integrated cable routing channels to keep wiring tidy and low.
- Optional: integrated mount for a steering servo if differential steering is abandoned in favor of Ackermann.

### Layer 3: Power

- Single cell LiPo (1S, 3.7V) or 2S if motor demands it.
- Buck-boost regulator to 3.3V/5V for the controller.
- Separate fused rail for the motor to avoid brownouts on the logic side.
- Battery compartment integrated into the 3D printed plate, with a slide-in tray for quick swaps.

### Layer 4: Intelligence (the brain)

- **Controller**: ESP32-S3 or RP2040-based board (Rust `no_std`), mounted on standoffs above the plate.
- **Radio**: ESP32 built-in WiFi or an nRF52840 module for lower latency to the Decision API.
- **API key**: stored in eFuse / OTP on the chip, never in flash that could be dumped casually.

### Layer 5: Sensing

- Front-facing infrared line sensor array (3-5 sensors) on a printed bumper.
- Optional: front ultrasonic or ToF for wall detection (the Christmas-crash problem).
- Optional: wheel encoders on the rear axle for odometry.

### Layer 6: Actuation outputs

- Motor driver (H-bridge) sized for the chosen motor.
- Servo output for steering if applicable.
- Status LED and a physical input button (pin-to-ground = START event).

## 3D printing notes

- Print the adapter plate and bumper in PETG for flexibility; PLA is fine for rigid mounts.
- Layer height 0.2mm, 3 perimeters, 20% infill.
- Design files will live in `hardware/cad/` (STL + source).

## Open questions

- [ ] Brushed vs brushless motor for the first build.
- [ ] 1S vs 2S power architecture.
- [ ] Whether to keep 4WD or drop to 2WD for weight.
- [ ] Radio choice: ESP32 WiFi vs dedicated 2.4GHz link.
