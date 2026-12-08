# Onboard Display: OLED Status Screen

## Concept

A 0.9 inch SSD1306 OLED (128x64) mounted in a slot cut into the Mini 4WD body shell, in the position where a real car would have a panoramic glass roof (the "LUNNO 8" area). The screen acts as the car's dashboard: visible from above while the car runs, no external device required for a quick status check.

## Why

- Mini 4WD scale leaves no room for a physical dashboard.
- The body shell is the only surface that can host a display without adding frontal area or weight in the wrong place.
- Direct visual feedback while racing: connection state, battery, agent latency, at a glance.
- External telemetry (serial/WiFi logs) remains available for deep debugging, but the screen is the on-device source of truth.

## What it shows

- Connection status to the Decision API (connected / timeout / watchdog active).
- Last valid speed command (0-1000) and current PWM duty.
- IR sensor readings (line position, per-sensor values).
- Logic battery voltage (1S LiPo via ADC).
- Last round-trip latency to the Decision API.
- Fault flags: watchdog hold, brownout, sensor calibration state.

## Hardware notes

- Display: SSD1306, I2C, 3.3 V only. On classic ESP32: SDA GPIO21, SCL GPIO22. On ESP32-S3: SDA GPIO8, SCL GPIO9 (Arduino defaults; remappable).
- Mount: 3D printed bezel or frame integrated into the body shell slot. PETG.
- The display sits below roof level or flush with the shell cutout; no protrusion that catches on track barriers.
- Weight budget: the 0.9 inch module is ~3 g, negligible against the 150 g target.

## Software notes

- Render loop must not block the 20 Hz agent cycle. Update the display on a slower cadence (e.g. 2-5 Hz) or from a lower-priority task.
- I2C bus shared with other sensors is acceptable; keep transactions short.
- Font: 5x7 or 6x8 bitmap, minimal RAM. Avoid large framebuffers; the SSD1306 has 1 KB of RAM on-chip.
- Status fields are plain text lines; no graphs on v0.

## Open questions

- [ ] Whether the display module's PCB fits the shell thickness or needs a recessed pocket.
- [ ] I2C address conflict if other I2C sensors are added (0x3C default).
- [ ] Whether to keep the display populated on the v1 chassis build or treat it as bring-up only.
