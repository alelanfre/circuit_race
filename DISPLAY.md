# Onboard Display: OLED Status Screen

## Concept

A 0.9 inch SSD1306 OLED (128x64) mounted in a slot cut into the Mini 4WD body shell, in the position where a real car would have a panoramic glass roof (the "LUNNO 8" area). The screen acts as the car's dashboard: visible from above while the car runs, no external device required for a quick status check.

## Why

- Mini 4WD scale leaves no room for a physical dashboard.
- The body shell is the only surface that can host a display without adding frontal area or weight in the wrong place.
- Direct visual feedback while racing: connection state, battery, agent latency, at a glance.
- External telemetry (serial/WiFi logs) remains available for deep debugging, but the screen is the on-device source of truth.

## What it shows

- Run state: `idle`, `running` or `stopped`, and the last stop reason (`Button`, `AgentStop`, `AgentTimeout`, `Brownout`).
- Connection status to the Decision API (connected / timeout) (v0: agent rx counters only). Watchdog status: `Fresh` (command received), `Holding` (last speed kept, missed cycles counted), `Ramping` (speed falling to zero), `Expired` (stopped until a physical START).
- Last valid speed command (0-1000) and current PWM duty (0-1023).
- IR sensor readings (line position, per-sensor values) (v0: line position and calibration state).
- Logic battery voltage (1S LiPo via ADC).
- Last round-trip latency to the Decision API (not in v0).
- Fault flags: watchdog `Holding` / `Ramping` / `Expired`, brownout, sensor calibration state.

## Hardware notes

- Display: SSD1306, I2C, 3.3 V only. Project pins on ESP32-S3: SDA GPIO8, SCL GPIO9 (reserved in `firmware/src/pins.rs`, see [pins.md](pins.md)). A classic ESP32 would use GPIO21/22 instead; this project does not use that board for the display.
- Mount: 3D printed bezel or frame integrated into the body shell slot. PETG.
- The display sits below roof level or flush with the shell cutout; no protrusion that catches on track barriers.
- Weight budget: the 0.9 inch module is ~3 g, negligible against the 150 g target.

## Software (implemented, feature `oled`)

Build with `cargo build --release --features oled` (also `--features serial-agent,oled` or `--features wifi-agent,oled`). The default build does not include the display code and leaves GPIO8/9 untouched.

Code:

- `crates/core/src/font.rs`: 5x7 ASCII font for 0x20..=0x7E, hand-made for this project (drawn as 7 rows of 5 pixels in the source, converted to SSD1306 column bytes at compile time; not copied from any font file). Other bytes draw `?`.
- `crates/core/src/display.rs`: `TextFrame`, a 1024-byte frame in SSD1306 page order (8 pages of 128 columns); 8 text rows of 21 characters (6 px cell = 5 px glyph + 1 px gap); `render_status` fills it from a `StatusView`. Host-tested (rows are decoded back to text in the tests).
- `firmware/src/oled.rs`: I2C0 at 400 kHz, `ssd1306` 0.10.0 in basic mode (no `graphics` feature, no embedded-graphics), page addressing.

Status page (one fact per row):

```
RUNNING
stop -
spd 800 duty 818
line -250
cal yes
wd hold 3
bat 3900mV
rx 1234/0 ovr 0
```

`bat --` while the battery sense is not fitted; `line --` while the line is lost or the sensors are not calibrated. `rx` is valid/bad agent lines, `ovr` the control-loop overrun count.

Refresh strategy (the 20 Hz loop must not stall):

- Init once at boot, before the TIMG0 hardware watchdog is armed. No answer: one `oled: not found (...)` log line and the loop runs without the display (measured: the first status line comes 4 ms later than without the feature, `overruns=0`).
- Every 10 cycles (500 ms) the text is rendered into the RAM frame; no bus traffic.
- Every cycle exactly one page goes out: page start + column 0 (two short command writes) and 128 data bytes in 8 writes of 16. About 3.5 ms at 400 kHz; a full screen every 8 cycles (400 ms), so the panel shows each field at most ~0.9 s late.
- Each I2C write has a 5 ms software timeout (a stuck bus cannot hang the loop). The first bus error at run time logs `oled: lost (...)` and disables the display until the next reboot.
- Address: `pins::OLED_I2C_ADDR = 0x3C` (change to 0x3D if the module's address jumper is moved).

## Open questions

- [ ] Whether the display module's PCB fits the shell thickness or needs a recessed pocket.
- [ ] I2C address conflict if other I2C sensors are added (0x3C default).
- [ ] Whether to keep the display populated on the v1 chassis build or treat it as bring-up only.
- [ ] First test with a real panel: picture orientation, contrast, and the measured per-cycle I2C time (expected ~3.5 ms, `overruns=0`).
