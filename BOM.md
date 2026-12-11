# Bill of Materials (BOM)

Estimated costs for the v0 breadboard prototype and the v1 chassis build. Prices are approximate (December 2026) and will be refined as parts are sourced.

## Breadboard prototype (Milestone 1)

| Part | Qty | Est. price | Notes |
| --- | --- | --- | --- |
| ESP32-S3 DevKit (8 MB flash, CP210x USB-UART) | 1 | 5-8 EUR | The one already at home |
| DRV8833 motor driver breakout | 1 | 7 EUR | Adafruit #2448 |
| TCRT5000 IR sensor | 3 | 1 EUR | Start with 3 |
| Tactile button | 1 | 0.5 EUR | Pin-to-ground START/STOP |
| Status LED + resistor | 1 | 0.5 EUR | Optional: the DevKit has an onboard RGB LED on GPIO48 |
| Breadboard + jumper wires | 1 | 5 EUR | |
| AA battery holder (stock) | 1 | 0 EUR | Reused from Mini 4WD |
| **Total prototype** | | **~20 EUR** | |

## v1 chassis build (Milestone 5)

| Part | Qty | Est. price | Notes |
| --- | --- | --- | --- |
| Tamiya Mini 4WD kit (VZ chassis) | 1 | 15-25 EUR | Recycled or new |
| ESP32-S3 (production) | 1 | 6 EUR | |
| DRV8833 driver | 1 | 7 EUR | |
| TCRT5000 x3 (or x5) | 3-5 | 1-2 EUR | |
| 1S LiPo 300-500mAh | 1 | 8-12 EUR | Logic rail |
| Buck-boost regulator 3.3V | 1 | 3 EUR | |
| HC-SR04 ultrasonic module | 1 | 2-3 EUR | Front obstacle detection, trigger GPIO14 / echo GPIO15 |
| Resistive divider 1k/2k | 1 | 0.1 EUR | 5V echo to 3.3V for ESP32-S3 input |
| 3D printed plate + bumper | 1 | 2-5 EUR | PETG filament |
| ToF sensor (VL53L0X) | 1 | 6 EUR | Optional alternative to HC-SR04 |
| Wiring, heat shrink, standoffs | 1 | 3 EUR | |
| **Total v1** | | **~57-75 EUR** | |

## Not included

- Decision API hosting costs (cloud function, likely free tier).
- 3D printer (assumed available, e.g. the 3D UP in Varese).
- Tools: soldering iron, multimeter.

## Open questions

- [ ] Source alkalines vs rechargeable NiMH for the motor pack.
- [ ] Whether the 1S LiPo needs a protection board (BMS).
