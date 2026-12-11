# Pin Map (ESP32-S3)

Board: ESP32-S3 (rev v0.2, 8 MB flash, CP210x USB-UART bridge on UART0).

`firmware/src/pins.rs` is the single source of truth. This file mirrors it: when one changes, change the other in the same commit.

## Assigned pins

| GPIO | Role | Direction / peripheral | Status | Why this pin / notes | Rust constant |
|------|------|------------------------|--------|----------------------|---------------|
| 11 | DRV8833 AIN1 (motor speed) | Output, LEDC PWM 20 kHz, 10-bit | used v0 | Plain digital pin, no boot function. | `MOTOR_PWM_GPIO` |
| 12 | DRV8833 AIN2 (held LOW) | Output, digital | used v0 | Forward-only drive: AIN1 = PWM, AIN2 = 0. The DRV8833 has internal pull-downs, so the motor stays off during reset. | `MOTOR_DIR_GPIO` |
| 13 | START/STOP button to GND | Input, internal pull-up, active low | used v0 | Single button; goes through the input mapping layer, sampled every 50 ms. While running, STOP acts on the first LOW sample (no debounce); START is debounced (`DEBOUNCE_MS = 30`, hold about 100 ms). See SOFTWARE.md. | `BUTTON_GPIO` |
| 4 | IR sensor left | ADC1_CH3 | used v0 | ADC1 only (see below). | `IR_GPIOS[0]` |
| 5 | IR sensor center | ADC1_CH4 | used v0 | ADC1 only. | `IR_GPIOS[1]` |
| 6 | IR sensor right | ADC1_CH5 | used v0 | ADC1 only. | `IR_GPIOS[2]` |
| 1 | IR sensor far left (5-sensor bumper) | ADC1_CH0 | reserved | Added when the bumper grows from 3 to 5 sensors. | (none yet) |
| 2 | IR sensor far right (5-sensor bumper) | ADC1_CH1 | reserved | Same as above. | (none yet) |
| 7 | Logic battery sense via 2:1 divider | ADC1_CH6, 11 dB, curve calibration | reserved (code ready) | Read by `AnalogInputs` (same ADC1 driver as the IR sensors) only when `BATTERY_SENSE_FITTED = true`; while `false` the pin is never configured, because a floating ADC pin reads garbage. Readings outside 2500..=4500 mV report "unknown". | `BATTERY_SENSE_GPIO` |
| 10 | Spare analog input | ADC1_CH9 | spare | Unassigned, but reserved in code so nothing takes it silently. | `SPARE_ADC_GPIO` |
| 8 | I2C0 SDA, SSD1306 OLED | I2C0, 400 kHz, internal pull-up | feature `oled` | Untouched without the feature. See [DISPLAY.md](DISPLAY.md). | `OLED_SDA_GPIO` |
| 9 | I2C0 SCL, SSD1306 OLED | I2C0, 400 kHz, internal pull-up | feature `oled` | Same as above. OLED address `OLED_I2C_ADDR = 0x3C`. | `OLED_SCL_GPIO` |
| 14 | HC-SR04 trigger | Output, digital | used v1, off until `ULTRASONIC_FITTED` | 10 us pulse starts ranging. Plain digital pin, no boot function. Not configured while `ULTRASONIC_FITTED = false`. | `ULTRASONIC_TRIG_GPIO` |
| 15 | HC-SR04 echo | Input, digital, pull-down | used v1, off until `ULTRASONIC_FITTED` | Echo pulse width proportional to distance (typ. 58 us/cm). Resistive divider 1k/2k from 5V module to 3.3V. | `ULTRASONIC_ECHO_GPIO` |
| 48 | Onboard WS2812 RGB LED | Output | reserved, not driven | Possible status LED later. | `STATUS_LED_GPIO` |
| 43 | UART0 TX (U0TXD) to CP210x | Output, UART0 | used (logs/flashing) | esp-println log output; never wire anything else to it. | (none) |
| 44 | UART0 RX (U0RXD) from CP210x | Input, UART0 | used only with `serial-agent` | Receives `C {Command}` lines from the PC serial bridge over the CP210x link; in other builds it is not taken. Never wire anything else to it. | `UART0_RX_GPIO` |

Sensor count in v0: `IR_SENSOR_COUNT = 3`, `IR_GPIOS = [4, 5, 6]` (left to right).

## Non-GPIO peripherals

| Peripheral | Role | Build |
|------------|------|-------|
| TIMG0 (MWDT) | Hardware motor watchdog, 200 ms | all |
| SYSTIMER | esp-hal time base (`Instant`) | all |
| LEDC timer 0 / channel 0 | Motor PWM | all |
| ADC1 | IR sensors (+ battery sense when fitted) | all |
| I2C0 | SSD1306 status OLED | `oled` |
| UART0 | Logs (TX GPIO43); serial agent RX GPIO44 | all / `serial-agent` |
| TIMG1 timer 0 | esp-rtos scheduler tick and embassy-time alarm | `wifi-agent` |
| FROM_CPU_INTR0 / FROM_CPU_INTR1 | esp-rtos context switch, core 0 / core 1 | `wifi-agent` |
| CPU_CTRL | Starts core 1 (network stack) | `wifi-agent` |
| WIFI | Station radio | `wifi-agent` |

The WiFi build uses no extra GPIO. These peripherals are taken in `firmware/src/pins.rs` (`WifiPeripherals`).

## Avoided pins

| GPIO | Reason |
|------|--------|
| 0, 3, 45, 46 | Strapping pins: their level at reset selects boot mode / voltages. |
| 19, 20 | Native USB D- / D+. |
| 26-37 | Internal flash and PSRAM. |
| 39-42 | JTAG. |
| 43, 44 | UART0 TX/RX: CP210x bridge used for logs and flashing. Not free for wiring; the only firmware use is GPIO44 as UART0 RX in the `serial-agent` build (see Assigned pins). |

## ADC1-only rule

All analog inputs use ADC1 (GPIO1-10). ADC2 cannot be read while WiFi is active, and the Decision API link (Milestone 4) needs WiFi.

## Magic numbers

- Motor PWM 20 kHz: above the audible range, so the motor does not whine.
- 10-bit duty resolution: duty max is 1023 (`MOTOR_DUTY_MAX`); speed 0..=1000 from the core is scaled to it.
- IR ADC: 12-bit (`ADC_RAW_MAX = 4095`), 11 dB attenuation, the widest input range (roughly 0-3.1 V on the ESP32-S3), to cover the sensor output swing.
- Battery sense: 11 dB attenuation, esp-hal `AdcCalCurve` (pin mV), x2 for the divider (`DIVIDER_RATIO`), plausible range 2500..=4500 mV for a 1S cell (`crates/core/src/battery.rs`).
- OLED: I2C 400 kHz (SSD1306 maximum), 5 ms software timeout per write, address 0x3C (0x3D with the module's address jumper moved).
- HC-SR04: trigger pulse 10 us; echo 58 us/cm round trip (0.1715 mm/us one way, speed of sound ~343 m/s); firmware range 20..=2000 mm (`ultrasonic::MIN_RANGE_MM` / `MAX_RANGE_MM`), so the echo window is 12 ms (`ECHO_TIMEOUT_US`) and the rise wait 1 ms; module max is 4 m, not used. Echo arrives at 5V from the module: divide with 1k series + 2k to GND before GPIO15 (about 3.3 V at the pin).
- `IR_INVERT_RAW = false`: the core expects the raw value to rise over the line. Not verified yet; flip it after the bench test if the module reads lower over the black line.

## Wiring notes

- DRV8833 VM comes from the motor battery.
- Motor battery, logic battery and ESP32 GND must share a common ground. This is mandatory.
- Button between GPIO13 and GND (no external resistor, the internal pull-up is used).
- HC-SR04 VCC to 5V logic rail, GND common, TRIG to GPIO14, ECHO through 1k/2k divider to GPIO15.
- Never wire anything to the avoided pins above (GPIO43/44 stay connected only to the onboard CP210x).
