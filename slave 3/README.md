# ESP Multi Sensor — Slave 3

ESP32-WROOM-32 sensor node for two GY-906/MLX90614-style infrared temperature sensors, a VL53L0X range sensor, and an analog pressure input. It publishes data every 100 ms (10 Hz).

The loop delays 100 ms after each cycle; sensor reads and timeouts add to that interval, so the actual rate can be slower than 10 Hz. The software I²C lidar connection must be verified on the physical hardware.

## Pins and devices

| Function | ESP32 pins / address | Notes |
| --- | --- | --- |
| I²C bus 0 | SDA 21, SCL 22 | GY-906 #1 (`0x5A`) |
| I²C bus 1 | SDA 25, SCL 26 | GY-906 #2 (`0x5A`) |
| Software I²C | SDA 18, SCL 19 | VL53L0X (`0x29`), separate bus |
| Pressure ADC | GPIO 34 | ADC1 channel; never exceed 3.3 V |
| CAN/TWAI | TX 5, RX 4 | 500 kbit/s; external transceiver required |

The two temperature sensors share the same address, so they use separate I²C buses. If the pressure sensor runs above 3.3 V, use a correctly sized divider and common ground.

## Wire-by-wire hardware guide

Power down before wiring. GPIO numbers are ESP32 GPIO labels. Use external regulated supplies suitable for the actual modules, with their grounds joined to ESP32 GND. Check breakout power and logic-level specifications; do not connect 5 V logic to the ESP32. Each I²C bus needs suitable pull-ups to its I/O supply; check resistors already fitted to the boards. ESP32 internal pull-ups are enabled, but external ones may be needed.

| From: device pin | To: destination |
| --- | --- |
| GY-906 #1 VCC / VIN | Appropriate regulated sensor supply for that breakout |
| GY-906 #1 GND | Common GND |
| GY-906 #1 SDA | ESP32 GPIO 21 |
| GY-906 #1 SCL | ESP32 GPIO 22 |
| VL53L0X VIN / VCC | Appropriate regulated sensor supply for that breakout |
| VL53L0X GND | Common GND |
| VL53L0X SDA | ESP32 GPIO 18 |
| VL53L0X SCL | ESP32 GPIO 19 |
| GY-906 #2 VCC / VIN | Appropriate regulated sensor supply for that breakout |
| GY-906 #2 GND | Common GND |
| GY-906 #2 SDA | ESP32 GPIO 25 |
| GY-906 #2 SCL | ESP32 GPIO 26 |

Use 3.3 V-compatible I²C levels, even if a breakout accepts 5 V power. The two GY-906 devices must remain on separate buses at `0x5A`. The range sensor uses `0x29`; check its breakout's XSHUT/enable requirements. Firmware does not control an XSHUT or interrupt pin.

The lidar software bus requires pull-ups on both GPIO 18 (SDA) and GPIO 19 (SCL) to 3.3 V. Suitable pull-ups may already be fitted on its breakout; verify before adding more. Do not pull either line to 5 V.

### Pressure sensor and divider

The firmware assumes a 5 V sensor giving 0.5–4.5 V for 0–1 MPa. Confirm your sensor's supply, pinout, range and transfer function before using these values.

| From | To |
| --- | --- |
| Pressure sensor VCC | External regulated 5 V supply positive |
| Pressure sensor GND | 5 V supply ground and ESP32 GND |
| Pressure sensor OUT | One end of a 10 kΩ resistor |
| Other end of 10 kΩ | Junction connected to ESP32 GPIO 34 and one end of a 20 kΩ resistor |
| Other end of 20 kΩ | Common GND |

At 4.5 V the junction is nominally 3.0 V. Check maximum output including faults and tolerances before connecting: GPIO 34 must stay within ESP32 limits. If the sensor's range differs, the firmware calibration must be changed and verified. A successful ADC read does not prove that the pressure sensor is connected or calibrated.

### CAN

ESP32 GPIO 5 → transceiver TXD; transceiver RXD → GPIO 4; transceiver GND → common GND; VCC → transceiver's specified supply. CANH → bus CANH; CANL → bus CANL. Set mode/standby pins as its manufacturer specifies. Use 3.3 V-compatible logic, and 120 Ω across CANH/CANL at each physical bus end only.

## CAN protocol

Frames are standard 11-bit Classical CAN with eight-byte, big-endian payloads.

| ID | Payload |
| --- | --- |
| `0x300` | Ambient/object temperatures for both sensors, each `int16` ×100 |
| `0x301` | Range in mm (`uint16`), pressure in Pa (`uint32`), sequence |
| `0x302` | Sensor-validity status bits; remaining bytes are reserved |

Invalid sensor values are `0x8000` for temperature, `0xFFFF` for range, and `0xFFFFFFFF` for pressure.

## Build and flash

```powershell
idf.py set-target esp32
idf.py build
idf.py -p COMx flash monitor
```

Run in ESP-IDF v6 and replace `COMx` with the board port. Exit with `Ctrl + ]`.
