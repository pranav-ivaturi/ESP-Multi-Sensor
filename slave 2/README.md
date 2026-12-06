# ESP Multi Sensor — Slave 2

Slave 2 reads LiDAR #2 (VL53L4CD), PT100 #2 through a MAX31865, and one BNO055 IMU. It does not control a relay.

## Wiring

| Function | ESP32 GPIO |
| --- | --- |
| LiDAR and IMU I²C SDA / SCL | 21 / 22 |
| MAX31865 SCLK / MOSI / MISO (shared) | 18 / 23 / 19 |
| PT100 #2 MAX31865 CS | 15 |
| CAN transceiver TXD / RXD | 5 / 4 |

The LiDAR uses address `0x29`; its XSHUT must be enabled according to the breakout's specifications. The firmware does not drive XSHUT. Configure the BNO055 for I²C and address `0x28` (ADR low); its alternate address `0x29` conflicts with the LiDAR. Check breakout pinouts and logic voltage. I²C pull-ups must be to a compatible 3.3 V rail.

Use regulated, module-compatible supplies, a common ground and 3.3 V-safe ESP32 signals. MAX31865 code assumes a 430 Ω reference resistor, PT100 probe, three-wire configuration and 50 Hz filtering. Match `RTD_REF_OHMS` and `RTD_THREE_WIRE` to the board and probe. GPIO 15 is a boot-strapping pin; ensure the MAX31865 permits normal boot. Use an external 3.3 V-logic CAN transceiver with correct bus termination.

## CAN frames

Standard 11-bit IDs at 250 kbit/s; eight-byte payloads, big-endian. Use the matching Master, Telemetry and Pilot code from this revision.

| ID | Payload |
| --- | --- |
| `0x200` | PT100 #2 signed °C ×100 in bytes 0–1 (invalid `0x8000`); bytes 2–3 invalid; fault byte 4; byte 5 `0xFF`; validity bit 0 in byte 6; sequence low byte 7 |
| `0x201` | LiDAR #2 distance in mm in bytes 0–1 (invalid `0xFFFF`); bytes 2–3 invalid; validity bit 0 in byte 4; byte 5 reserved; sequence bytes 6–7 |
| `0x203` | IMU raw signed X/Y/Z acceleration in bytes 0–5; validity bit 0 in byte 6; sequence low byte 7 |
| `0x204` | IMU raw signed X/Y/Z rotation in bytes 0–5; validity bit 0 in byte 6; sequence low byte 7 |

The BNO055 runs in ACCGYRO mode. Acceleration uses 100 LSB per m/s² and gyroscope uses 16 LSB per degree/s; these scales differ from the previous IMU. Status bits must be checked before using data. Successful SPI communication alone cannot prove a MAX31865 or probe is connected. Sensor initialization is not retried until restart. After a CAN transmission-completion timeout, further transmission is disabled until restart.

## Build and test

From an ESP-IDF v6 terminal, run `idf.py build`, then `idf.py -p COMx flash monitor`. Validate each sensor individually.
