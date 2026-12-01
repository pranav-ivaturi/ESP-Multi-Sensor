# ESP Multi Sensor — Slave 2

Slave 2 reads LiDAR #2 (VL53L4CD), PT100 #2 through a MAX31865, and one ICM-42688-P IMU. Existing relay control is retained.

## Wiring

| Function | ESP32 GPIO |
| --- | --- |
| LiDAR and IMU I²C SDA / SCL | 21 / 22 |
| MAX31865 SCLK / MOSI / MISO (shared) | 18 / 23 / 19 |
| PT100 #2 MAX31865 CS | 15 |
| Relay driver / feedback | 25 / 26 |
| CAN transceiver TXD / RXD | 5 / 4 |

The single LiDAR uses its default 7-bit address `0x29`; its XSHUT must be held enabled according to the breakout's specifications. The firmware does not drive XSHUT. The IMU uses `0x68` (AD0 low); adjust `IMU_ADDRESS` if its board selects `0x69`. Check the actual breakout pinouts and logic voltage. I²C pull-ups must be to a compatible 3.3 V rail.

For the pictured QCIoT-ICM42688P board, TDK specifies J3 jumpers 9–10, 11–12, 13–14 and 15–16 fitted for I²C, with 1–2, 3–4, 5–6 and 7–8 open. Verify address selection and connector orientation in the [TDK board manual](https://invensense.tdk.com/wp-content/uploads/2024/10/AN-000493-QCIoT-ICM42688P-Evaluation-Board-Manual-v1.0.pdf) before wiring.

Use regulated, module-compatible supplies, a common ground and 3.3 V-safe ESP32 signals. MAX31865 code assumes 430 Ω reference resistors, PT100 probes, three-wire configuration and 50 Hz filtering. Match `RTD_REF_OHMS` and `RTD_THREE_WIRE` to the boards and probes. GPIO 15 is a boot-strapping pin. Use an external 3.3 V-logic CAN transceiver with correct bus termination. The relay output drives a compatible external driver, never a coil directly; GPIO 26 requires a defined, isolated 3.3 V-compatible feedback signal. Use independent hardware safety interlocks.

## CAN frames

Standard 11-bit IDs at 500 kbit/s; eight-byte payloads, big-endian. Use the matching Master, Telemetry and Pilot code from this revision.

| ID | Payload |
| --- | --- |
| `0x200` | PT100 #2 signed °C ×100 in bytes 0–1 (invalid `0x8000`); bytes 2–3 invalid; fault byte 4; byte 5 `0xFF`; validity bit 0 in byte 6; sequence low byte 7 |
| `0x201` | LiDAR #2 distance in mm in bytes 0–1 (invalid `0xFFFF`); bytes 2–3 invalid; validity bit 0 in byte 4; byte 5 reserved; sequence bytes 6–7 |
| `0x203` | IMU raw signed X/Y/Z acceleration in bytes 0–5; validity bit 0 in byte 6; sequence low byte 7 |
| `0x204` | IMU raw signed X/Y/Z rotation in bytes 0–5; validity bit 0 in byte 6; sequence low byte 7 |
| `0x202` | Existing relay status |
| `0x610` | Existing validated relay command received from Master |

IMU values are raw sensor counts, not calibrated physical units. Status bits must be checked before using data. Successful SPI communication alone cannot prove a MAX31865 or probe is connected. Sensor initialization is not retried until restart. CAN transmission is serialized between sensor and relay tasks; after a transmission-completion timeout, further transmission is disabled until restart, while the relay control task continues its local timeout handling.

## Build and test

From an ESP-IDF v6 terminal, run `idf.py build`, then `idf.py -p COMx flash monitor`. Validate each sensor and test the relay with suitable independent safeguards.
