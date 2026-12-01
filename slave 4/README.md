# ESP Multi Sensor — Slave 4

Slave 4 reads one analogue pressure sensor and PT100 #5 and #6 through two MAX31865 converters. All sensor and CAN logic is in `main/main.c`; the Hall sensor is no longer used.

## Wiring

| Signal | ESP32 GPIO |
| --- | --- |
| PT100 #5 MAX31865 SCLK / MOSI / MISO / CS | 18 / 23 / 19 / 25 |
| PT100 #6 MAX31865 SCLK / MOSI / MISO / CS | 14 / 13 / 27 / 26 |
| Pressure signal through divider | 34 (ADC1 channel 6) |
| CAN transceiver TXD / RXD | 5 / 4 |

For the pressure test arrangement, connect sensor output through 10 kΩ to GPIO 34, then another 10 kΩ from GPIO 34 to common ground. The divider halves the sensor voltage. Use the specified sensor supply, join grounds, and verify the divided voltage stays within ESP32 input limits before connecting it. The MAX31865 boards use regulated 3.3 V compatible signals. CAN needs a suitable transceiver and bus termination.

The PT100 settings assume 430 Ω reference resistors, four-wire connections and 50 Hz filtering; confirm these match the actual boards, probe wiring and jumpers. `RTD_THREE_WIRE` selects the three-wire configuration if needed.

## Pressure conversion

Pressure is reported invalid until the sensor's transfer function is verified and `PRESSURE_CALIBRATION_CONFIRMED` is set to 1. The serial log still shows the measured sensor voltage.

The code carries over the standalone pressure test's **unverified assumption**: 0.5–4.5 V maps linearly to 0–1 MPa, with 101325 Pa subtracted. Confirm the exact sensor model, range, transfer function and whether it reports gauge or absolute pressure before relying on this conversion. Do not subtract atmospheric pressure from a gauge sensor unless the sensor documentation requires it. A successful ADC reading cannot prove that the sensor is connected or calibrated; validate against a known reference. Readings outside the assumed 0.5–4.5 V range are marked invalid. Calibration failure also marks pressure invalid.

## CAN frames

Standard 11-bit IDs at 500 kbit/s; eight-byte frames, big-endian. The PT100 format at `0x400` is retained, and `0x401` carries pressure. Use the matching Master, Telemetry and Pilot code from this revision.

| ID | Payload |
| --- | --- |
| 0x400 | bytes 0–1 PT100 #5, 2–3 PT100 #6: signed °C ×100, invalid 0x8000; byte 4 validity bits 0 and 1; bytes 5–6 sequence; byte 7 reserved |
| 0x401 | bytes 0–3 signed pressure in Pa, invalid 0x80000000; byte 4 bit 0 validity; bytes 5–6 sequence; byte 7 reserved |

Sensor initialization is not automatically retried. A CAN completion timeout stops subsequent transmissions until restart, while local readings continue. SPI transfer success and a clear fault register cannot prove a converter is physically connected.

## Build

From an ESP-IDF v6 terminal, run `idf.py set-target esp32`, `idf.py build`, and `idf.py -p COMx flash monitor`. Validate each channel on hardware before use.
