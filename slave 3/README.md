# ESP Multi Sensor — Slave 3

This ESP32 node reads PT100 #3 and #4 through two MAX31865 converters and two Hall sensor modules. All sensor and CAN code is in `main/main.c`. The former infrared temperature sensors, LiDAR and pressure input are no longer used.

## Wiring

| Connection | ESP32 GPIO |
| --- | --- |
| MAX31865 SCLK / MOSI / MISO (shared) | 18 / 23 / 19 |
| PT100 #3 MAX31865 CS | 15 |
| PT100 #4 MAX31865 CS | 13 |
| Hall #1 A0 / D0 | 34 / 27 |
| Hall #2 A0 / D0 | 35 / 26 |
| CAN transceiver TXD / RXD | 5 / 4 |

Power modules from a regulated 3.3 V supply with common ground; all ESP32 inputs must be 3.3 V compatible. GPIO 15 is a boot-strapping pin. Both MAX31865 boards share SPI signals but must have separate chip selects. The code assumes PT100 probes, 430 Ω reference resistors, three-wire configuration and 50 Hz filtering. Check the actual reference resistors and board jumpers; change `RTD_REF_OHMS` and `RTD_THREE_WIRE` to match the hardware. Use a compatible CAN transceiver and terminate the two ends of the bus.

## CAN protocol

Standard 11-bit IDs at 500 kbit/s; all frames contain eight bytes and multi-byte values are big-endian. **The payloads have changed: Master, Telemetry and Pilot must be updated before they can decode these frames.**

| ID | Payload |
| --- | --- |
| 0x300 | bytes 0–1 PT100 #3, 2–3 PT100 #4 (signed °C ×100, invalid 0x8000); bytes 4–5 fault registers; bytes 6–7 sequence |
| 0x301 | bytes 0–1 Hall #1 A0, 2–3 Hall #2 A0 (raw ADC, invalid 0xFFFF); bytes 4–5 D0 levels; bytes 6–7 sequence |
| 0x302 | byte 0 status: bits 0–1 temperatures valid, bits 2–3 ADC reads valid, bit 4 digital inputs configured; bytes 1–5 reserved, bytes 6–7 sequence |

An ADC read or GPIO setup succeeding does not prove the Hall module is connected. SPI transfers and a clear fault register cannot reliably prove a MAX31865 is physically present. Check the actual wiring and readings. Sensor initialization is not automatically retried. A CAN completion timeout stops further CAN transmissions until restart, while local readings continue.

## Build and test

In an ESP-IDF v6 terminal run `idf.py set-target esp32`, `idf.py build`, then `idf.py -p COMx flash monitor`. Check wiring and validate both channels individually before relying on readings.
