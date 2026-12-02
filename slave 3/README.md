# ESP Multi Sensor — Slave 3

This ESP32 node reads PT100 #3 and #4 through two MAX31865 converters and one Hall sensor, system-wide Hall #2. All sensor and CAN code is in `main/main.c`.

PT100 test mode is currently enabled: the serial log shows simulated 25 °C and 30 °C. No PT100 converters are initialized. CAN temperature fields are deliberately marked invalid, and status frame `0x302` byte 1 bits 0 and 1 indicate simulation, so existing receivers do not treat test values as real measurements. Set `SIMULATE_PT100` to 0 and rebuild when the real probes and converters are fitted.

## Wiring

| Connection | ESP32 GPIO |
| --- | --- |
| MAX31865 SCLK / MOSI / MISO (shared) | 18 / 23 / 19 |
| PT100 #3 MAX31865 CS | 15 |
| PT100 #4 MAX31865 CS | 13 |
| Hall #2 A0 / D0 | 34 / 27 |
| CAN transceiver TXD / RXD | 5 / 4 |

Power modules from a regulated 3.3 V supply with common ground; all ESP32 inputs must be 3.3 V compatible. GPIO 15 is a boot-strapping pin. Both MAX31865 boards share SPI signals but must have separate chip selects. The code assumes PT100 probes, 430 Ω reference resistors, three-wire configuration and 50 Hz filtering. Check the actual reference resistors and board jumpers; change `RTD_REF_OHMS` and `RTD_THREE_WIRE` to match the hardware. Use a compatible CAN transceiver and terminate the two ends of the bus.

## CAN protocol

Standard 11-bit IDs at 500 kbit/s; all frames contain eight bytes and multi-byte values are big-endian. Use the matching Master, Telemetry and Pilot code from this revision.

| ID | Payload |
| --- | --- |
| 0x300 | bytes 0–1 PT100 #3, 2–3 PT100 #4 (signed °C ×100, invalid 0x8000); bytes 4–5 fault registers; bytes 6–7 sequence |
| 0x301 | bytes 0–1 Hall #2 A0 (raw ADC, invalid 0xFFFF); bytes 2–3 invalid; byte 4 D0 level, byte 5 reserved; bytes 6–7 sequence |
| 0x302 | byte 0 status: bits 0–1 real temperatures valid, bit 2 ADC read valid, bit 4 digital input configured; byte 1 bits 0–1 simulated PT100s; bytes 2–5 reserved, bytes 6–7 sequence |

The loop targets one reading per second. An ADC read or GPIO setup succeeding does not prove the Hall module is connected. SPI transfers and a clear fault register cannot reliably prove a MAX31865 is physically present. Check the actual wiring and readings. Sensor initialization is not automatically retried. A CAN completion timeout stops further CAN transmissions until restart, while local readings continue.

## Build and test

Install a complete ESP-IDF v6 toolchain and open its ESP-IDF terminal. From this folder run `idf.py build`, then `idf.py -p COMx flash monitor` after identifying the board's port. The project targets the original ESP32 and builds only its required components. Check wiring and validate both channels individually before relying on readings.
