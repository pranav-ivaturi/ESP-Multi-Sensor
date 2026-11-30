# ESP32 Slave 1

Slave 1 reads one VL53L4CD distance sensor, one PT100 through a MAX31865, and one linear Hall sensor module. All three sensor drivers and CAN logic are contained in `main/main.c`. It sends three standard CAN frames at 500 kbit/s and prints readings over serial. The IMU and second PT100 are no longer used.

## Connections

| Device | ESP32 pins |
| --- | --- |
| VL53L4CD SDA / SCL | GPIO 21 / 22; I²C address 0x29 |
| Hall A0 / D0 | GPIO 34 / 27 |
| MAX31865 CLK / MOSI / MISO / CS | GPIO 18 / 23 / 19 / 15 |
| CAN transceiver TXD / RXD | GPIO 5 / 4 |

Use a regulated 3.3 V supply, common ground and 3.3 V-safe signals. The PT100 setting assumes a 430-ohm reference resistor and three-wire configuration; match `RTD_REF_OHMS` and `RTD_WIRING` to the board and probe. GPIO 15 is a boot-strapping pin. CAN requires a transceiver and appropriate bus termination.

## CAN payloads

All frames contain eight bytes. Multi-byte fields are big-endian. Existing IDs are retained, but their interpretation has changed: **Master, Telemetry and Pilot must be updated before they can correctly display Slave 1 data**.

| ID | Bytes |
| --- | --- |
| 0x100 | 0–1 distance in mm (0xFFFF if unavailable); 2–5 reserved; 6–7 sequence |
| 0x101 | 0–5 reserved; 6–7 Hall analogue ADC value |
| 0x102 | 0–1 signed temperature in °C × 100; 2–3 reserved; 4 Hall digital level; 5 MAX31865 fault; 6 reserved; 7 status |

Status bits: bit 0 LiDAR reading valid, bit 1 Hall ADC read succeeded, bit 2 PT100 reading valid. A zero temperature with bit 2 clear is invalid, not a measurement. The Hall status only indicates that the ESP32 ADC read succeeded; it cannot establish whether the analogue sensor is physically connected. Similarly, SPI setup alone cannot prove that a MAX31865 is present. Check wiring and fault readings on hardware.

The loop waits for a LiDAR reading with a 60 ms timeout and then delays 50 ms, so its actual rate depends on sensor response time. CAN transmission completion does not guarantee that the master decoded the message. A CAN completion timeout disables further transmissions until restart while sensor readings continue. Sensor initialization failures are logged and the other paths continue; initialization is not retried automatically.

## Build and flash

```sh
idf.py set-target esp32
idf.py build
idf.py -p <PORT> flash monitor
```
