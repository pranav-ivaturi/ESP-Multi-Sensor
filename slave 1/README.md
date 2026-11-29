# ESP32 Slave 1 — temporary sensor test firmware

This is a temporary, non-CAN firmware configuration for testing the hardware currently fitted to Slave 1:

- ICM-42688 IMU over I²C
- HW-484 Hall-effect sensor (analog A0 and digital D0)
- One MAX31865 RTD interface board over SPI
- No PT100 probe
- No CAN transceiver or CAN bus

It prints live IMU and Hall readings at 20 Hz. It configures one MAX31865 and verifies its configuration register, but it **never converts or reports a temperature** while no PT100 is connected. An RTD fault is expected with the RTD input open and is shown only as a fault byte.

## Temporary behavior

- CAN initialization and transmission are disabled.
- The second MAX31865 and its GPIO 13 chip-select are not used.
- Each hardware block initializes independently. An I²C, SPI, ADC, GPIO, or sensor setup failure is logged and the remaining tests continue.
- A MAX31865 is reported usable only after its configuration can be read back as expected; SPI setup alone is not presented as a temperature result.

## Pin map

| Function | ESP32 GPIO |
|---|---:|
| ICM-42688 SDA | 21 |
| ICM-42688 SCL | 22 |
| HW-484 A0 | 34 |
| HW-484 D0 | 27 |
| MAX31865 CLK | 18 |
| MAX31865 MOSI / SDI | 23 |
| MAX31865 MISO / SDO | 19 |
| MAX31865 CS | 15 |

Power every connected sensor from a regulated 3.3 V supply and join its ground to ESP32 GND. GPIO 15 is an ESP32 boot-strapping pin; if wiring it to MAX31865 CS prevents booting, disconnect that wire during reset and investigate the module wiring before continuing.

## Expected serial output

Startup reports each independent initialization result. With all three boards connected, representative output is:

```text
I (...) SLAVE1: ICM-42688 ready
I (...) SLAVE1: MAX31865 configured (config 0xD1); PT100 temperature disabled
I (...) SLAVE1: Hall sensor ready (A0 on GPIO34, D0 on GPIO27)
I (...) SLAVE1: CAN: disabled for temporary sensor testing
I (...) SLAVE1: PT100: not connected; temperature conversion disabled
I (...) SLAVE1: #1 | A:120,-45,16380 | G:12,-8,3 | Hall:1842 (-58) D0:0 | IMU:ok Hall:ok MAX31865:ok fault:0x68 | PT100:N/A | CAN:DISABLED
```

The actual numeric values and the MAX31865 fault byte depend on the connected hardware. `PT100:N/A` is intentional: no temperature can be validated without a probe.

## Build and flash

Use ESP-IDF 5.5 or newer from this directory:

```bash
idf.py set-target esp32
idf.py build
idf.py -p <PORT> flash monitor
```

Replace `<PORT>` with the board's serial port, such as `COM5`. The project remains a single-source-file application: `main/main.c`.

## Returning to the full node

This version is deliberately for bench testing. Restore a version with two PT100 boards and CAN only after the individual sensors, probe wiring, and CAN transceiver have been tested.
