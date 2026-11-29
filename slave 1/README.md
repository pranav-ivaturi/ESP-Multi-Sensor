# ESP32 Slave 1 — full multi-sensor firmware

Slave 1 keeps the complete production sensor layout active:

- ICM-42688 IMU (I²C)
- HW-484 Hall sensor, A0 and D0
- MAX31865 + PT100 #1 (SPI, CS GPIO 15)
- MAX31865 + PT100 #2 (SPI, CS GPIO 13)
- CAN/TWAI telemetry at 500 kbit/s

## Missing-hardware behavior

Every subsystem starts independently. A failed IMU, Hall, SPI/MAX31865, PT100 probe, or CAN setup is logged as unavailable while the rest of the node continues running.

- Missing or faulty PT100 probes are shown as `PT100-1:DISCONNECTED` or `PT100-2:DISCONNECTED`; their CAN temperature fields are set to zero and the status bits are clear.
- The MAX31865 interface boards are still initialized independently so a second board can simply be connected later.
- CAN is always initialized and frames are sent when a transceiver and another bus node are present. Without them, serial data continues and CAN reports an error/disconnected condition.
- Live IMU and Hall readings continue regardless of RTD or CAN state.

## Pin map

| Function | GPIO |
|---|---:|
| ICM-42688 SDA / SCL | 21 / 22 |
| Hall A0 / D0 | 34 / 27 |
| MAX31865 CLK / MOSI / MISO | 18 / 23 / 19 |
| MAX31865 #1 CS / #2 CS | 15 / 13 |
| CAN TX / RX | 5 / 4 |

All sensors require a common ground and 3.3 V-safe signal levels. GPIO 15 is a boot-strapping pin; disconnect its CS lead while resetting if it prevents boot.

## Example serial output

```text
#42 | A:12,-8,2041 | G:3,-1,0 | PT100-1:DISCONNECTED (F:0x68) | PT100-2:DISCONNECTED (F:0xFF) | Hall:1902 (+2) D0:1 | IMU:ok Hall:ok CAN:DISCONNECTED
```

When a PT100 is connected and fault-free its status becomes `connected`; its CAN temperature field contains Celsius × 100. CAN reports `ok` only when all three frames queue successfully.

## Build

```bash
idf.py set-target esp32
idf.py build
idf.py -p <PORT> flash monitor
```
