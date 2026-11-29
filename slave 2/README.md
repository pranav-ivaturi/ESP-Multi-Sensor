# ESP Multi Sensor — Slave 2

ESP32-WROOM-32 node for ADS1113 measurements, VL53L4CD ranging, and a fail-safe relay interface. It transmits sensor data and relay status on the shared CAN/TWAI bus, and accepts only validated relay commands from the Master.

## Pins and devices

| Function | ESP32 pins / address | Notes |
| --- | --- | --- |
| I²C | SDA 21, SCL 22 | 400 kHz |
| ADS1113 | `0x48` | ADC input |
| VL53L4CD | `0x29` | ranging sensor on the same I²C bus |
| Relay driver / feedback | GPIO 25 / GPIO 26 | active-high driver; feedback is monitored |
| CAN/TWAI | TX 5, RX 4 | 500 kbit/s; external transceiver required |

Use a 3.3 V-compatible CAN transceiver, common ground, and termination at the two physical bus ends only. Confirm the relay driver and feedback circuitry are electrically compatible with the ESP32.

## CAN protocol

Frames are standard 11-bit Classical CAN with eight-byte, big-endian payloads.

| ID | Direction | Purpose |
| --- | --- | --- |
| `0x200` | transmit | ADS1113 raw value, ADC/input voltage, counter |
| `0x201` | transmit | VL53L4CD distance, sequence, validity status |
| `0x202` | transmit | requested/output/feedback relay state and faults |
| `0x610` | receive | Master relay command; requires magic, checksum, sequence, and trailer |

The relay is kept off until a valid command arrives. Firmware times out a command after 750 ms, checks feedback after its settling interval, and transmits status every 100 ms. Hardware safety interlocks remain required.

## Build and flash

```powershell
idf.py set-target esp32
idf.py build
idf.py -p COMx flash monitor
```

Run in an ESP-IDF v6 environment; replace `COMx` with the board port. Exit with `Ctrl + ]`.
