# ESP Multi Sensor — Slave 1

ESP32-WROOM-32 sensor node for an ICM-42688 IMU, two MAX31865/PT100 channels, and analog/digital Hall sensing. It publishes measurements to the shared CAN/TWAI bus every 50 ms (20 Hz).

## Pins and buses

| Function | ESP32 pins | Notes |
| --- | --- | --- |
| ICM-42688 I²C | SDA 21, SCL 22 | 400 kHz; address `0x68` |
| MAX31865 #1 SPI | SCK 18, MOSI 23, MISO 19, CS 15 | PT100 input |
| MAX31865 #2 SPI | SCK 18, MOSI 23, MISO 19, CS 13 | PT100 input |
| Hall analog / digital | GPIO 34 / GPIO 27 | GPIO 34 is ADC1 channel 6 |
| CAN/TWAI | TX 5, RX 4 | 500 kbit/s; external transceiver required |

Do not drive GPIO 34 above 3.3 V. Use a 3.3 V-compatible CAN transceiver, shared ground, and 120 Ω termination only at both physical bus ends.

## CAN protocol

All frames are standard 11-bit Classical CAN, eight bytes, and big-endian.

| ID | Payload |
| --- | --- |
| `0x100` | ICM acceleration X/Y/Z (`int16`) and sequence (`uint16`) |
| `0x101` | ICM gyroscope X/Y/Z (`int16`) and Hall ADC (`uint16`) |
| `0x102` | Two temperatures ×100 (`int16`), Hall digital state, two RTD faults, status |

## Build and flash

From this directory in an ESP-IDF v6 environment:

```powershell
idf.py set-target esp32
idf.py build
idf.py -p COMx flash monitor
```

Replace `COMx` with the board port. `Ctrl + ]` exits the monitor. Build success does not verify sensors or CAN hardware.
