# ESP Multi Sensor — Slave 3

ESP32-WROOM-32 sensor node for two GY-906/MLX90614-style infrared temperature sensors, a VL53L0X range sensor, and an analog pressure input. It publishes data every 100 ms (10 Hz).

## Pins and devices

| Function | ESP32 pins / address | Notes |
| --- | --- | --- |
| I²C bus 0 | SDA 21, SCL 22 | GY-906 #1 (`0x5A`) and VL53L0X (`0x29`) |
| I²C bus 1 | SDA 25, SCL 26 | GY-906 #2 (`0x5A`) |
| Pressure ADC | GPIO 34 | ADC1 channel; never exceed 3.3 V |
| CAN/TWAI | TX 5, RX 4 | 500 kbit/s; external transceiver required |

The two temperature sensors share the same address, so they use separate I²C buses. If the pressure sensor runs above 3.3 V, use a correctly sized divider and common ground.

## CAN protocol

Frames are standard 11-bit Classical CAN with eight-byte, big-endian payloads.

| ID | Payload |
| --- | --- |
| `0x300` | Ambient/object temperatures for both sensors, each `int16` ×100 |
| `0x301` | Range in mm (`uint16`), pressure in Pa (`uint32`), sequence |
| `0x302` | Sensor-validity status bits; remaining bytes are reserved |

Invalid sensor values are `0x8000` for temperature, `0xFFFF` for range, and `0xFFFFFFFF` for pressure.

## Build and flash

```powershell
idf.py set-target esp32
idf.py build
idf.py -p COMx flash monitor
```

Run in ESP-IDF v6 and replace `COMx` with the board port. Exit with `Ctrl + ]`.
