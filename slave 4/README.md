# ESP Multi Sensor — Slave 4

ESP32-WROOM-32 node for two PT100 RTDs through MAX31865 interfaces and one analog Hall sensor. It publishes both frames every 500 ms.

## Pins and devices

| Function | ESP32 pins | Notes |
| --- | --- | --- |
| MAX31865 #1 SPI | SCK 18, MOSI 23, MISO 19, CS 25 | PT100, 4-wire, 430 Ω reference |
| MAX31865 #2 SPI | SCK 14, MOSI 13, MISO 27, CS 26 | PT100, 4-wire, 430 Ω reference |
| Hall analog | GPIO 34 | ADC input; averaged over 16 samples |
| CAN/TWAI | TX 5, RX 4 | 500 kbit/s; external transceiver required |

Sensor power must come from the specified external regulated sensor supply, with its ground connected to ESP32 ground. Never apply more than 3.3 V to GPIO 34. Use a 3.3 V-compatible CAN transceiver and terminate only the two ends of the CAN bus.

## CAN protocol

Standard 11-bit Classical CAN, eight-byte frames, big-endian fields.

| ID | Payload |
| --- | --- |
| `0x400` | RTD1/RTD2 temperatures (`int16` ×100), validity status, sequence, reserved |
| `0x401` | Hall raw ADC, Hall mV, validity status, sequence, reserved |

## Build and flash

```powershell
idf.py set-target esp32
idf.py build
idf.py -p COMx flash monitor
```

Run in ESP-IDF v6; replace `COMx` with the board port and use `Ctrl + ]` to exit.
