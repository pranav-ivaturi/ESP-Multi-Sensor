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

## Wire-by-wire hardware guide

Disconnect power before wiring. Use the external regulated 3.3 V sensor supply specified by the project and join its ground to ESP32 GND. GPIO numbers are ESP32 GPIO labels. Check the actual breakout pin labels and voltage ratings before connecting.

| From: breakout pin | To: destination for board 1 | To: destination for board 2 |
| --- | --- | --- |
| MAX31865 VIN / VCC | External 3.3 V supply | External 3.3 V supply |
| MAX31865 GND | Common GND | Common GND |
| CLK / SCK | ESP32 GPIO 18 | ESP32 GPIO 14 |
| SDI / MOSI | ESP32 GPIO 23 | ESP32 GPIO 13 |
| SDO / MISO | ESP32 GPIO 19 | ESP32 GPIO 27 |
| CS | ESP32 GPIO 25 | ESP32 GPIO 26 |

These are separate SPI buses. Connect PT100 probe 1 to board 1's RTD terminals and probe 2 to board 2's RTD terminals. The code expects **four-wire PT100** probes and a **430 Ω reference resistor** on each board. Set each board's jumpers for four-wire operation and connect its four probe leads as shown in that exact breakout's documentation. Terminal names, solder jumpers and probe colours vary; identify the paired leads and do not guess. Different wire counts or reference resistors require matching firmware changes.

| From: Hall sensor | To: destination |
| --- | --- |
| VCC | External supply specified for that exact sensor |
| GND | Sensor supply ground and ESP32 GND |
| Analog OUT / A0 | ESP32 GPIO 34 |

The analog output must remain within the ESP32 input limits including at supply extremes. Check the sensor model and its output voltage; do not assume a 5 V sensor is safe. Its digital output, if present, is not used by this firmware.

**CAN:** ESP32 GPIO 5 → transceiver TXD; transceiver RXD → GPIO 4; transceiver GND → common GND; VCC → its specified supply. CANH → bus CANH; CANL → bus CANL. Use a 3.3 V-logic-compatible transceiver, set its mode pins per its documentation, and fit 120 Ω across CANH/CANL only at each physical end of the bus.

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
