# ESP Multi Sensor — Telemetry

ESP32-WROOM-32 CAN-to-LoRa bridge. It receives Master-republished CAN telemetry, batches it for a RYLR993 module, and forwards validated Pilot relay keepalives to the Master.

## Connections

| Function | ESP32 pins | Configuration |
| --- | --- | --- |
| CAN/TWAI | TX 5, RX 4 | 500 kbit/s; external CAN transceiver |
| RYLR993 UART2 | TX 17, RX 16 | 9600 baud; Pod address 1, Pilot address 2; firmware log specifies 865 MHz |

Use common ground and a 3.3 V-compatible CAN transceiver. CAN frames are standard 11-bit Classical CAN with eight-byte payloads.

## Wire-by-wire hardware guide

Disconnect power before wiring. GPIO numbers refer to ESP32 GPIO labels. Check the actual transceiver and radio carrier pinouts, supply requirements and logic levels.

| From | To | Purpose |
| --- | --- | --- |
| ESP32 GPIO 5 | CAN transceiver TXD / D | CAN transmit logic |
| CAN transceiver RXD / R | ESP32 GPIO 4 | CAN receive logic |
| CAN transceiver GND | ESP32 GND and appropriate bus reference ground | Ground |
| CAN transceiver VCC | Supply specified for that transceiver | Power |
| CAN transceiver CANH | Shared CAN bus CANH | CAN high |
| CAN transceiver CANL | Shared CAN bus CANL | CAN low |
| ESP32 GPIO 17 (UART TX) | Radio RX / RXD | Commands to radio |
| Radio TX / TXD | ESP32 GPIO 16 (UART RX) | Responses from radio |
| Radio GND | ESP32 GND and radio supply ground | Ground |
| Radio VCC / supply pin | Correct regulated supply for the exact module/carrier | Radio power |
| Radio antenna connector | Suitable antenna for the configured frequency | RF link |
| ESP32 USB | Computer USB | Flashing and serial monitoring |

Use a CAN transceiver with 3.3 V-compatible logic; set its mode/standby pins according to its documentation. Terminate the shared CAN pair with 120 Ω at each physical end only, accounting for any existing termination. The bus runs at 500 kbit/s.

The radio UART is 9600 baud, with TX wired to RX in each direction. Verify 3.3 V-compatible UART levels and the radio carrier's power, reset and enable requirements, and attach an appropriate antenna before transmission. Configure Telemetry radio address 1 and Pilot address 2 with matching network, frequency and radio parameters. The application sends AT commands but does not establish all radio settings; verify the actual configuration on both radios. Its log mentions 865 MHz, which does not by itself configure or verify the radio frequency.

## Protocol

The bridge accepts only Master telemetry IDs `0x500`–`0x50A`. It transmits up to four frames in this LoRa payload:

```text
LM1,SEQ,COUNT,CAN_ID,LENGTH,DATA_HEX[,CAN_ID,LENGTH,DATA_HEX...]*CRC
```

`CRC` is CRC-16/CCITT-FALSE over the text before `*`. Valid relay controls must arrive from LoRa address 2 as `LC1,SEQ,STATE*CRC`, with `STATE` `0` or `1`. Malformed, duplicate, stale, or checksum-invalid commands are ignored; accepted commands become CAN ID `0x600` for the Master.

## Build and flash

```powershell
idf.py set-target esp32
idf.py build
idf.py -p COMx flash monitor
```

Run in ESP-IDF v6 and replace `COMx` with the board port. The bridge does transmit on CAN; it is not a listen-only node.
