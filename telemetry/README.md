# ESP Multi Sensor — Telemetry

ESP32-WROOM-32 CAN-to-LoRa bridge. It receives Master-republished CAN telemetry, batches it for a RYLR993 module, and forwards validated Pilot relay keepalives to the Master.

## Connections

| Function | ESP32 pins | Configuration |
| --- | --- | --- |
| CAN/TWAI | TX 5, RX 4 | 500 kbit/s; external CAN transceiver |
| RYLR993 UART2 | TX 17, RX 16 | 9600 baud; Pod address 1, Pilot address 2; firmware log specifies 865 MHz |

Use common ground and a 3.3 V-compatible CAN transceiver. CAN frames are standard 11-bit Classical CAN with eight-byte payloads.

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
