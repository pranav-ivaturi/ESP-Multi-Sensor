# ESP Multi Sensor — Telemetry

ESP32-WROOM-32 CAN-to-LoRa bridge. It receives Master-republished CAN telemetry and batches it for a RYLR993 module.

## Connections

| Function | ESP32 pins | Configuration |
| --- | --- | --- |
| CAN/TWAI | TX 5, RX 4 | 250 kbit/s; external CAN transceiver |
| RYLR993 UART2 | TX 17, RX 16 | 9600 baud; Pod address 1, Pilot address 2; firmware log specifies 865 MHz |

Use common ground and a 3.3 V-compatible CAN transceiver. CAN frames are standard 11-bit Classical CAN with eight-byte payloads.

## Wire-by-wire hardware guide

Disconnect power before wiring. GPIO numbers refer to ESP32 GPIO labels. Check the CAN transceiver's pinout and supply requirements.

| From | To | Purpose |
| --- | --- | --- |
| ESP32 GPIO 5 | CAN transceiver TXD / D | CAN transmit logic |
| CAN transceiver RXD / R | ESP32 GPIO 4 | CAN receive logic |
| CAN transceiver GND | ESP32 GND and appropriate bus reference ground | Ground |
| CAN transceiver VCC | Supply specified for that transceiver | Power |
| CAN transceiver CANH | Shared CAN bus CANH | CAN high |
| CAN transceiver CANL | Shared CAN bus CANL | CAN low |
| ESP32 USB | Computer USB | Flashing and serial monitoring |

Use a CAN transceiver with 3.3 V-compatible logic; set its mode/standby pins according to its documentation. Terminate the shared CAN pair with 120 Ω at each physical end only, accounting for any existing termination. The bus runs at 250 kbit/s.

### RYLR993_Lite LoRa wiring

| RYLR993_Lite evaluation board | ESP32 connection | Purpose |
| --- | --- | --- |
| Pin 1 — VDD | Regulated 3.3 V | Radio power; never connect to 5 V |
| Pin 2 — NRST | Leave unconnected | Optional active-low reset; firmware does not use it |
| Pin 3 — RXD | GPIO 17 | ESP32 UART2 TX to radio RX |
| Pin 4 — TXD | GPIO 16 | Radio TX to ESP32 UART2 RX |
| Pin 5 — GND | GND | Common ground |
| Antenna connector | Suitable antenna | Attach before transmission |

The board accepts 3.0–3.6 V. Use a regulated 3.3 V supply capable of at least 200 mA; the radio draws approximately 140 mA transmitting at +22 dBm. The ESP32 and radio use 3.3 V UART logic. With the antenna connector at the top and the five-pin header on the left, pin 5 (GND) is uppermost and pin 1 (VDD) is lowermost. See the [REYAX datasheet](https://www.reyax.com/upload/products_download/download_file/RYLR993_Lite.pdf) for the board pin diagram and specifications.

The firmware uses 9600 baud, 8 data bits, no parity, one stop bit and no hardware flow control. Configure Telemetry radio address 1 and Pilot address 2 with matching network, frequency and radio parameters. The application sends AT commands but does not establish all radio settings; verify the actual configuration on both radios. Its log mentions 865 MHz, which does not by itself configure or verify the radio frequency.

## Protocol

The bridge accepts Master telemetry IDs `0x500`–`0x50C`, `0x50E`, `0x510`, `0x512` and `0x513`. It transmits up to four frames in this LoRa payload:

```text
LM1,SEQ,COUNT,CAN_ID,LENGTH,DATA_HEX[,CAN_ID,LENGTH,DATA_HEX...]*CRC
```

`CRC` is CRC-16/CCITT-FALSE over the text before `*`. From Pilot radio address 2, the bridge accepts CRC-checked `LC1,sequence,state*CRC` and sends `GDR1` on CAN `0x602`; it accepts `LE1,request*CRC` and sends `EST1` on `0x601`. See the Master README for the eight-byte CAN layouts. The CRC detects corruption but does not authenticate the sender; use on an isolated bench. Radio transmission and command delivery are not guaranteed.

Master sends an independent `0x50D` heartbeat once per second. Telemetry treats it as disconnected after five seconds without a valid heartbeat, and sends `LS1,0*CRC` (disconnected) or `LS1,1*CRC` (connected) to Pilot approximately once per second. This status is also sent when CAN initialization fails, provided the radio UART is available. A missing heartbeat establishes only that Telemetry is not receiving Master heartbeats; it cannot identify the physical cause.

Telemetry also forwards Master's `0x50E` latched pressure-drop event in the same `LM1` batches. Radio transmission is not acknowledged end-to-end; event reception is not guaranteed.

Master's `0x510` frames carry the unchanged eight-byte TOPBMS payload for groups 3, 4, 6, 7 and 84. Master limits each group to one frame per second; the radio link can still drop frames, and an unchanged value does not establish freshness. Monitor queue drops and validate capacity under real traffic.

The diagnostic `UART queued` count means the command was written and UART transmission completed; it does not confirm radio acceptance, over-the-air transmission, or Pilot reception. UART write and completion failures increment the failure count. Incoming radio lines are checked against their actual remaining length before indexing the declared payload.

## Build and flash

```powershell
idf.py set-target esp32
idf.py build
idf.py -p COMx flash monitor
```

Run in ESP-IDF v6 and replace `COMx` with the board port. The bridge does transmit on CAN; it is not a listen-only node.

The integrated firmware built with ESP-IDF 6.0.2 using `idf.py -B build-integration-check -D COMPONENTS=main build`. Validate CAN and radio operation, including delayed and dropped commands, on an isolated bench.
