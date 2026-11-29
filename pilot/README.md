# ESP Multi Sensor — Pilot

ESP32-WROOM-32 LoRa receiver and USB-serial relay-command source for the ESP Multi Sensor network. It receives telemetry batches from the Telemetry node, validates and prints data, and sends relay keepalives back through the same LoRa link.

## Connection

| Function | ESP32 pins | Configuration |
| --- | --- | --- |
| RYLR993 UART2 | TX 17, RX 16 | 9600 baud; Pilot address 2; Pod address 1 |

Use the radio configuration that matches the Telemetry node (the firmware uses the shared LoRa link described in that node’s README).

## Protocol and control

Incoming packets must use the `LM1` format and a valid CRC-16/CCITT-FALSE checksum. The Pilot accepts Master telemetry IDs `0x500`–`0x50A` and emits received telemetry and link diagnostics as JSON on its serial console.

Send one of these commands over the USB serial console:

```text
RELAY,ON
RELAY,OFF
RELAY,1
RELAY,0
```

The Pilot creates `LC1,SEQ,STATE*CRC` keepalives every 250 ms. An ON request expires after one second unless the GUI refreshes it. Relay status originates at Slave 2 through telemetry frame `0x50A`; consider an ON command successful only when requested state, output state, feedback, and fault fields agree. This control path does not replace hardware safety interlocks.

## Build and flash

```powershell
idf.py set-target esp32
idf.py build
idf.py -p COMx flash monitor
```

Run in ESP-IDF v6 and replace `COMx` with the board port. Use `Ctrl + ]` to exit the monitor.
