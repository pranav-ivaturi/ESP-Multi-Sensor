# ESP Multi Sensor — Pilot

ESP32-WROOM-32 LoRa receiver and USB-serial relay-command source for the ESP Multi Sensor network. It receives telemetry batches from the Telemetry node, validates and prints data, and sends relay keepalives back through the same LoRa link.

## Connection

| Function | ESP32 pins | Configuration |
| --- | --- | --- |
| RYLR993 UART2 | TX 17, RX 16 | 9600 baud; Pilot address 2; Pod address 1 |

Use the radio configuration that matches the Telemetry node (the firmware uses the shared LoRa link described in that node’s README).

## Wire-by-wire hardware guide

Disconnect power before wiring. GPIO numbers refer to the ESP32 GPIO labels. The firmware uses a UART AT-command radio; verify your exact RYLR993 module or carrier pin labels and electrical ratings before connecting.

| From | To | Purpose |
| --- | --- | --- |
| ESP32 GPIO 17 (UART TX) | Radio RX / RXD | Commands from ESP32 to radio |
| Radio TX / TXD | ESP32 GPIO 16 (UART RX) | Responses from radio to ESP32 |
| Radio GND | ESP32 GND and radio supply ground | Common ground |
| Radio VCC / supply pin | Correct regulated supply for the specific module/carrier | Radio power |
| Radio antenna connector | Suitable antenna for the configured frequency | RF link |
| ESP32 USB | Computer USB | Flashing, serial output and relay commands |

TX connects to RX in each direction. Confirm the radio supply and UART logic levels are compatible with the ESP32's 3.3 V logic; do not assume every carrier has the same regulator or pinout. Follow the module's instructions for reset, mode or enable pins and attach the appropriate antenna before transmission. The UART uses 9600 baud. Configure the Pilot radio as address 2 and Telemetry as address 1, with matching network, frequency and radio parameters. The application sends AT commands but does not establish all radio settings; verify the actual configuration on both modules. The telemetry README mentions 865 MHz; verify the intended frequency and antenna for your hardware and location rather than assuming it is configured.

## Protocol and control

Incoming packets must use the `LM1` format and a valid CRC-16/CCITT-FALSE checksum. The Pilot accepts Master telemetry IDs `0x500`–`0x50C` and emits received telemetry and link diagnostics as JSON on its serial console.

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
