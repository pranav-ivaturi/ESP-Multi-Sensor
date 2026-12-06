# ESP Multi Sensor — Pilot

ESP32-WROOM-32 LoRa receiver for the ESP Multi Sensor network. It receives telemetry batches from the Telemetry node, validates and prints data.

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
| ESP32 USB | Computer USB | Flashing and serial output |

TX connects to RX in each direction. Confirm the radio supply and UART logic levels are compatible with the ESP32's 3.3 V logic; do not assume every carrier has the same regulator or pinout. Follow the module's instructions for reset, mode or enable pins and attach the appropriate antenna before transmission. The UART uses 9600 baud. Configure the Pilot radio as address 2 and Telemetry as address 1, with matching network, frequency and radio parameters. The application sends AT commands but does not establish all radio settings; verify the actual configuration on both modules. The telemetry README mentions 865 MHz; verify the intended frequency and antenna for your hardware and location rather than assuming it is configured.

## Protocol and control

Incoming packets must use the `LM1` telemetry or `LS1` link-status format and a valid CRC-16/CCITT-FALSE checksum. The Pilot accepts Master telemetry IDs `0x500`–`0x50C`, `0x50E`, `0x510`, `0x512` and `0x513`, and emits received telemetry and link diagnostics as JSON on its serial console.

For each BMS frame, Pilot emits a `can_frame` and a `bms` object such as `{"type":"bms","group":3,"data":"0300000000000000"}`. `group` is the first byte as a decimal number and `data` contains all eight bytes as hexadecimal. These are raw protocol values; the source scaling and status interpretation are not yet verified. Master rate-limits each group to one frame per second and the LoRa link does not guarantee delivery. No freshness or fault-free state can be inferred from a previously received frame.

For the GUI, `link_status` events with `link` equal to `master_telemetry` report `connected` and a message when the Master heartbeat is lost or restored. Events with `link` equal to `telemetry` report the separate Pilot-to-Telemetry link; after this link is lost, the previous Master status is stale until a fresh status arrives. Pilot reports `Connection Lost` after five seconds without a valid Telemetry packet. The GUI must consume these events to display the state.

When Master detects the configured hydraulic pressure drop, Pilot emits a `brake_event` with `event` set to `pressure_drop_detected`. Master repeats this latched event until restart while valid pressure readings continue; it does not indicate release or braking type. The GUI must consume the event.

Pilot normally rejects duplicate or older packet sequences. After more than five seconds without an accepted packet, it accepts a valid older or duplicate sequence and emits a `link_status` JSON event with `event` set to `sequence_resynchronized`. This permits recovery after a Telemetry restart, but also allows an old valid packet after that quiet period; it is not proof of freshness.

Consumers must check validity before using sensor values. Slave 4 pressure JSON includes `pressure_bar` (null when invalid) and `pressure_pa` for compatibility; its validity depends on ADC calibration and the sensor voltage range. Slave 1 Hall and PT100 validity bits are in the separate `slave1_status` message; Slave 4 PT100 validity bits are in its `status` field. Slave 3's `slave3_status` JSON includes `simulation_flags` (bits 0 and 1 for its two PT100 channels). When simulation is enabled, those CAN temperature fields are marked invalid, even though the slave logs simulated temperatures locally.

The Master monitor frame `0x512` produces `master_monitor` JSON with raw fault, validity and freshness masks, last stop request and event sequence. `0x513` produces `gate_relay_status` JSON with the last sequence and raw flags. See the Master README for the bit definitions. These report software state, not verified actuator feedback.

For isolated bench testing, send `RELAY,1` or `RELAY,ON` on USB serial repeatedly at least once per second to request ON; send `RELAY,0` or `RELAY,OFF` for OFF. Pilot sends `LC1` control packets every 250 ms while it has recent gate status, and requests OFF when GUI commands expire. Local acceptance does not confirm Master receipt or relay operation. Send `STOP,<nonzero 1–65535>` to request a latched stop. Pilot repeats `LE1` until it receives a matching Master stop status; delivery is not guaranteed. A stop clears only when Master restarts. The relay output is disabled by default at the Master. Radio and CAN commands are unauthenticated and are intended for an isolated bench, not an operational emergency-stop system.

## Build and flash

```powershell
idf.py set-target esp32
idf.py build
idf.py -p COMx flash monitor
```

Run in ESP-IDF v6 and replace `COMx` with the board port. Use `Ctrl + ]` to exit the monitor.

The integrated firmware built with ESP-IDF 6.0.2 using `idf.py -B build-integration-check -D COMPONENTS=main build`. Validate reception, commands and decoded values on an isolated bench.
