# ESP Multi Sensor — Master

ESP32-WROOM-32 coordinator for the four sensor nodes. It receives recognised sensor frames, logs decoded values, tracks node activity, and republishes each recognised eight-byte payload for the Telemetry bridge.

## CAN connection

| Function | ESP32 pins | Configuration |
| --- | --- | --- |
| CAN/TWAI | TX 5, RX 4 | 250 kbit/s; external CAN transceiver |

Use a 3.3 V-compatible transceiver, common ground, and 120 Ω termination only at the two physical bus ends. Sensor frames use standard 11-bit Classical CAN; TOPBMS data uses extended 29-bit ID `0xF5`. Payloads are eight bytes and multi-byte fields are big-endian.

## Wire-by-wire hardware guide

Disconnect power while wiring. GPIO numbers are the ESP32 GPIO labels. The master has no sensors wired directly to it in this firmware; connect it to the shared CAN bus through an external transceiver.

| From | To | Purpose |
| --- | --- | --- |
| ESP32 GPIO 5 | Transceiver TXD / D | Transmit logic |
| Transceiver RXD / R | ESP32 GPIO 4 | Receive logic |
| Transceiver GND | ESP32 GND and appropriate bus reference ground | Common reference |
| Transceiver VCC | Supply specified for that transceiver | Power |
| Transceiver CANH | Shared bus CANH | CAN high |
| Transceiver CANL | Shared bus CANL | CAN low |
| ESP32 USB | Computer USB | Flashing, power and serial monitor, subject to board power design |

Use a transceiver with 3.3 V-compatible logic and set any enable/standby pins according to its documentation. Connect the slave and telemetry transceivers to the same CANH and CANL pair. Fit 120 Ω across the pair at each physical end of the whole bus, including any already fitted resistors, not at every node. Verify grounding and isolation for the actual installation. The bus bitrate is 250 kbit/s.

## Frame routing

| Node input IDs | Master telemetry IDs |
| --- | --- |
| Slave 1: `0x100`–`0x102` | `0x500`–`0x502` |
| Slave 2: `0x200`, `0x201`, `0x203`, `0x204` | `0x503`, `0x509`, `0x50B`, `0x50C` |
| Slave 3: `0x300`–`0x302` | `0x504`–`0x506` |
| Slave 4: `0x400`–`0x401` | `0x507`–`0x508` |
| TOPBMS extended `0xF5`, groups `0x03`, `0x04`, `0x06`, `0x07`, `0x54` | standard `0x510` |

The Master republishes the original payload unchanged. It tracks the last receive time for each slave and reports its communication state.

BMS frames retain their group number in byte 0 and are forwarded at most once per second per group. Intermediate state changes and other BMS groups are not forwarded. Frames must be eight-byte data frames. This path does not send BMS commands; the separate BMS project supplies the example handshake and console controls. Confirm the BMS itself is configured for 250 kbit/s before joining the bus.

The status log reports telemetry transmit successes and failures and cumulative `RX drops` when the receive queue is full. A processing-task creation failure is logged and stops startup; a status-task failure is also logged. A CAN transmit-completion timeout stops subsequent Master transmissions until restart.

`0x50A` is reserved by legacy relay-status code but is not published by the current Master. Sensor telemetry uses `0x500`–`0x509` and `0x50B`–`0x50C`; heartbeat, pressure, BMS and monitoring use the additional IDs described here.

## Bench monitoring and gate relay

The Master monitors the existing workspace sensor formats and latches fault bits until restart. In `idf.py menuconfig` under **Pod master monitoring**, configure the LIM PT100 mask, LiDAR close threshold, IMU axis limits and optional SDC input. Thresholds and the SDC input default to disabled. Sensor loss is evaluated after an 8-second startup grace, with a 3-second sample age by default. Two or more invalid/stale PT100s, either Hall ADC read unavailable, or missing acceleration/gyro latch faults. Configured temperature above 120 °C, a close LiDAR reading, an unhealthy SDC input or an out-of-range IMU axis also latch faults. Slave 3 simulation marks two PT100s invalid and therefore triggers PT100 loss. Hall ADC validity does not establish physical connection or speed; this firmware has no orientation check.

Standard CAN `0x601` carries `45 53 54 31 RR RR 00 00` (`EST1`, nonzero big-endian request). It latches a remote stop; it cannot clear the latch. Standard `0x602` carries `47 44 52 31 SS SS VV 00` (`GDR1`, big-endian sequence and state 0/1). A fresh increasing ON sequence renews the relay lease; a valid OFF takes effect even with a repeated sequence. ON requires a configured GPIO, completed startup grace and no latched faults. The default lease is 1000 ms. A fault or expired lease requests OFF.

The relay GPIO defaults to -1 (unwired). Configure a verified GPIO and active level before bench testing with a load. The external circuit must hold the relay de-energized during reset and loss of power; GPIO status does not measure the relay contact or supply. These functions issue software stop requests and relay commands, not verified braking or propulsion cutoff. CAN and radio commands have no sender authentication and are for an isolated bench; radio delivery and timing are not guaranteed.

Master publishes `0x512` on change and once per second: byte 0 version 2 (different sensor flags from the ZIP's version 1); byte 1 latched fault bits 0–6 = remote, SDC, clearance, LIM hot, PT100 loss, Hall ADC loss, IMU loss/limit; byte 2 invalid/stale PT100 bitmask; byte 3 bits 0–3 fresh slave traffic, bit 4 SDC input enabled, bit 5 SDC unhealthy, bit 6 fresh TOPBMS pack group `0x03` (5-second timeout), bit 7 reserved; byte 4 bits 0–5 fresh valid LiDAR 1, LiDAR 2, Hall ADC 1, Hall ADC 2, acceleration, gyro, and bit 7 startup grace complete; bytes 5–6 last stop request; byte 7 fault event sequence. BMS freshness is not an electrical-health assessment.

Master `0x513` is `47 44 53 31 SS SS FF 00` (`GDS1`); byte 6 bits 0–5 mean GPIO configured, output commanded ON, ON request active, output inhibited, GPIO error, sequence present. Both status frames are also sent to Pilot over the existing telemetry link. A missed status frame or heartbeat does not identify the cause of failure.

Before any physical actuator is connected, use a terminated, isolated CAN bus and a bench load to check: startup OFF; valid and invalid sensor flags; PT100-loss and other configured fault latching; `EST1` request echo; increasing ON sequences; repeated OFF; command-expiry OFF; and restart behavior. Exercise dropped and delayed radio packets and confirm the 1000 ms lease is appropriate for the actual radio and bus traffic. Software scheduling and CAN transmission can delay processing, so this is not a guaranteed hardware cutoff time. Confirm relay contacts and supply independently. Missing or simulated PT100s will inhibit ON after grace.

## Pressure-drop event

Detection is disabled until `BRAKE_DROP_THRESHOLD_PA` and `BRAKE_DROP_WINDOW_MS` in `main/main.c` are both set to positive values. One bar is 100,000 Pa. The detector compares valid Slave 4 pressure readings against a baseline within the configured window; an invalid, stale or out-of-order reading clears that baseline. Slave 4 reports roughly once per second, so the window must accommodate that sampling interval and its jitter. A drop of at least the threshold latches a pressure-drop event until Master restarts; while valid pressure frames continue, Master repeatedly sends the event on CAN ID `0x50E`. The event does not distinguish normal from emergency braking or indicate release. A pressure drop is an inference, not independent proof that the brakes applied. Confirm the sensor, threshold and timing on the actual system before relying on this indication.

## Build and flash

```powershell
idf.py set-target esp32
idf.py build
idf.py -p COMx flash monitor
```

Run in an ESP-IDF v6 environment, replace `COMx` with the board port, and exit with `Ctrl + ]`. A build does not prove physical CAN or LoRa operation.

The integrated firmware built with ESP-IDF 6.0.2 using `idf.py -B build-integration-check -D COMPONENTS=main build`. The default full-component build failed in the installed SDK's Wi-Fi component. Validate the complete network on hardware; a build does not test the stop or relay behavior.
