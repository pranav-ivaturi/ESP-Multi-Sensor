# ESP Multi Sensor — Master

ESP32-WROOM-32 coordinator for the four sensor nodes. It receives recognised sensor frames, logs decoded values, tracks node activity, and republishes each recognised eight-byte payload for the Telemetry bridge.

## CAN connection

| Function | ESP32 pins | Configuration |
| --- | --- | --- |
| CAN/TWAI | TX 5, RX 4 | 500 kbit/s; external CAN transceiver |

Use a 3.3 V-compatible transceiver, common ground, and 120 Ω termination only at the two physical bus ends. Frames use standard 11-bit Classical CAN, eight-byte payloads, and big-endian multi-byte fields.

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

Use a transceiver with 3.3 V-compatible logic and set any enable/standby pins according to its documentation. Connect the slave and telemetry transceivers to the same CANH and CANL pair. Fit 120 Ω across the pair at each physical end of the whole bus, including any already fitted resistors, not at every node. Verify grounding and isolation for the actual installation. The bus bitrate is 500 kbit/s.

## Frame routing

| Node input IDs | Master telemetry IDs |
| --- | --- |
| Slave 1: `0x100`–`0x102` | `0x500`–`0x502` |
| Slave 2: `0x200`, `0x201`, `0x203`, `0x204` | `0x503`, `0x509`, `0x50B`, `0x50C` |
| Slave 3: `0x300`–`0x302` | `0x504`–`0x506` |
| Slave 4: `0x400`–`0x401` | `0x507`–`0x508` |

The Master republishes the original payload unchanged. It tracks the last receive time for each slave and reports its communication state.

The status log reports telemetry transmit successes and failures and cumulative `RX drops` when the receive queue is full. A processing-task creation failure is logged and stops startup; a status-task failure is also logged. A CAN transmit-completion timeout stops subsequent Master transmissions until restart.

`0x50A` is reserved by legacy relay-status code but is not published by the current Master. Thus the active Master telemetry IDs are `0x500`–`0x509` and `0x50B`–`0x50C`.

## Relay-control path

Relay control has been removed from Slave 2. Although legacy relay helper functions remain in the source, `app_main` does not start the relay task, so the Master does not send relay commands to that node.

## Pressure-drop event

Detection is disabled until `BRAKE_DROP_THRESHOLD_PA` and `BRAKE_DROP_WINDOW_MS` in `main/main.c` are both set to positive values. One bar is 100,000 Pa. The detector compares valid Slave 4 pressure readings against a baseline within the configured window; an invalid, stale or out-of-order reading clears that baseline. Slave 4 reports roughly once per second, so the window must accommodate that sampling interval and its jitter. A drop of at least the threshold latches a pressure-drop event until Master restarts; while valid pressure frames continue, Master repeatedly sends the event on CAN ID `0x50E`. The event does not distinguish normal from emergency braking or indicate release. A pressure drop is an inference, not independent proof that the brakes applied. Confirm the sensor, threshold and timing on the actual system before relying on this indication.

## Build and flash

```powershell
idf.py set-target esp32
idf.py build
idf.py -p COMx flash monitor
```

Run in an ESP-IDF v6 environment, replace `COMx` with the board port, and exit with `Ctrl + ]`. A build does not prove physical CAN or LoRa operation.

The latest changes have not yet been build-verified: the local compiler failed its CMake test with Windows error 5. Validate the complete network on hardware after a successful build.
