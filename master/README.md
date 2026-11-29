# ESP Multi Sensor — Master

ESP32-WROOM-32 coordinator for the four sensor nodes. It receives recognised sensor frames, logs decoded values, tracks node activity, and republishes each recognised eight-byte payload for the Telemetry bridge.

## CAN connection

| Function | ESP32 pins | Configuration |
| --- | --- | --- |
| CAN/TWAI | TX 5, RX 4 | 500 kbit/s; external CAN transceiver |

Use a 3.3 V-compatible transceiver, common ground, and 120 Ω termination only at the two physical bus ends. Frames use standard 11-bit Classical CAN, eight-byte payloads, and big-endian multi-byte fields.

## Frame routing

| Node input IDs | Master telemetry IDs |
| --- | --- |
| Slave 1: `0x100`–`0x102` | `0x500`–`0x502` |
| Slave 2: `0x200`, `0x201`, `0x202` | `0x503`, `0x509`, `0x50A` |
| Slave 3: `0x300`–`0x302` | `0x504`–`0x506` |
| Slave 4: `0x400`–`0x401` | `0x507`–`0x508` |

The Master republishes the original payload unchanged. It tracks the last receive time for each slave and reports its communication state.

## Relay-control path

The Master accepts only valid, sequence-ordered relay keepalives on `0x600` from Telemetry. It sends the corresponding checked command on `0x610` to Slave 2 every 250 ms. If the GUI/Telemetry control path has been stale for one second, the Master requests OFF. This firmware logic is not an independent safety system.

## Build and flash

```powershell
idf.py set-target esp32
idf.py build
idf.py -p COMx flash monitor
```

Run in an ESP-IDF v6 environment, replace `COMx` with the board port, and exit with `Ctrl + ]`. A build does not prove physical CAN or LoRa operation.
