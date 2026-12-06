# ESP Multi Sensor

An ESP-IDF CAN/TWAI sensor network for ESP32-WROOM-32 DevKits. Four sensor nodes publish measurements to a Master; the Master republishes recognised frames for the Telemetry bridge, which forwards batches to a Pilot over RYLR993 LoRa.

## Nodes

| Directory | Role | CAN IDs |
| --- | --- | --- |
| `slave 1` | LiDAR #1, PT100 #1, Hall #1 | `0x100`–`0x102` |
| `slave 2` | LiDAR #2, PT100 #2, IMU | `0x200`, `0x201`, `0x203`, `0x204` |
| `slave 3` | PT100 #3 and #4, Hall #2 | `0x300`–`0x302` |
| `slave 4` | PT100 #5 and #6, pressure sensor | `0x400`–`0x401` |
| `master` | Decodes node frames, logs them, republishes telemetry | `0x500`–`0x509`, `0x50B`–`0x50C` (`0x50A` inactive) |
| `telemetry` | CAN/LoRa bridge | receives `0x500`–`0x50C` |
| `pilot` | LoRa receiver and USB-serial telemetry output | LoRa peer address `2` |

## Shared CAN standard

Every CAN node uses 500 kbit/s, standard 11-bit Classical CAN frames and eight-byte payloads. TWAI TX is GPIO 5 and TWAI RX is GPIO 4 on every node. Multi-byte fields are big-endian. An external 3.3 V-compatible CAN transceiver is required; connect all grounds and fit 120 Ω termination only at the two physical ends of the bus.

## Build and flash

Run these commands separately from each node directory in an ESP-IDF environment. The committed configurations target `esp32`.

```powershell
idf.py set-target esp32
idf.py build
idf.py -p COMx flash monitor
```

Replace `COMx` with the board's serial port. Use `Ctrl + ]` to leave the monitor. A successful build does not constitute hardware or end-to-end network validation.

Relay control is disabled in the current firmware: Slave 2 has no relay implementation, the Pilot reports relay control as unavailable, Telemetry ignores incoming relay packets, and the Master does not start its legacy relay-command task. The sources retain some inactive relay parsing/helper code and reserved IDs (`0x50A`, `0x600`, `0x610`); these are not an operational control path.

Each node README documents its exact pins, protocol, and behavior.

## Hardware wiring guides

For wire-by-wire connections, open the README for the board you are assembling: [Slave 1](slave%201/README.md), [Slave 2](slave%202/README.md), [Slave 3](slave%203/README.md), [Slave 4](slave%204/README.md), [Master](master/README.md), [Telemetry](telemetry/README.md), or [Pilot](pilot/README.md). Each guide identifies the firmware's GPIOs and both ends of the connections. Breakout-board pinouts, probe terminals, relay circuitry and radio settings depend on the exact hardware and must be checked against those devices before powering them.
