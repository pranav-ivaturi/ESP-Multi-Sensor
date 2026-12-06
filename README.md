# ESP Multi Sensor

An ESP-IDF CAN/TWAI sensor network for ESP32-WROOM-32 DevKits. Four sensor nodes publish measurements to a Master; the Master republishes recognised frames for the Telemetry bridge, which forwards batches to a Pilot over RYLR993 LoRa.

## Nodes

| Directory | Role | CAN IDs |
| --- | --- | --- |
| `slave 1` | LiDAR #1, PT100 #1, Hall #1 | `0x100`–`0x102` |
| `slave 2` | LiDAR #2, PT100 #2, IMU | `0x200`, `0x201`, `0x203`, `0x204` |
| `slave 3` | PT100 #3 and #4, Hall #2 | `0x300`–`0x302` |
| `slave 4` | PT100 #5 and #6, pressure sensor | `0x400`–`0x401` |
| `master` | Decodes node frames, monitors faults, republishes telemetry | `0x500`–`0x509`, `0x50B`–`0x50E`, `0x510`, `0x512`–`0x513` (`0x50A` inactive) |
| `telemetry` | CAN/LoRa bridge | receives selected Master IDs including `0x512`–`0x513` |
| `pilot` | LoRa receiver and USB-serial telemetry output | LoRa peer address `2` |
| `BMS` | TOPBMS CAN receiver/controller | extended `0xF5` / `0xF4`; 250 kbit/s |

## Shared CAN standard

The sensor-network CAN nodes use 250 kbit/s, standard 11-bit Classical CAN frames and eight-byte payloads. TWAI TX is GPIO 5 and TWAI RX is GPIO 4 on those nodes. Multi-byte fields are big-endian. An external 3.3 V-compatible CAN transceiver is required; connect all grounds and fit 120 Ω termination only at the two physical ends of the bus. The [BMS project](BMS/README.md) also uses 250 kbit/s but retains its TOPBMS extended IDs and GPIO 21/22. Confirm the TOPBMS itself supports and is configured for 250 kbit/s before connecting it to the shared bus. Master republishes selected BMS groups for Telemetry and Pilot.

## Build and flash

Run these commands separately from each node directory in an ESP-IDF environment. The committed configurations target `esp32`.

```powershell
idf.py set-target esp32
idf.py build
idf.py -p COMx flash monitor
```

Replace `COMx` with the board's serial port. Use `Ctrl + ]` to leave the monitor. A successful build does not constitute hardware or end-to-end network validation.

The Master provides bench stop monitoring and an optional gate-driver relay output. Its relay GPIO defaults to -1 (unwired). Pilot sends stop and relay requests through Telemetry; Master reports stop status on `0x512` and relay status on `0x513`. The legacy Slave 2 relay path (`0x50A`, `0x600`, `0x610`) remains inactive. See the Master, Telemetry and Pilot READMEs for the protocol and bench limitations.

Each node README documents its exact pins, protocol, and behavior.

## Hardware wiring guides

For wire-by-wire connections, open the README for the board you are assembling: [Slave 1](slave%201/README.md), [Slave 2](slave%202/README.md), [Slave 3](slave%203/README.md), [Slave 4](slave%204/README.md), [Master](master/README.md), [Telemetry](telemetry/README.md), or [Pilot](pilot/README.md). Each guide identifies the firmware's GPIOs and both ends of the connections. Breakout-board pinouts, probe terminals, relay circuitry and radio settings depend on the exact hardware and must be checked against those devices before powering them.
