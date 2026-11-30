# ESP Multi Sensor

An ESP-IDF CAN/TWAI sensor network for ESP32-WROOM-32 DevKits. Four sensor nodes publish measurements to a Master; the Master republishes recognised frames for the Telemetry bridge, which forwards batches to a Pilot over RYLR993 LoRa.

## Nodes

| Directory | Role | CAN IDs |
| --- | --- | --- |
| `slave 1` | ICM-42688 IMU, two MAX31865/PT100 inputs, analog/digital Hall | `0x100`–`0x102` |
| `slave 2` | ADS1113, VL53L4CD, relay driver and feedback | `0x200`–`0x202`; accepts relay command `0x610` |
| `slave 3` | Two GY-906 sensors, VL53L0X, analog pressure sensor | `0x300`–`0x302` |
| `slave 4` | Two MAX31865/PT100 inputs and analog Hall | `0x400`–`0x401` |
| `master` | Decodes node frames, logs them, republishes telemetry | `0x500`–`0x50A`; accepts `0x600` |
| `telemetry` | CAN/LoRa bridge | receives `0x500`–`0x50A`; sends `0x600` |
| `pilot` | LoRa receiver and USB-serial relay-command source | LoRa peer address `2` |

## Shared CAN standard

Every CAN node uses 500 kbit/s, standard 11-bit Classical CAN frames, eight-byte payloads, GPIO 5 for TWAI TX and GPIO 4 for TWAI RX. Multi-byte fields are big-endian. An external 3.3 V-compatible CAN transceiver is required; connect all grounds and fit 120 Ω termination only at the two physical ends of the bus.

## Build and flash

Run these commands separately from each node directory in an ESP-IDF environment. The committed configurations target `esp32`.

```powershell
idf.py set-target esp32
idf.py build
idf.py -p COMx flash monitor
```

Replace `COMx` with the board's serial port. Use `Ctrl + ]` to leave the monitor. A successful build does not constitute hardware or end-to-end network validation.

## Relay safety

The relay command route is Pilot → Telemetry (`0x600`) → Master (`0x610`) → Slave 2. Commands are sequence- and checksum-checked; GUI keepalives expire and Slave 2 opens the relay when its command timeout is reached. This is a firmware control path, not a substitute for independent hardware safety interlocks.

Each node README documents its exact pins, protocol, and behavior.

Slave 3 uses GPIO 21/22 for GY-906 #1, GPIO 25/26 for GY-906 #2, and a separate software I²C bus on GPIO 18/19 for the VL53L0X. See its wiring guide for pull-ups and the pressure sensor divider.

## Hardware wiring guides

For wire-by-wire connections, open the README for the board you are assembling: [Slave 1](slave%201/README.md), [Slave 2](slave%202/README.md), [Slave 3](slave%203/README.md), [Slave 4](slave%204/README.md), [Master](master/README.md), [Telemetry](telemetry/README.md), or [Pilot](pilot/README.md). Each guide identifies the firmware's GPIOs and both ends of the connections. Breakout-board pinouts, probe terminals, relay circuitry and radio settings depend on the exact hardware and must be checked against those devices before powering them.
