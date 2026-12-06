# BMS

Standalone ESP-IDF project based on the supplied TOPBMS CAN V9.8 example. It listens for pack and cell measurements and provides serial commands to request channel changes. The protocol interpretation, scaling, and device behavior still need verification against your exact BMS and its documentation.

## Connections

Use an ESP32 and an external CAN transceiver with 3.3 V-compatible logic. With power disconnected, connect ESP32 GPIO 21 to the transceiver TXD, its RXD to GPIO 22, and connect its ground and supply as required by the transceiver. Connect CANH and CANL to the BMS CAN bus, with appropriate ground/reference and 120-ohm termination at each physical end of the bus. Check the BMS connector pinout and isolation requirements for your hardware.

This firmware uses 250 kbit/s to match the ESP Multi Sensor bus and the supplied TOPBMS example. Changing the ESP32 firmware does not change the BMS baud rate; confirm that the TOPBMS itself is configured for 250 kbit/s before connecting it to the shared bus. A BMS operating at a different fixed bitrate requires a separate bus and a bridge.

The TOPBMS protocol uses extended 29-bit CAN IDs, while the existing sensor frames use standard 11-bit IDs; both frame types can coexist on a Classical CAN bus. Master receives extended ID `0xF5` and republishes groups `0x03`, `0x04`, `0x06`, `0x07`, and `0x54` as standard ID `0x510`, preserving the eight bytes. Telemetry forwards those frames to Pilot, which emits raw BMS JSON. Each group is limited to one forwarded frame per second; intermediate changes may be missed. GPIO 21/22 are local to this ESP32 and need not match the other nodes' GPIO 5/4.

## Build and use

In an ESP-IDF terminal, from this directory:

```powershell
idf.py set-target esp32
idf.py build
idf.py -p COMx flash monitor
```

Replace `COMx` with the ESP32 serial port. Exit the monitor with Ctrl+]. The firmware sends connection handshake frames automatically. Look for `[Grp3]`, `[Grp4]`, `[Grp6]`, `[Grp7]`, and `[Grp84]` messages and compare readings against the BMS screen. `SOC_SCALE` defaults to 1.0; compare the raw value before changing it.

Console commands: `query` displays the last received channel state and fault bits; `on` and `off` request an immediate channel change; `defon` and `defoff` request the power-on default. A successful transmit only means the frame was queued, not that the BMS accepted or acted on it. Check subsequent BMS status and the physical system before relying on any command. The readings may be stale if communication stops.

The code assumes status bits are numbered starting at zero and that bit 8 means channel on. Confirm this and the command encoding against the actual protocol and observed frames before operating a load. Protection faults may prevent remote operation; follow the BMS manufacturer's instructions. This project has not yet been validated on hardware.
