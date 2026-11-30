# ESP Multi Sensor — Slave 1

ESP32-WROOM-32 sensor node for an ICM-42688 IMU, two MAX31865/PT100 channels, and analog/digital Hall sensing. It publishes measurements to the shared CAN/TWAI bus every 50 ms (20 Hz).

During startup, the firmware waits 500 ms after enabling the IMU and 1 second for the first RTD conversions before entering its measurement loop.

## Pins and buses

| Function | ESP32 pins | Notes |
| --- | --- | --- |
| ICM-42688 I²C | SDA 21, SCL 22 | 400 kHz; address `0x68` |
| MAX31865 #1 SPI | SCK 18, MOSI 23, MISO 19, CS 15 | PT100 input |
| MAX31865 #2 SPI | SCK 18, MOSI 23, MISO 19, CS 13 | PT100 input |
| Hall analog / digital | GPIO 34 / GPIO 27 | GPIO 34 is ADC1 channel 6 |
| CAN/TWAI | TX 5, RX 4 | 500 kbit/s; external transceiver required |

Do not drive GPIO 34 above 3.3 V. Use a 3.3 V-compatible CAN transceiver, shared ground, and 120 Ω termination only at both physical bus ends.

## Wire-by-wire connections

Disconnect power before wiring. These connections are for the ESP32-WROOM-32 DevKit and the pin configuration in `main/main.c`. GPIO numbers below are ESP32 GPIO numbers, not physical pin positions. The project specifies an external regulated 3.3 V sensor supply; connect its ground to ESP32 GND. Verify each breakout's pin labels, voltage requirements and output levels against its own documentation: boards with the same sensor chip can have different layouts and jumpers. Never apply more than 3.3 V to an ESP32 input.

### ICM-42688 IMU — I²C

| From: IMU breakout pin | To: destination | Purpose |
| --- | --- | --- |
| VCC / VIN / 3V3 (as specified by the breakout) | Regulated 3.3 V sensor supply positive | Power |
| GND | Sensor supply ground and ESP32 GND | Common ground |
| SDA | ESP32 GPIO 21 | I²C data |
| SCL | ESP32 GPIO 22 | I²C clock |
| AD0 / SA0 / SDO, if exposed as the I²C address-select pin | GND | Select address `0x68` |

The firmware expects I²C address `0x68`. Some breakouts label shared I²C/SPI pins differently, pull the address pin internally, or require CS and/or a solder jumper to select I²C. Check the exact breakout's schematic before wiring those pins; do not assume an unlabelled pin's function. I²C SDA and SCL need appropriate pull-ups to the board's I/O voltage; check whether the breakout already has them. The firmware enables ESP32 internal pull-ups, but external pull-ups may be needed for reliable operation at 400 kHz. Do not connect pull-ups to 5 V.

### HW-484 Hall module

| From: Hall module pin | To: destination | Purpose |
| --- | --- | --- |
| `+` / VCC | Regulated supply positive, at a voltage supported by the module | Power |
| `G` / GND | Sensor supply ground and ESP32 GND | Common ground |
| A0 / AO | ESP32 GPIO 34 | Analog reading |
| D0 / DO | ESP32 GPIO 27 | Digital threshold output |

Check the exact module's supply and output specifications. Both A0 and D0 must remain within ESP32 input limits; a 5 V-powered module can produce unsafe outputs. GPIO 34 is input-only. The module's adjustment potentiometer, if present, sets the digital switching threshold.

### Two MAX31865 boards and PT100 probes

Both interface boards use the same SPI clock and data wires; each needs its own CS wire. The following table applies to **each** board except where noted. Pin names can vary: SDI may be labelled MOSI, SDO may be MISO, and CLK may be SCK.

| From: MAX31865 board pin | To: destination |
| --- | --- |
| VIN / VCC (per breakout documentation) | Regulated 3.3 V sensor supply positive |
| GND | Sensor supply ground and ESP32 GND |
| CLK / SCK | ESP32 GPIO 18 (connect both boards) |
| SDI / MOSI | ESP32 GPIO 23 (connect both boards) |
| SDO / MISO | ESP32 GPIO 19 (connect both boards) |
| CS on board 1 | ESP32 GPIO 15 |
| CS on board 2 | ESP32 GPIO 13 |

Connect PT100 probe 1 to board 1's RTD terminals and probe 2 to board 2's RTD terminals. **The firmware is configured for three-wire PT100 probes** (`RTD_WIRING = MAX31865_3WIRE`) and a 430 Ω reference resistor. Configure each breakout's solder jumpers for three-wire operation and connect the three probe leads to its RTD terminals according to that specific board's wiring diagram. Probe wire colours and terminal names are not universal; check the probe and breakout documentation or identify the paired leads with a meter before connecting. Do not guess terminal assignments. If your probe has two or four wires, the board jumpers and firmware setting must be changed to match. Verify the actual reference resistor is 430 Ω; a different value requires changing the firmware.

### CAN transceiver

The ESP32 needs an external CAN transceiver; its GPIO pins cannot connect directly to CANH or CANL. Use a transceiver compatible with 3.3 V ESP32 logic and follow its specific power and mode-pin instructions.

| From | To | Purpose |
| --- | --- | --- |
| ESP32 GPIO 5 | Transceiver TXD / D | CAN transmit logic |
| ESP32 GPIO 4 | Transceiver RXD / R | CAN receive logic |
| ESP32 GND / common ground | Transceiver GND | Logic ground |
| Supply specified for the transceiver | Transceiver VCC | Transceiver power; verify the module's required voltage |
| Transceiver CANH | CAN bus CANH / other node CANH | CAN high |
| Transceiver CANL | CAN bus CANL / other node CANL | CAN low |

Set any standby, enable or mode pin as required by the transceiver board. Use 120 Ω termination across CANH and CANL at each physical end of the bus; check for resistors already fitted to modules before adding more. The bus runs at 500 kbit/s. A second active CAN node is needed to verify reception and acknowledge normal transmissions.

### First check

With power off, check every connection and confirm common ground. Connect USB to the ESP32 and power the sensor supply, then flash and open the monitor using the commands below. The serial output reports IMU, Hall, PT100 and CAN status. Move the IMU or a magnet near the Hall module and observe the readings; check each PT100 against a known temperature. A successful build or a changing serial value alone does not verify CAN reception or measurement accuracy.

## CAN protocol

All frames are standard 11-bit Classical CAN, eight bytes, and big-endian.

| ID | Payload |
| --- | --- |
| `0x100` | ICM acceleration X/Y/Z (`int16`) and sequence (`uint16`) |
| `0x101` | ICM gyroscope X/Y/Z (`int16`) and Hall ADC (`uint16`) |
| `0x102` | Two temperatures ×100 (`int16`), Hall digital state, two RTD faults, status |

## Build and flash

From this directory in an ESP-IDF v6 environment:

```powershell
idf.py set-target esp32
idf.py build
idf.py -p COMx flash monitor
```

Replace `COMx` with the board port. `Ctrl + ]` exits the monitor. Build success does not verify sensors or CAN hardware.
