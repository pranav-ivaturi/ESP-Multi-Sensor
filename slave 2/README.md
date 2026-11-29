# ESP Multi Sensor — Slave 2

ESP32-WROOM-32 node for ADS1113 measurements, VL53L4CD ranging, and a fail-safe relay interface. It transmits sensor data and relay status on the shared CAN/TWAI bus, and accepts only validated relay commands from the Master.

## Pins and devices

| Function | ESP32 pins / address | Notes |
| --- | --- | --- |
| I²C | SDA 21, SCL 22 | 400 kHz |
| ADS1113 | `0x48` | ADC input |
| VL53L4CD | `0x29` | ranging sensor on the same I²C bus |
| Relay driver / feedback | GPIO 25 / GPIO 26 | active-high driver; feedback is monitored |
| CAN/TWAI | TX 5, RX 4 | 500 kbit/s; external transceiver required |

Use a 3.3 V-compatible CAN transceiver, common ground, and termination at the two physical bus ends only. Confirm the relay driver and feedback circuitry are electrically compatible with the ESP32.

## Wire-by-wire hardware guide

Power down before connecting. GPIO numbers refer to ESP32 GPIO labels. Use an external regulated 3.3 V sensor supply and connect its ground to ESP32 GND. Confirm each breakout's pin functions and voltage limits; module layouts vary. SDA and SCL require suitable pull-ups to the I/O supply; check those already on the boards. Internal pull-ups are enabled, but external ones may be needed at 400 kHz.

| From | To | Purpose |
| --- | --- | --- |
| ADS1113 VDD / VCC | External 3.3 V sensor supply positive | ADC power |
| ADS1113 GND | Supply ground and ESP32 GND | Common ground |
| ADS1113 SDA | ESP32 GPIO 21 | I²C data |
| ADS1113 SCL | ESP32 GPIO 22 | I²C clock |
| ADS1113 ADDR | GND | Address `0x48` |
| ADS1113 AIN1 | GND | Negative differential input |
| ADS1113 AIN0 | Divider junction described below | Positive differential input |
| VL53L4CD VDD / VIN | External 3.3 V supply, if supported by the breakout | Sensor power |
| VL53L4CD GND | Common GND | Ground |
| VL53L4CD SDA | ESP32 GPIO 21 | Shared I²C data |
| VL53L4CD SCL | ESP32 GPIO 22 | Shared I²C clock |

The LiDAR uses address `0x29`. Check the exact breakout for voltage, XSHUT/enable and interrupt pin requirements; the firmware does not control those pins. Ensure the sensor is enabled as specified by its board documentation.

**ADC divider:** connect the signal being measured to one end of a 10 kΩ resistor. Connect its other end to a junction shared by ADS1113 AIN0 and one end of a 20 kΩ resistor. Connect the other end of the 20 kΩ resistor to common GND; the measured signal's reference must also connect to common GND. The firmware multiplies AIN0 voltage by 1.5. Verify the source's full voltage range and faults against the ADC and breakout input limits, including when power is off; the resistor ratio alone does not protect the input. Use a suitable isolated interface if the source cannot share ground.

**Relay interface:** GPIO 25 goes to the input of an external active-high, 3.3 V-compatible relay/contactor driver, never directly to a coil. Wire the driver supply, coil, suppression and load according to the actual driver and contactor specifications. An isolated auxiliary contact and conditioning circuit must provide a defined low level when open and a 3.3 V-compatible high level when closed to GPIO 26. GPIO 26 has no internal pull-up or pull-down configured. Do not connect coil or load voltage to GPIO 26. The exact contact/driver terminals depend on the hardware; verify the full circuit and independent interlocks before energizing a load.

**CAN:** ESP32 GPIO 5 → transceiver TXD; transceiver RXD → GPIO 4; transceiver GND → common GND; transceiver VCC → its specified supply. Transceiver CANH → bus CANH, CANL → bus CANL. Set enable/standby pins per its documentation. Use a 3.3 V-logic-compatible transceiver and 120 Ω across CANH/CANL at each physical bus end only.

## CAN protocol

Frames are standard 11-bit Classical CAN with eight-byte, big-endian payloads.

| ID | Direction | Purpose |
| --- | --- | --- |
| `0x200` | transmit | ADS1113 raw value, ADC/input voltage, counter |
| `0x201` | transmit | VL53L4CD distance, sequence, validity status |
| `0x202` | transmit | requested/output/feedback relay state and faults |
| `0x610` | receive | Master relay command; requires magic, checksum, sequence, and trailer |

The relay is kept off until a valid command arrives. Firmware times out a command after 750 ms, checks feedback after its settling interval, and transmits status every 100 ms. Hardware safety interlocks remain required.

## Build and flash

```powershell
idf.py set-target esp32
idf.py build
idf.py -p COMx flash monitor
```

Run in an ESP-IDF v6 environment; replace `COMx` with the board port. Exit with `Ctrl + ]`.
