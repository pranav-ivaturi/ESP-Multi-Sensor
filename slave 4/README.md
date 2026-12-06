# ESP Multi Sensor — Slave 4

Slave 4 runs on an ESP32-WROOM-32 using ESP-IDF 6.0.2. It supports:

- One HK2016 analogue pressure sensor
- PT100 #5 and #6 through separate MAX31865 converters
- CAN communication through an external transceiver

For initial testing, the pressure sensor can run on its own. The PT100 and CAN hardware can be connected later.

## Pressure-only testing

In `main/main.c`, set:

```c
#define ENABLE_RTD5       0
#define ENABLE_RTD6       0
#define ENABLE_PRESSURE   1
#define ENABLE_CAN        0
```

Save the file, rebuild and flash the ESP32. Re-enable each subsystem when its hardware is connected.

The serial monitor displays PT100 #5 and #6 on the first line, and pressure and CAN status on the second line. Disconnected or disabled sensors will not produce valid readings.

## Wiring

Connect all wiring with power off.

### Pressure sensor

The code assumes a sensor with a 5 V supply, a 0.5–4.5 V output, and a 0–10 bar range. Confirm these specifications and the wire pinout for your sensor.

Use two 10 kΩ resistors to divide the output voltage:

```text
Sensor output ── 10 kΩ ──┬── ESP32 GPIO34
                          │
                         10 kΩ
                          │
                         GND
```

Connect the sensor to its specified supply and connect sensor ground to ESP32 ground. Measure the divider midpoint before connecting GPIO34. Do not connect the sensor's 4.5 V output directly to an ESP32 GPIO.

### MAX31865 connections for later

| Module pin | SPI name in code | PT100 #5 ESP32 | PT100 #6 ESP32 |
| --- | --- | --- | --- |
| SCK | SCK / SCLK | GPIO18 | GPIO14 |
| SDI | MOSI | GPIO23 | GPIO13 |
| SDO | MISO | GPIO19 | GPIO27 |
| CS | CS | GPIO25 | GPIO26 |
| GND | Ground | GND | GND |
| RDY | Data ready | Not connected | Not connected |

The firmware polls the converters and does not use RDY. The module's VIN and 3V3 pins depend on the breakout design: check its documentation or schematic to identify the supply input and any regulator output before connecting power. Use 3.3 V-compatible signals and a common ground.

The RTD calculation assumes PT100 probes and 430 Ω reference resistors. The current `MAX_CONFIG_VALUE` is `0xC1`, selecting 2-wire/4-wire mode. For 3-wire probes, the configuration and breakout-board jumpers must be changed to match the hardware.

### CAN connections for later

Connect the external CAN transceiver's TXD to GPIO5 and RXD to GPIO4. Check its power, logic levels, enable pins and bus termination.

## Pressure conversion

The code averages 50 calibrated ADC readings, reconstructs the sensor voltage using the 10 kΩ / 10 kΩ divider, and maps 0.5–4.5 V to 0–10 bar. The serial output displays pressure in bar.

A reading is marked invalid if ADC calibration is unavailable or the reconstructed voltage is outside the configured range. Verify the sensor range, divider and readings against a known reference before relying on them.

## CAN frames

When CAN is enabled, the code uses standard 11-bit IDs at 500 kbit/s. Frames contain eight bytes in big-endian order.

| ID | Payload |
| --- | --- |
| `0x400` | Bytes 0–1: PT100 #5; bytes 2–3: PT100 #6, signed °C × 100; byte 4: validity bits; bytes 5–6: sequence; byte 7: reserved |
| `0x401` | Bytes 0–3: pressure in Pa; byte 4: validity; bytes 5–6: sequence; byte 7: reserved |

## Build and flash

Open an ESP-IDF 6.0.2 terminal in the Slave 4 project directory:

```powershell
idf.py build
idf.py -p COM3 flash monitor
```

Replace `COM3` with the ESP32's serial port. To list available ports:

```powershell
[System.IO.Ports.SerialPort]::GetPortNames()
```

Exit the monitor with **Ctrl+]**. Validate each connected channel on hardware.
