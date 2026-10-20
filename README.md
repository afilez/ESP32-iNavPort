# Sensor Converter

Three-port protocol bridge: two sensor inputs and one receiver telemetry output.
Ports are protocol-agnostic; protocols are bound at build time and the supported
set is open-ended.
Multi-platform support: ESP32-C6 and STM32F401/F411.

## Hardware

Known protocol instances (not exhaustive):
- Sensor input 1: MSP airspeed sensor (current firmware: 115200 baud, 8N1)
- Sensor input 2: ESC / external sensor chain. Known: IBUS, CRSF, ESC_SENSOR;
  vendor buses such as FlySky IBUS sensor chains (voltage sensor, optical
  tachometer) and JETI EXBUS voltage sensors are candidates.
- Receiver output: CRSF (420000 baud) or IBUS (115200 baud). SBUS2 and JETI
  EXBUS are candidates for future support.

## TARGET instances

A TARGET instance fixes the platform and the protocol bound to each link.
Selection is a Kconfig choice in `main/Kconfig.projbuild`.

### ESP32C6_LP_MSP_0_IBUS (default)

| Link | Protocol | Pins | Direction |
|---|---|---|---|
| LP UART | MSP airspeed sensor | RX GPIO4, TX GPIO5 (unused) | receive only |
| UART0 | iBUS sensor bus | TX GPIO16, RX GPIO17 | PC asks, device answers |

```
airspeed sensor TX  ->  ESP32-C6 GPIO4   (LP UART RX)
airspeed sensor GND ->  ESP32-C6 GND
ESP32-C6 GPIO16     ->  CH341 RXD
CH341 TXD           ->  ESP32-C6 GPIO17  (UART0 RX)
ESP32-C6 GND        ->  CH341 GND
```

Both links run 115200 8N1. Console output (and flashing) use the ESP32-C6
USB-Serial/JTAG port, so UART0 stays free for iBUS. The LP UART is read by the
LP core and handed to the HP core through an LP SRAM ring buffer.

The PC is the iBUS master: it discovers sensor addresses, requests the sensor
type and polls measurements. Host tool:

```bash
python3 tools/ibus_host/main.py --port /dev/ttyUSB0
python3 tools/ibus_host/main.py --port /dev/ttyUSB0 --once --json
python3 tools/ibus_host/main.py --help   # full parameter reference
```

`tools/ibus_host/` implements discovery, type request, measurement polling,
checksum validation and per-address statistics.

### iBUS device semantics

The device implements the FlySky iBUS sensor side (Cleanflight/Betaflight
reverse-engineered protocol, used by FlySky receivers and EdgeTX):

- Address 1 (chain position; address 0 is reserved for the receiver's internal
  voltage).
- Type 0x7E (SPE), 2 bytes, km/h; EdgeTX maps this id to ASPD (airspeed).
- Discovery `0x8X` -> echo the 4-byte request; type `0x9X` -> 6-byte type
  frame; measurement `0xA0|addr` -> 6-byte value frame.
- Checksum `0xFFFF - sum(preceding bytes)`, little endian.
- The receiver polls about every 7-8 ms; the main loop runs at 2 ms.

## Build

### ESP32-C6 (ESP-IDF)

```bash
. $IDF_PATH/export.sh
idf.py set-target esp32c6
idf.py build
```

`sdkconfig.defaults` selects `ESP32C6_LP_MSP_0_IBUS` and enables the LP core.
The previous two-port layout is still selectable with `TARGET_ESP32C6`.

### STM32F401

```bash
mkdir -p stm32f401/build && cd stm32f401/build
cmake ..
make
```

## Flash

### ESP32-C6

```bash
idf.py -p /dev/ttyACM0 flash monitor
```

No BOOT press is needed: the USB-Serial/JTAG port enters download mode
automatically. The app starts from flash after flashing; if the console stays
silent, press RST/EN once (not BOOT).

### STM32F401

```bash
openocd -f interface/cmsis-dap.cfg -f target/stm32f4x.cfg \
  -c "program sensor_converter.elf verify reset exit"
```

## Status

`ESP32C6_LP_MSP_0_IBUS` verified on hardware:

- MSP airspeed input on the LP UART: valid reading (about 4.5 km/h at rest).
- iBUS host sees address 1, type 0x7E, live SPE values, zero checksum errors.
- STM32F401 build remains green.

## Platform
- Default: ESP32-C6
- Alternative: STM32F401 / F411 (compile flag TARGET_STM32F401)

## License
MIT
