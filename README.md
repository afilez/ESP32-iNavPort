# Sensor Converter

ESP32-C6 flight controller (FC) firmware. Ports are protocol-agnostic and
protocols are selected at runtime, so the supported set is open-ended. Two
build-time TARGETs exist: `FC_C6_GY87` (ESP32-C6) and `FC_S3_GY87` (ESP32-S3).

## Hardware

Board on the bench: **ESP32-C6FH4** (QFN32), single HP RISC-V core + LP core,
160 MHz, 4 MiB in-package flash, 512 KiB HP SRAM + 16 KiB LP SRAM.

The full 4 MiB flash is used by a single custom, no-OTA partition table
(`partitions.csv`): NVS 64 KiB at `0x9000`, `phy_init` 4 KiB at `0x19000`, and
one factory app partition of `0x3E0000` (3.875 MiB) at `0x20000`. There is no
`otadata`, no OTA slot and no coredump partition; see
`docs/fc/partition-layout.md`.

`FC_C6_GY87` pin and port assignment:

| Link | Protocol | Pins | Direction |
|---|---|---|---|
| UART0 | Receiver CRSF | TX GPIO16, RX GPIO17 | full duplex, 420000 |
| UART1 | GNSS | TX GPIO0, RX GPIO1 | full duplex, 9600 |
| LP UART | MSP airspeed sensor | RX GPIO4; TX pad GPIO5 (capability, not requested) | receive only |
| I2C | GY-87 IMU / baro / compass | SCL GPIO2, SDA GPIO3 | 400 kHz |
| PWM 0..6 | Actuator output | GPIO20, 19, 18, 14, 9, 6, 7 | 50 Hz, range configurable (default 1000-2000 us) |

Reserved board pins: GPIO8 (WS2812 DIN), GPIO15 (status LED), GPIO13 (USB D+).
GPIO5 is the LP UART TX pad capability; `TARGET_LP_UART_TX_ENABLE=0` leaves it
unrequested in the default configuration. Console output and flashing use the
ESP32-C6 USB-Serial/JTAG port, so UART0 stays free for the receiver.

The receiver link is bound at runtime through the serial usage table: CRSF at
420000, SBUS at 100000 8E2 with RX inversion, IBUS at 115200. The LP UART is
read by the LP core and handed to the HP core through an LP SRAM ring buffer.

## Target instances

A TARGET instance fixes the board pins and the default port capabilities.
Selection is a Kconfig choice in `main/Kconfig.projbuild`; the entries are
`FC_C6_GY87` and `FC_S3_GY87`. `tools/target.sh list` prints the selectable
targets.

`sdkconfig` and `sdkconfig.fc_c6_gy87` both select `CONFIG_TARGET_FC_C6_GY87=y`.
`sdkconfig.fc_s3_gy87` selects `CONFIG_TARGET_FC_S3_GY87=y`; `FC_S3_GY87`
builds but is not yet bench-validated (nothing has been flashed). `TARGET_ESP32C6`
and `TARGET_ESP32S3` are the platform macros. The `stm32f401/` platform sources
are retained for reference but there is no STM32 target selector and they are
not part of the ESP-IDF build.

## Build

```bash
. $IDF_PATH/export.sh

# ESP32-C6
idf.py set-target esp32c6
idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_c6_gy87 build

# ESP32-S3
idf.py -B build_s3 -D SDKCONFIG=sdkconfig.fc_s3_gy87 -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.defaults.fc_s3_gy87" build
```

`tools/target.sh build FC_C6_GY87` builds the same target into
`build-targets/FC_C6_GY87`; `tools/target.sh build FC_S3_GY87` does the same for
the S3 target.

Host tests:

```bash
cmake -S test -B test/build
cmake --build test/build -j
(cd test/build && ctest --output-on-failure)
```

`tools/verify.sh` runs the host tests, the fixed-point/plan checks, the FC IDF
build and the default IDF build.

## Flash

```bash
idf.py -p /dev/ttyACM0 flash monitor
```

No BOOT press is needed: the USB-Serial/JTAG port enters download mode
automatically. The app starts from flash after flashing; if the console stays
silent, press RST/EN once (not BOOT).

Post-`erase-flash` setup: re-provision the bench per `docs/fc/provisioning.md`.

## Host tools

- `tools/crsf_host/` sends CRSF 0x16 channel frames and parses 0x0A airspeed
  telemetry on the receiver/telemetry link.
- `tools/ibus_host/` scans and polls an IBUS sensor bus.
- `tools/msp_probe/` and `tools/msp_test_hub/` exercise the MSP endpoints.

## Status

- `FC_C6_GY87` is the only production target; host tests and the ESP-IDF build
  are the acceptance gate.
- `FC_S3_GY87` builds (577120-byte binary, 2026-11-10) but its runtime is
  unverified: nothing has been flashed and no serial port has been opened. See
  `docs/fc/evidence/ESP32S3/bringup/p01-build.md`.
- The FC entry point is `main/main.c` -> `fcMain()`; sensor, attitude, control,
  navigation, OSD, logging, MSP/CRSF telemetry and PWM output run from the FC
  scheduler.
- SBUS RX inversion relies on the ESP32-C6 HP/LP line-inversion capability.

## License

This firmware is licensed under GPL-3.0 because it contains code derived from
iNav, which is GPL-3.0. The full license text is in `COPYING`.
