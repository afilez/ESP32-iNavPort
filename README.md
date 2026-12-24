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
| UART1 | GNSS | TX GPIO6, RX GPIO7 | full duplex, 9600 |
| ADC | Battery voltage/current | ADC input 1 GPIO0, input 2 GPIO1 | ADC1_CH0/CH1, 12-bit, 12 dB |
| LP UART | MSP airspeed sensor | TX GPIO5, RX GPIO4 | full duplex, 115200 |
| I2C | GY-87 IMU / baro / compass | SCL GPIO2, SDA GPIO3 | 400 kHz |
| PWM candidates 0..8 | Actuator output | GPIO20, 19, 18, 14, 9, 0, 1, 6, 7 | 50 Hz; 0/1/6/7 only when ADC/UART1 functions are inactive |

GPIO7 is not ADC-capable, so the two ADC channels use GPIO0/1 and UART1 uses
GPIO6/7. GPIO0/1/6/7 remain default PWM candidates while their ADC/UART1
functions are inactive.

Reserved board pins: GPIO8 (WS2812 DIN), GPIO15 (status LED), GPIO13 (USB D+).
GPIO5 is claimed by the LP UART TX pad (`TARGET_LP_UART_TX_ENABLE=1`), so the
LP path is dual-duplex. Console output and flashing use the
ESP32-C6 USB-Serial/JTAG port, so UART0 stays free for the receiver.

`FC_S3_GY87` pin and port assignment:

| Link | Protocol | Pins | Direction |
|---|---|---|---|
| UART0 | Receiver CRSF | TX GPIO43, RX GPIO44 | full duplex, 420000 |
| UART1 | GNSS | TX GPIO1, RX GPIO2 | full duplex, 9600 |
| I2C | GY-87 IMU / baro / compass | SCL GPIO3, SDA GPIO4 | 400 kHz |
| third HP UART | MSP airspeed sensor | TX GPIO5, RX GPIO6 | full duplex, 115200 |
| PWM 0..6 | Actuator output | GPIO9, 10, 11, 12, 13, 8, 7 | 50 Hz, range configurable |
| WS2812 | Onboard strip | GPIO48 | data |

The S3 digital-side 9-pin mapping follows
`docs/fc/s3-platform-float-kernel-plan.md` §3.3.2. The right-side header
GPIO8..GPIO13 supplies six of the seven PWM slots; GPIO7 is the high-index
slot. The back-side solder pads remain reserved and are not part of this
binding.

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
builds and has been flashed; it boots to the CLI at 240 MHz, but runtime/bench
validation is still pending. `TARGET_ESP32C6`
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
- `FC_S3_GY87` builds as esp32s3 (609840-byte binary, 2026-11-19, application
  `-O2`); flashed on 2026-11-19 and verified to boot to the CLI at 240 MHz.
  HIL, peripheral bench tests and flight validation are still pending. See
  `docs/fc/evidence/ESP32S3/bringup/p02-flash-240.md`.
- The FC entry point is `main/main.c` -> `fcMain()`; sensor, attitude, control,
  navigation, OSD, logging, MSP/CRSF telemetry and PWM output run from the FC
  scheduler.
- SBUS RX inversion relies on the ESP32-C6 HP/LP line-inversion capability.

## License

This firmware is licensed under GPL-3.0 because it contains code derived from
iNav, which is GPL-3.0. The full license text is in `COPYING`.
