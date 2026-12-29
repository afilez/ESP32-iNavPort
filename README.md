# ESP32-iNavPort

Chinese documentation: [README.zh-CN.md](README.zh-CN.md) · [iNav implementation differences (Chinese)](docs/fc/inav-implementation-differences.zh-CN.md)

Flight controller (FC) firmware for ESP32-C6 and ESP32-S3, ported from
**iNav 8.0.0**. Ports are protocol-agnostic resources and protocols are bound at
runtime, so the supported protocol set is open-ended. All board-specific pins,
capabilities and default bindings live in a build-time **TARGET**; the shared FC
stack (sensors, attitude, control, navigation, OSD, logging, MSP/CRSF
telemetry, PWM output) is platform-independent C11 under `main/` and `hw/`.

Current build-time TARGETs:

| TARGET | Platform | Purpose |
|---|---|---|
| `FC_C6_GY87` | ESP32-C6 | C6 board with GY-87 IMU/baro/compass; production target |
| `FC_C6_NOGYRO` | ESP32-C6 | C6 20P no-sensor/no-I2C variant using the candidate S output model |
| `FC_S3_GY87` | ESP32-S3 | S3 SuperMini with GY-87; runtime/bench status is unverified (see Status) |

`stm32f401/` sources are retained for reference only; there is no STM32 target
selector and they are not part of the ESP-IDF build.

## Hardware

Board on the bench: **ESP32-C6FH4** (QFN32), single HP RISC-V core + LP core,
160 MHz, **no FPU**, 4 MiB in-package flash, 512 KiB HP SRAM + 16 KiB LP SRAM.
The shared control/attitude/navigation core uses fixed-point arithmetic on the
C6. See `AGENTS.md` §HARDWARE LIMITS for the measured SRAM/MMU/serial-port
limits.

The full 4 MiB flash is used by a single custom, no-OTA partition table
(`partitions.csv`): NVS 64 KiB at `0x9000`, `phy_init` 4 KiB at `0x19000`, and
one factory app partition of `0x3E0000` (3.875 MiB) at `0x20000`. There is no
`otadata`, no OTA slot and no coredump partition; see
`docs/fc/partition-layout.md`.

### `FC_C6_GY87` pin and port assignment

Default bindings (protocols are runtime-configurable). CLI and Configurator
use FC logical UART indices `UART1`/`UART2`/`UART3` (virtual port IDs `0/1/2`);
the chip peripheral is listed separately.

| Logical port / function | Chip peripheral | Default protocol / use | Pins | Mode / rate |
|---|---|---|---|---|
| Logical UART1 (virtual ID 0) | UART0 | Receiver CRSF | TX GPIO16, RX GPIO17 | full duplex, 420000 |
| Logical UART2 (virtual ID 1) | UART1 | GNSS | TX GPIO6, RX GPIO7 | full duplex, 9600 |
| Logical UART3 (virtual ID 2) | LP UART | MSP airspeed sensor | TX GPIO5, RX GPIO4 | full duplex, 115200 |
| I2C | I2C0 | GY-87 IMU / baro / compass | SCL GPIO2, SDA GPIO3 | 400 kHz |
| ADC | ADC1 | Battery voltage/current | logical input 1 = GPIO0 (ADC1_CH0); input 2 = GPIO1 (ADC1_CH1) | 12-bit, 12 dB |

Candidate S outputs are S1..S12 with a 12-channel active hardware PWM cap:
S1=GPIO20, S2=GPIO19, S3=GPIO18, S4=GPIO14, S5=GPIO9 (BOOT strapping),
S6=GPIO0 (ADC1_CH0), S7=GPIO1 (ADC1_CH1), S8=GPIO8 (WS2812 DIN),
S9=GPIO4 (logical UART3 RX), S10=GPIO5 (logical UART3 TX),
S11=GPIO6 (logical UART2 TX), S12=GPIO7 (logical UART2 RX).

GPIO2/3 (I2C SCL/SDA) and GPIO15 (status LED) are statically excluded from the
S pool; GPIO16/17 (logical UART1) are not candidates. GPIO13 is reserved for
USB D+. GPIO7 is not ADC-capable, so the two ADC channels use GPIO0/1 and
logical UART2 uses GPIO6/7. S candidates remain available only when their
shared ADC/UART1/LED functions are inactive; the active mapping is frozen at
boot and mapping-related changes take effect after reboot.

GPIO5 is claimed by the LP UART TX pad (`TARGET_LP_UART_TX_ENABLE=1`), so the
LP path is dual-duplex. Console output and flashing use the
ESP32-C6 USB-Serial/JTAG port, so the chip UART0 stays free for the receiver.

Annotated S-port diagrams: [FC_C6_GY87](docs/images/C6-SuperMini-FC_C6_GY87.png),
[FC_C6_NOGYRO](docs/images/C6-SuperMini-FC_C6_NOGYRO.png).

### `FC_S3_GY87` pin and port assignment

| Logical port / function | Chip peripheral | Default protocol / use | Pins | Mode / rate |
|---|---|---|---|---|
| Logical UART1 (virtual ID 0) | UART0 | Receiver CRSF | TX GPIO43, RX GPIO44 | full duplex, 420000 |
| Logical UART2 (virtual ID 1) | UART1 | GNSS | TX GPIO1, RX GPIO2 | full duplex, 9600 |
| Logical UART3 (virtual ID 2) | third HP UART | MSP airspeed sensor | TX GPIO5, RX GPIO6 | full duplex, 115200 |
| I2C | I2C0 | GY-87 IMU / baro / compass | SCL GPIO3, SDA GPIO4 | 400 kHz |
| S outputs S1..S7 | LEDC/MCPWM | Motor/servo output | GPIO9, 10, 11, 12, 13, 8, 7 | 50 Hz, range configurable |
| WS2812 | RMT | Onboard strip | GPIO48 | data |

The S3 digital-side 9-pin mapping follows
`docs/fc/s3-platform-float-kernel-plan.md` §3.3.2. The right-side header
GPIO8..GPIO13 supplies six of the seven PWM slots; GPIO7 is the high-index
slot. The board has no discrete status LED, no LP UART, and no confirmed ADC
pin mapping (ADC defaults remain `NONE`). The back-side solder pads remain
reserved and are not part of this binding. S3 runtime claims (image size, flash,
240 MHz, 100 Hz, load) remain unverified until re-measured.

### `FC_C6_NOGYRO` pin and port assignment

20-pin SuperMini layout with no physical sensors and no I2C. UART pins are the
same fixed pads as `FC_C6_GY87` (logical UART1 / chip UART0 TX/RX GPIO16/17,
logical UART2 / chip UART1 TX/RX GPIO6/7, logical UART3 / LP UART RX/TX
GPIO4/5, ADC logical inputs GPIO0/1 with defaults `NONE`). The factory serial
default is logical UART1 = `SERIAL_RX` with SBUS 100000 8E2 inverted (simplex
RX, RX GPIO17 only, GPIO16 released); logical UART2/3 default to `NONE`.
Candidate S outputs are S1..S14 on GPIO20, 19, 18, 14, 9, 0, 1, 8, 4, 5, 6, 7,
2, 3 with a 12-channel active hardware PWM limit; S5=GPIO9 is BOOT strapping,
S6/S7=GPIO0/1 are ADC, S8=GPIO8 is WS2812 DIN, S9..S12 are logical UART3/2,
and S13/S14=GPIO2/3 are plain PWM because this TARGET has no I2C. GPIO15
(status LED) is statically excluded and GPIO16/17 are reserved for logical
UART1. See `main/targets/FC_C6_NOGYRO.h` and
`docs/fc/candidate-output-model-design.md`.

The receiver link is bound at runtime through the serial usage table: CRSF at
420000, SBUS at 100000 8E2 with RX inversion, IBUS at 115200. The LP UART is
read by the LP core and handed to the HP core through an LP SRAM ring buffer.

## Target instances

A TARGET instance fixes the board pins and the default port capabilities.
Selection is a Kconfig choice in `main/Kconfig.projbuild`
(`TARGET_FC_C6_GY87`, `TARGET_FC_C6_NOGYRO`, `TARGET_FC_S3_GY87`);
`tools/target.sh list` prints the selectable targets. `sdkconfig.defaults` is
the shared baseline and `sdkconfig.defaults.fc_s3_gy87` /
`sdkconfig.defaults.fc_c6_nogyro` are per-target overlays. `tools/target.sh`
generates `build-targets/<TARGET>/` and its derived `sdkconfig` from these
tracked defaults, so a fresh checkout is reproducible and no ignored sdkconfig
is required.

`TARGET_ESP32C6` and `TARGET_ESP32S3` are the platform macros.
`TARGET_STM32F401` remains a platform macro, but there is no STM32 target
selector.

## Repository layout

```
.
├── main/        shared FC application layer (protocol/, bridge/, uart/, rc/,
│                sensors/, attitude/, control/, nav/, osd/, config/, cli/, ...)
├── hw/          platform-independent HAL interfaces (hal_uart.h, ...)
├── esp32c6/     ESP-IDF HAL + LP core program
├── esp32s3/     ESP-IDF HAL + dual-core scheduler
├── stm32f401/   retained platform sources (not built)
├── test/        host CTest suite (CMake)
├── tools/       build/verify scripts, host probes, reference snapshots
├── bench/       standalone bench projects
├── docs/        hardware docs + FC contracts (entry: docs/fc/README.md)
├── third_party/ libfixmath (vendored, MIT; see THIRD_PARTY.md)
└── mech/        SuperMini base mechanical files
```

Architecture: protocol drivers (`msp/crsf/ibus/sbus`, ...) -> `uart_manager` /
`console` / `msp_serial` -> runtime usage table in `main/uart/serial_port.c`
(port slots 0..2 UART, USB VCP slot, BLE slot) -> `hw/hal_uart.h` ->
`esp32c6|esp32s3|stm32f401/hal_uart.c`. The FC entry point is `main/main.c`
(`app_main()`) -> `fcMain()` in `main/fc_main.c`; see
`docs/hardware_design.md` for the port model.

## Documentation and AI reading guide

- `AGENTS.md` — project rules, hardware limits, port model, build targets,
  conventions, reference/toolchain locations. Start here.
- `docs/fc/engineering-rules.md` — mandatory evidence/behaviour rules
  (no invented behaviour; iNav 8.0.0 and user/board facts are authoritative).
- `docs/fc/README.md` — current FC documentation index (contracts, components,
  design notes, archived records).
- `docs/fc/03-interface-and-acceptance.md`, `docs/fc/acceptance.yaml`,
  `docs/fc/02-coordinate-and-units.md`, `docs/fc/components/README.md` —
  interface/acceptance contracts, units and component contracts.
- `docs/hardware_design.md`, `docs/esp32s3_supermini_platform.md`,
  `docs/fc/partition-layout.md`, `docs/fc/provisioning.md` — board, platform
  and deployment facts.
- `docs/archive/` and `docs/fc/evidence/` are frozen historical records, not
  current contracts or behaviour sources.

Suggested AI reading order: `AGENTS.md` -> `docs/fc/engineering-rules.md` ->
`docs/fc/README.md` -> `docs/fc/03-interface-and-acceptance.md` ->
`docs/fc/components/README.md` -> relevant component doc/code. For symbol
lookup, `AGENTS.md` requires `codebase-memory-mcp` (project
`ESP32-iNavPort`) before `grep`/`glob`.

## Toolchain and reference repositories

The project uses local symlinks under `tools/reference/` so tools and
references are reached through stable in-project paths. These symlinks are
machine-local and ignored by Git; recreate them on a fresh checkout (replace
the placeholders with the local checkout directories):

```bash
ln -s <path-to-esp-idf>           tools/reference/esp-idf
ln -s <path-to-inav-8.0.0>        tools/reference/inav
ln -s <path-to-inav-configurator> tools/reference/inav-configurator
ln -s <path-to-inav-7.1.0-rc1>    tools/reference/inav-7.1.0-rc1
```

| Symlink | Source checkout | Role |
|---|---|---|
| `tools/reference/esp-idf` | local ESP-IDF v5.5.6 checkout | ESP-IDF toolchain |
| `tools/reference/inav` | local iNav 8.0.0 checkout | iNav 8.0.0 behavioural reference (authoritative) |
| `tools/reference/inav-configurator` | local iNav Configurator 8.0.1 checkout | iNav Configurator 8.0.1 reference |
| `tools/reference/inav-7.1.0-rc1` | local iNav 7.1.0-RC1 checkout | old iNav 7.1.0-RC1 reference (directory name is misleading) |

Tracked reference snapshots (committed, no external checkout needed):
`tools/reference/inav-8.0.0-locations.md`,
`tools/reference/inav-8.0.0-settings.yaml`,
`tools/reference/project-authority-settings.yaml`.

## Build

ESP-IDF v5.5.6 is expected. Load the toolchain either through the symlink or
`$IDF_PATH`:

```bash
export IDF_PATH="$PWD/tools/reference/esp-idf"
. "$IDF_PATH/export.sh"
```

Preferred (one build tree per TARGET, sdkconfig derived from tracked defaults):

```bash
tools/target.sh list
tools/target.sh build FC_C6_GY87
tools/target.sh build FC_C6_NOGYRO
tools/target.sh build FC_S3_GY87
```

Equivalent direct IDF commands (C6 GY87 example):

```bash
. tools/reference/esp-idf/export.sh
idf.py -B build-targets/FC_C6_GY87 -D SDKCONFIG=sdkconfig.fc_c6_gy87 \
    -D SDKCONFIG_DEFAULTS="sdkconfig.defaults" build
```

`tools/target.sh` also provides `build-all`, `test`, and
`clean <TARGET>`.

Host tests:

```bash
cmake -S test -B test/build
cmake --build test/build -j
(cd test/build && ctest --output-on-failure)
```

`tools/verify.sh` runs the host tests, fixed-point/plan checks, the FC IDF
build and the default IDF build. `tools/verify-change.sh` selects the smallest
verification set from `git diff`; `tools/check_fixed.sh`,
`tools/check_plan.sh` and `tools/check_deviations.sh` are individual gates;
`tools/sil_run.sh` runs the software-in-the-loop scenarios.

## Flash

Flash the build tree produced by `tools/target.sh` with the same `-B` and
`-D SDKCONFIG` arguments:

```bash
idf.py -B build-targets/FC_C6_GY87 -D SDKCONFIG=sdkconfig.fc_c6_gy87 \
    -p /dev/ttyACM0 flash monitor
```

No BOOT press is needed: the USB-Serial/JTAG port enters download mode
automatically. The app starts from flash after flashing; if the console stays
silent, press RST/EN once (not BOOT).

Post-`erase-flash` setup: re-provision the bench per
`docs/fc/provisioning.md`.

## Host tools

- `tools/crsf_host/` sends CRSF 0x16 channel frames and parses 0x0A airspeed
  telemetry on the receiver/telemetry link.
- `tools/ibus_host/` scans and polls an IBUS sensor bus.
- `tools/msp_probe/` and `tools/msp_test_hub/` exercise the MSP endpoints.
- `tools/tcp_serial_bridge.py`, `tools/udp_serial_bridge.py` bridge serial
  links for Configurator/host testing.
- `tools/inav_import.py`, `tools/param_inav_index_check.py`,
  `tools/check_mag_metadata.py` check iNav provenance/settings metadata.

## Status

- `FC_C6_GY87` is the production target; host tests and the ESP-IDF build are
  the acceptance gate.
- `FC_C6_NOGYRO` is wired as a build target (Kconfig, target header, tracked
  defaults, candidate output tests); board-level validation items remain
  deferred — see `main/targets/FC_C6_NOGYRO.h` and
  `docs/fc/candidate-output-model-design.md` (the older
  `docs/fc/fc-c6-nogyro-design.md` is a superseded historical proposal).
- `FC_S3_GY87` is wired and buildable, but old runtime claims (build size,
  flash, 240 MHz, 100 Hz, load) are unverified and must not be treated as
  facts; re-verify runtime/bench behaviour. See
  `docs/esp32s3_supermini_platform.md` and
  `docs/fc/evidence/ESP32S3/bringup/` for old records only.
- BLE serial transport (`SERIAL_PORT_BLE`) Stage 1 is implemented and
  board-validated on `FC_C6_GY87`; S3 board validation is pending (see
  `docs/fc/ble-msp-transport-design.md`).
- SBUS RX inversion relies on the ESP32-C6 HP/LP and ESP32-S3 HP UART hardware line-inversion capability; STM32 sources are retained and not built.
- Storage accepts only the current `STORAGE_VERSION` (see
  `main/config/storage.h`); there is no migration path for older blobs — use
  CLI `dump`/re-import per `AGENTS.md`.

## License

This firmware is licensed under GPL-3.0 because it contains code derived from
iNav, which is GPL-3.0. The full license text is in `COPYING`.
