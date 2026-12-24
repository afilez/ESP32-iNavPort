# ESP32-S3 SuperMini — Second Platform

Status: **platform bring-up, board in hand (2026-10-28); wired and building
(2026-11-10)**. Confirmed on the bench: ESP32-S3 QFN56 rev v0.2, 4 MiB quad
flash (XMC), **2 MiB quad PSRAM** (init OK under a quad configuration,
GPIO33-37 therefore free), 40 MHz crystal, native USB-Serial/JTAG console,
WS2812 on GPIO48 off-header, 13 named GPIO on the headers (§1.1). `esp32s3/`
and the `FC_S3_GY87` target are now wired and building. The target was flashed
on 2026-11-19 and boots to the CLI at 240 MHz; HIL/peripheral bench validation
and the strap measurements are still pending. Build facts:
`docs/fc/evidence/ESP32S3/bringup/p01-build.md`; flash/runtime smoke test:
`docs/fc/evidence/ESP32S3/bringup/p02-flash-240.md`. This document records the
decisions taken so the port does not re-litigate them later.

Reference for every capability claim below: ESP-IDF v5.5.6 headers under
`/home/felix/esp/esp-idf`, checked 2026-10-27.

## 1. Board

| Item | Value | Source / status |
|---|---|---|
| Chip | ESP32-S3, QFN56, **revision v0.2** | `esptool.py flash_id`, 2026-10-28 |
| Flash | 4 MiB, in-package, **XMC**, quad data lines (eFuse) | `flash_id`; "Embedded Flash 4MB (XMC)" |
| PSRAM | 2 MiB, in-package, 3.3 V ("AP_3v3"), **quad mode verified** | `flash_id` feature line + probe build 2026-10-28: quad init succeeded, `esp_psram_get_size()` = 2 097 152, largest block 2 064 384 |
| Crystal | 40 MHz | `flash_id` |
| Console bus | USB-Serial/JTAG (native, no bridge chip) | `flash_id` "USB mode"; `lsusb` 303a:1001 |
| Bench unit MAC | 1c:29:04:c7:8d:34 | `flash_id` |
| Header | 2 x 9 P | measured, see §1.1 |
| Cores | 2 x Xtensa LX7, 240 MHz | `SOC_CPU_CORES_NUM=2` |
| HP SRAM | 512 KiB | datasheet |
| LP SRAM | 16 KiB RTC | datasheet |
| MMU | flash mapping only, 1 peripheral, fixed 64 KiB page | `SOC_MMU_PERIPH_NUM=1`; no `SOC_MMU_PAGE_SIZE_CONFIGURABLE` |
| PWM | 8 x LEDC (14 bit) + 12 x MCPWM | `SOC_LEDC_CHANNEL_NUM=8`; `SOC_MCPWM_GROUPS=2`, 3 operators, 2 comparators |
| UART | 3 x HP, 128 B FIFO, **no LP UART** | `SOC_UART_NUM=3`; no `SOC_LP_UART_FIFO_LEN` |
| UART DMA | 1 x UHCI | `SOC_UHCI_NUM=1` |
| USB | OTG + USB Serial/JTAG, separate controllers | `SOC_USB_OTG_SUPPORTED`, `SOC_USB_SERIAL_JTAG_SUPPORTED` |

`FH4R2P` is not an Espressif part number. The standard part is **FH4R2**; the
trailing P is a seller convention for "with PSRAM". The probe above is
consistent with FH4R2 (4 MiB flash + 2 MiB PSRAM in package). `flash_id` alone
cannot report the PSRAM data-line count, so quad-vs-octal was settled
empirically instead — the part is quad, see §7 item 2.

## 1.1 Header pinout (physical inspection, 2026-10-28)

Orientation: USB-C port facing up (away from the viewer), i.e. the header runs
vertically on each side of the board. Both columns are numbered top to bottom.

| Position | Left header | Right header |
|---|---|---|
| 1 | TX | 5V |
| 2 | RX | GND |
| 3 | GPIO1 | 3.3V |
| 4 | GPIO2 | GPIO13 |
| 5 | GPIO3 | GPIO12 |
| 6 | GPIO4 | GPIO11 |
| 7 | GPIO5 | GPIO10 |
| 8 | GPIO6 | GPIO9 |
| 9 | GPIO7 | GPIO8 |

Counts:

- Named GPIO on the headers: **13** (`GPIO1`..`GPIO13`); the left column is
  ascending 1..7, the right column descending 13..8 below the power pins.
- `TX` / `RX` are the UART0 pads: the ESP32-S3 IOMUX defaults are U0TXD =
  **GPIO43** and U0RXD = **GPIO44**
  (`components/soc/esp32s3/include/soc/uart_pins.h:23-24`), and the silkscreened
  header pads carry those two signals. The console runs on USB Serial/JTAG, so
  UART0 is free for business use and both pads are usable.
- Power pins exposed: 5V, GND and 3.3V, exactly **one pad each** — there is a
  single GND pad on the whole board, so every external device must share that
  one ground node.

Unconfirmed and deliberately not asserted here: which pad or button drives the
BOOT strap. PSRAM is settled — quad, so GPIO33-37 are **not** consumed (an octal
part fails to initialise under a quad configuration, whereas this board reported
the full 2 MiB). See §7 item 2.

Onboard WS2812: data input is **GPIO48** (user-confirmed, 2026-10-28). GPIO48 is
not broken out to either header, so the LED costs no header GPIO and no pin
budget; it is also unavailable for external use without a flywire to the LED
pad. Only the LED's DIN is relevant — the board does not expose its DOUT.

## 1.2 Back-side pads (spare, not used)

Recorded 2026-10-28 from the reverse side of the board, USB port facing up. This
view is **mirrored** relative to §1.1: the left 2.54 mm header column seen from
the back is the front-right column, so it starts at 5V.

Three columns of solder pads sit inboard of the headers. Order is top to bottom;
the commas in the user's description mark physical gaps, so the rows below are
**order only** and must not be read as an even pitch.

| Order | Leftmost column | Middle-left column | Right column (starts at TX) |
|---|---|---|---|
| 1 | 34 | 38 | 48 |
| 2 | 33 | 37 | 47 |
| 3 | 21 | 36 | 46 |
| 4 | 18 | 35 | 45 |
| 5 | 17 | | 42 |
| 6 | 16 | | 41 |
| 7 | 15 | | 40 |
| 8 | 14 | | 39 |

These pads are solder-only (no 2.54 mm header) and are **not** part of the pin
budget in §3; the user's intent is to keep them as a memory of what is reachable,
not to use them.

Datasheet context for the numbers above (reference, **not measured on this
board**):

- 39-42 are the JTAG pads (MTCK/MTDO/MTDI/MTMS).
- 45 and 46 are strapping pads.
- 48 drives the onboard WS2812 (§1.1).
- 43/44 do not appear in any column; they are the front `TX`/`RX` header pads,
  i.e. U0TXD=43 / U0RXD=44 (§1.1).
- 22-32 do not appear: 22-25 do not exist on the S3, 26-32 are the flash/PSRAM
  SPI lines.
- 33/34 are listed because PSRAM is quad; on an octal part they would be taken
  (§7 item 2).
- 19/20 are not listed here; they are the native USB D-/D+ pair.

## 2. Differences that change the architecture

1. **No LP UART.** `esp32c6/lp_core/` and `esp32c6/hal_lp_uart.*` cannot be
   ported. The C6 MSP airspeed path depends on the LP core moving bytes into an
   LP SRAM ring; on S3 the same data must arrive on an HP UART. The
   "consume on completion" rule from `AGENTS.md` still applies.
2. **Three HP UARTs cover the three business ports.** Console moves to USB
   Serial/JTAG, as on the C6 target, which frees UART0.
3. **One UHCI.** Only one UART can use DMA at a time. Give the DMA slot to CRSF
   at 420 kbaud; the other ports stay interrupt-driven or polled.
4. **Two cores.** Control and attitude can be pinned to core 1, protocol,
   console and OTG to core 0. `main/sched/scheduler.h` exposes a single callback
   table today and would need per-core registration.
5. **MMU page is fixed at 64 KiB**, giving a 16 MiB flash window. The C6
   `CONFIG_MMU_PAGE_SIZE` setting has no counterpart here and must not be
   assumed.
6. **The FPU exists but stays unused.** The fixed-point rule is a portability
   contract across C6, S3 and STM32; S3 having an FPU is not a reason to
   introduce float.

## 3. Pin budget

The current S3 instance needs 3 UART x 2 = 6 pins, I2C = 2, PWM = 7, total 15.

Measured header (§1.1): **13 named GPIO** plus `TX`/`RX`, which are UART0 on
GPIO43/GPIO44. The earlier 14-16 estimate was optimistic — power/ground cost 5
pads out of the 18, not 2-4.

| Budget | Available | After 3 UART + I2C | Left for PWM |
|---|---|---|---|
| Named GPIO only | 13 | 5 | **5** |
| Named GPIO + TX/RX released to business use | 15 | 7 | **7** |

Both rows are short of the 9 PWM channels the C6 targets drive, so at least one
of these must hold:

- cap the S3 target at 5-7 PWM channels, or
- generate servo PWM outside the MCU (SBUS decoder board), or
- use a board with more exposed pins (DevKitC-1 class).

This is a board-level constraint, not a firmware one. The adopted S3
configuration follows `docs/fc/s3-platform-float-kernel-plan.md` §3.3.2:
UART0 = GPIO43/44, the second HP UART = GPIO1/2, I2C = GPIO3/4, the third HP UART = GPIO5/6, and the
left-column pin 9 = GPIO7 is the high-index PWM. The right-side header
GPIO8..GPIO13 supplies the other six PWM slots, giving **7 PWM slots**:

| Output slot | GPIO | Header position |
|---:|---:|---|
| PWM0 / MOTOR | 9 | right column, position 8 |
| PWM1..4 / SERVO | 10, 11, 12, 13 | right column, positions 7..4 |
| PWM5 / SERVO | 8 | right column, position 9 |
| PWM6 / SERVO | 7 | left column, position 9 |

The back-side solder pads (§1.2) remain reserved and are not part of this
binding. GPIO48 is the onboard WS2812 DIN.

The back-side solder pads in §1.2 are deliberately excluded from this budget.
Soldering 20 more signals would close the PWM gap on paper, but it is not the
planned path and the pad pitch is unmeasured.

CPU load: the S3 scheduler reports the single-core-equivalent aggregate from
both shards to the CLI (`status`/`tasks`). MSP `STATUS_EX` and
`MSP2_INAV_STATUS` divide that aggregate by two, so the Configurator sees the
per-core average (for example the 2026-11-19 capture: CLI 64% -> MSP 31%). CLI output is unchanged.

## 4. UART line inversion (correction of a previous claim)

The earlier statement that the C6/S3 UARTs cannot invert is **wrong**. Both
invert in hardware:

- `components/hal/include/hal/uart_types.h:98-104`:
  `UART_SIGNAL_RXD_INV`, `UART_SIGNAL_TXD_INV`
- `components/esp_driver_uart/include/driver/uart.h:269`:
  `uart_set_line_inverse()`
- C6 LP UART has its own bits:
  `components/soc/esp32c6/register/soc/lp_uart_reg.h:696,703`

Consequences for SBUS (100000 baud, 8E2, inverted 3.3 V TTL):

- No external inverter is needed. Configure `UART_PARITY_EVEN`,
  `UART_STOP_BITS_2`, then `uart_set_line_inverse(RXD_INV | TXD_INV)`.
- Frame: 25 bytes, `0x0F`, 22 bytes of 16 channels x 11 bit, one flags byte,
  `0x00`; 14 ms normal or 7 ms high-speed.
- RX and TX should use separate wires. A shared wire needs open-drain plus
  direction control; SBUS sources are normally push-pull and must not be tied
  together.
- One SBUS RX pin replaces eight PWM input pins; one SBUS TX pin can drive a
  decoder board that produces every servo PWM channel. This is the cheapest way
  around the header limit, at the cost of 1-2 frames of decoder latency and a
  separate servo supply.

## 5. USB OTG role

OTG is an auxiliary bus, not a flight link.

- Allowed: configuration tool, USB storage for blackbox export, HID, standard
  CDC devices, low-rate sensor bridges.
- Not allowed: CRSF receiver, ESC control, or anything whose frame timing
  matters. USB is host-polled and hot-pluggable.
- The project binds protocols at build time through `TARGET_*`. OTG devices are
  enumerated at runtime, so they must live in a separate layer and must not be
  registered in `uart_manager`'s business port table.
- Vendor bridges such as CH34x and CP210x need their own host driver; that is a
  known cost, not a blocker.

## 6. Rejected options

| Option | Why rejected |
|---|---|
| USB HUB plus several CH340 | Three HP UARTs already cover the three business ports; the shortage is GPIO, which USB cannot fix. Adds vendor drivers, hub power and non-deterministic latency. |
| PCA9685 for servo PWM | 4096 steps over 20 ms = 4.88 us per step; the 1000-2000 us band carries about 205 steps (~7.7 bit), plus internal RC drift and integer prescale. Worse than the on-chip 1.22 us LEDC / ~0.3 us MCPWM. |

## 7. Gate for starting the port

| # | Item | State |
|---|---|---|
| 1 | Board in hand; `esptool.py flash_id` confirms die, flash size and revision | **DONE** 2026-10-28: S3 QFN56 rev v0.2, 4 MiB XMC quad flash, 2 MiB PSRAM, 40 MHz, USB-Serial/JTAG |
| 2 | A minimal IDF build confirms `esp_psram_get_size()` = 2 MiB and whether PSRAM is quad or octal (the latter claims GPIO33-37) | **DONE** 2026-10-28: quad config initialised, 2 097 152 bytes reported, largest block 2 064 384 → **quad PSRAM, GPIO33-37 free** |
| 3 | Header pinout measured: usable GPIO count, RGB LED pin, PSRAM pin usage | **PARTIAL** — 13 named GPIO counted (§1.1); WS2812 on GPIO48 (not on a header, no budget cost); PSRAM usage settled by item 2; `TX`/`RX` settled as UART0 GPIO43/44; strap pads still unknown |
| 4 | The C6 target has passed its own acceptance gate; porting must not split attention | **N/A** — the IBUS2 target no longer exists (removed in the target refactor), so this gate has no object; the S3 port is independent of it |

## 8. Out of scope in this revision (historical 2026-10-28)

Runtime validation and flashing were out of scope for this revision. That state
changed on 2026-11-19: `FC_S3_GY87` was flashed, boots to the CLI at 240 MHz,
and `status`/`tasks` were read (see
`docs/fc/evidence/ESP32S3/bringup/p02-flash-240.md`). NVS, peripheral
behaviour and HIL/flight validation remain unverified. The wiring and build
facts are in `docs/fc/evidence/ESP32S3/bringup/p01-build.md`.

## 9. Bench notes (2026-10-28)

Observed while closing gate items 1-2. These are workflow facts, not decisions.

- **Flashing needs a physical reset afterwards.** Any host-initiated reset on the
  native USB-Serial/JTAG drops the chip into download mode
  (`rst:0x15 (USB_UART_CHIP_RESET)`, `boot:0x23 (DOWNLOAD(USB/UART0))`). Neither
  esptool's hard-reset sequence nor pyserial DTR/RTS pulses brought the app back
  up; pressing the board's RST key did. Expect "flash, then press RST".
- **Do not hold RTS high when reading the console.** RTS maps to EN on this
  peripheral; opening the port with RTS asserted parks the chip in reset and
  nothing is printed. Open with `dtr=False, rts=False`.
- **xtensa toolchain is a separate install.** The host only had the RISC-V
  toolchain for the C6; S3 needs `idf_tools.py install xtensa-esp-elf`. After
  install, `idf_tools.py export` still did not add the xtensa path on this host,
  so builds prepended
  `$IDF_TOOLS_PATH/tools/xtensa-esp-elf/esp-14.2.0_20260121/xtensa-esp-elf/bin`
  to `PATH` manually.
- The probe project that produced the PSRAM numbers was a throwaway tree under
  `/tmp/opencode/s3_probe` (not in this repository) and is not part of the port.
