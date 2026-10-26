# ESP32-S3 SuperMini — Planned Second Platform

Status: **planned, not started**. Do not add `esp32s3/`, a `TARGET_*` macro or a
Kconfig choice until (a) the board is on the bench and (b) the C6 target has
reached its own acceptance gate. This document records the decisions taken while
the hardware is still absent, so the port does not re-litigate them later.

Reference for every capability claim below: ESP-IDF v5.5.6 headers under
`/home/felix/esp/esp-idf`, checked 2026-10-27.

## 1. Board

| Item | Value | Source / status |
|---|---|---|
| Chip | ESP32-S3FH4R2 (QFN56) | seller marking; confirm with `esptool.py flash_id` |
| Flash | 4 MiB, in-package | FH4 suffix |
| PSRAM | 2 MiB, in-package | R2 suffix |
| Header | 2 x 9 P | board photo; confirm on the bench |
| Cores | 2 x Xtensa LX7, 240 MHz | `SOC_CPU_CORES_NUM=2` |
| HP SRAM | 512 KiB | datasheet |
| LP SRAM | 16 KiB RTC | datasheet |
| MMU | flash mapping only, 1 peripheral, fixed 64 KiB page | `SOC_MMU_PERIPH_NUM=1`; no `SOC_MMU_PAGE_SIZE_CONFIGURABLE` |
| PWM | 8 x LEDC (14 bit) + 12 x MCPWM | `SOC_LEDC_CHANNEL_NUM=8`; `SOC_MCPWM_GROUPS=2`, 3 operators, 2 comparators |
| UART | 3 x HP, 128 B FIFO, **no LP UART** | `SOC_UART_NUM=3`; no `SOC_LP_UART_FIFO_LEN` |
| UART DMA | 1 x UHCI | `SOC_UHCI_NUM=1` |
| USB | OTG + USB Serial/JTAG, separate controllers | `SOC_USB_OTG_SUPPORTED`, `SOC_USB_SERIAL_JTAG_SUPPORTED` |

`FH4R2P` is not an Espressif part number. The standard part is **FH4R2**; the
trailing P is a seller convention for "with PSRAM".

## 2. Differences that change the architecture

1. **No LP UART.** `esp32c6/lp_core/` and `esp32c6/lp_uart_msp.*` cannot be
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

The current instance needs 3 UART x 2 = 6 pins, I2C = 2, PWM = 9, total 17.

A 2 x 9 P header loses 2-4 pins to power and ground, leaving roughly 14-16 GPIO.
With the digital side consuming 8 (three UARTs plus I2C), at most 6-8 remain for
PWM. Therefore one of these must hold:

- keep at most 7 PWM channels on this board, or
- generate servo PWM outside the MCU (SBUS decoder board), or
- use a board with more exposed pins (DevKitC-1 class).

This is a board-level constraint, not a firmware one.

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

1. Board in hand; `esptool.py flash_id` confirms die, flash size and revision.
2. A minimal IDF build confirms `esp_psram_get_size()` = 2 MiB and whether PSRAM
   is quad or octal (the latter claims GPIO33-37).
3. Header pinout measured: usable GPIO count, RGB LED pin, PSRAM pin usage.
4. The C6 target has passed its own acceptance gate; porting must not split
   attention.

## 8. Out of scope in this revision

No code, no `esp32s3/` directory, no `TARGET_*` macro, no Kconfig entry, no
`sdkconfig` change and no partition-table change. The only artefacts are this
document and the C6 hardware-limit additions in `AGENTS.md`.
