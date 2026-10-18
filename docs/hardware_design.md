# UART Hardware Design

ESP32-C6 has three UART controllers. This document explains the selection decision.

## Available UARTs

| | HP UART 0 | HP UART 1 | LP UART 0 |
|---|---|---|---|
| Baud rate | up to 5 Mbps | up to 5 Mbps | limited (see below) |
| FIFO | 128 bytes | 128 bytes | 8 bytes |
| Flow control | RTS/CTS | RTS/CTS | none |
| IrDA / RS485 | supported | supported | not supported |
| GPIO mapping | fixed (16/17) | GPIO matrix, configurable | fixed pins (silicon-definied) |
| CPU host | HP RISC-V core | HP RISC-V core | LP RISC-V core / HP via LP driver |
| Deep-sleep wake | no | no | yes |

## LP UART Limitations

The LP UART is designed for ultra-low-power operation, not general-purpose serial I/O.

1. **Tiny 8-byte FIFO** — HP UARTs have 128-byte FIFO buffers. LP UART only 8 bytes.
   For continuous data streaming (CRSF at 420000bps, ~42k chars/sec) this is insufficient.
2. **Fixed pins** — LP UART pins are hardcoded in silicon, configurable only through LP IO MUX.
   No LP GPIO matrix available.
3. **Baud-rate divider bug** (fixed in ESP-IDF 5.4+ / 6.0+ as of March 2025):
   When the baud rate requires a secondary divider (`LP_UART_SCLK_DIV_NUM > 0`),
   the divider value is silently ignored, producing `expected_baud * (div+1)`.
   For example, requesting 2400bps yields 4800bps.
4. **LP CPU ownership** — The LP UART is owned by the low-power RISC-V core.
   Using it from the HP side requires the LP UART device driver (`lp_core_uart.h`)
   which adds ULP programming overhead.

## Selection

**UART0** (fixed GPIO16/17) — MSP airspeed sensor at 57600bps.
**UART1** (configurable via GPIO matrix) — CRSF/IBUS telemetry at 420000bps.

LP UART is unsuitable for this application. All serial I/O uses HP UART only.
