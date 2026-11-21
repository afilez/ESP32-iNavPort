# H4 — GNSS UART Accessors

Status: implemented; current contract
Layer: L1
Milestone: V0
Depends on: B1

## 1. Purpose

Add GNSS names to the existing UART manager so navigation code does not use
IBUS names for a GNSS port.

## 2. Responsibilities

- Initialise UART1 from `TARGET_PORT1_*` (9600, TX GPIO6 / RX GPIO7).
- Expose read and write accessors with GNSS names.
- Add a GNSS receive buffer size.
- Leave the existing MSP, CRSF and IBUS accessors unchanged.

## 3. Interface

`main/uart/uart_manager.h` additions:

```c
int uartReadGNSS(uint8_t *buf, int maxLen, int timeoutMs);
int uartWriteGNSS(const uint8_t *data, int len);
```

`main/uart/uart_config.h` addition:

```c
#define UART_BUF_GNSS_SIZE  256
```

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `UART_BUF_GNSS_SIZE` (RX ring) | `int` macro, bytes | 256 | 256 | 1 byte | Build-time constant; a frame longer than the ring cannot be buffered intact |
| `maxLen` (read) | `int`, bytes | 1 | 256 | 1 byte | `<= 0` returns 0; a value above the ring size cannot be satisfied in one call |
| `len` (write) | `int`, bytes | 1 | 256 | 1 byte | `<= 0` returns 0; the HAL accepts any length it is given |
| `timeoutMs` | `int`, milliseconds | 0 | 2147483 | 1 ms | `int` ms; the STM32 HAL scales by 1000, so 2147484 and above overflow |
| Baud rate (`TARGET_PORT1_BAUD`) | `uint32`, bit/s | 9600 | TBD | 1 bit/s | Fixed at build time; a rate the driver rejects makes `uartInit()` return `false` |

## 4. Behaviour

- `uartReadGNSS` maps to port 1. It returns bytes read, or 0 on timeout/error.
- `uartWriteGNSS` maps to port 1 and returns bytes written.
- The port is initialised by `uartInit()` when `TARGET_PORT1_ENABLE` is set.
- Buffer size 256 covers several NMEA sentences plus a UBX NAV-PVT burst.

## 5. Error handling

Same contract as the existing accessors: non-positive return means no data or
error; the caller never blocks longer than `timeoutMs`.

## 6. Resource budget

| Item | Value |
|---|---|
| RAM | 256 B RX ring plus driver buffers |
| Bus duty | < 10% at 5 Hz NMEA/UBX |

## 7. Tests

- Mock UART: read returns queued bytes, write counts bytes.
- HIL: a host sends a known NMEA sentence; `uartReadGNSS` returns it intact.
- Regression: existing MSP/CRSF/IBUS accessors still pass their tests.
- Failing input: `maxLen <= 0` returns 0 and consumes no bytes.
- Failing input: an empty ring with `timeoutMs = 0` returns 0 immediately, without blocking.
- Failing input: `uartWriteGNSS` with `len <= 0` returns 0 and writes nothing.

## 8. Acceptance evidence

Mock test output, a captured NMEA sentence from HIL, existing tests green.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Whether GNSS needs a TX path before V5 | yes, for UBX configuration |
| 2 | Highest baud rate the GNSS port must support (the ESP32-C6 driver and the STM32F401 divisor do not share an upper bound, so the table leaves it `TBD`) | 9600, the current binding |
