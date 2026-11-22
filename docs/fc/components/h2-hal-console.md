# H2 — Console HAL

Status: implemented; HIL verified
Layer: L1
Milestone: V0
Depends on: B1

## 1. Purpose

Give the CLI and the MSP router a byte stream over USB Serial/JTAG without
letting `main/` include IDF headers.

## 2. Responsibilities

- Initialise the USB Serial/JTAG driver.
- Read available bytes without blocking.
- Write bytes, blocking only for the duration of the transfer.
- Report the reset reason at boot.

## 3. Interface

`hw/hal_console.h`:

```c
bool halConsoleInit(void);
int  halConsoleRead(uint8_t *buf, int maxLen);   /* 0 when empty */
int  halConsoleWrite(const uint8_t *buf, int len);
uint32_t halConsoleResetReason(void);
```

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `maxLen` | `int` | 0 | 2147483647 | 1 byte | a negative value is rejected with a negative return and no read; a positive value bounds the copy at `buf + maxLen` |
| `len` | `int` | 0 | 2147483647 | 1 byte | a negative value is rejected with a negative return and no write; a positive value bounds the read at `buf + len` |
| write blocking time | `uint32_t` | 5 | 5 | 1 ms | fixed contract; blocking longer than 5 ms is a defect, no counter overflow at 5 ms |

## 4. Behaviour

- `halConsoleRead` returns immediately; 0 means no data.
- `halConsoleWrite` may block up to 5 ms; console/CLI runs in the 100 Hz
  `serial` task, so callers must not use it in the 250 Hz `imu` slot.
- The console is the only ground-station link on this target; no business
  UART is consumed.
- `halConsoleResetReason` returns an encoded reason from the platform.

## 5. Error handling

Init failure is reported to `fcMain`, which continues without a console
rather than aborting. Reads and writes return negative values on driver errors.

## 6. Resource budget

| Item | Value |
|---|---|
| RAM | < 512 B driver buffers |
| Throughput | 115200-equivalent or USB CDC, sufficient for CLI |

## 7. Tests

- Mock: read returns queued bytes then 0; write counts bytes.
- HIL: banner appears on the host terminal after flash.
- Failure: no host attached does not block the periodic loops.
- Failure: the mock reports a driver error; `halConsoleRead` and
  `halConsoleWrite` return a negative value and the caller stops instead of
  spinning.
- Overflow: a line longer than the caller's buffer is delivered in chunks of at
  most `maxLen` (a 300-byte line with `maxLen == 16` returns 16 bytes per call)
  and no byte is written past `buf + maxLen`.
- Reject: `maxLen == 0` returns 0 and performs no read; a NULL `buf` with
  `maxLen > 0` returns a negative value.

## 8. Acceptance evidence

Terminal capture of the banner; a read loop that returns 0 when idle.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Whether to keep a text prompt | yes, `fc> ` |
