# H1 — I2C HAL

Status: implemented (host tests); HIL pending
Layer: L1
Milestone: V0
Depends on: B1

## 1. Purpose

Provide a platform-free I2C interface for the sensor drivers. The C6
implementation wraps the ESP-IDF `i2c_master` driver.

## 2. Responsibilities

- Initialise one bus at 400 kHz on the target pins.
- Change the bus clock after init: 100 kHz for MPU-family initialization and
  400 kHz for normal sampling.
- Probe an address (ACK detection).
- Register read and register write with an explicit buffer length.
- Own the bus lock; calls are not re-entrant.

## 3. Interface

`hw/hal_i2c.h`:

```c
typedef struct {
    uint8_t  port;
    uint8_t  sda;
    uint8_t  scl;
    uint32_t hz;
} hal_i2c_config_t;

bool halI2cInit(const hal_i2c_config_t *cfg);
bool halI2cSetSpeed(uint32_t hz);
bool halI2cProbe(uint8_t addr7);
bool halI2cWrite(uint8_t addr7, const uint8_t *data, size_t len);
bool halI2cRead(uint8_t addr7, uint8_t reg, uint8_t *data, size_t len);
```

Units: addresses are 7-bit; `hz` is the bus clock in Hz; lengths are bytes.
`halI2cSetSpeed` is the only runtime clock change; it does not touch the bus
lock, the pins or the peripheral instance.

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `addr7` | `uint8_t` | 0 | 127 (0x7F) | 1 | values above 0x7F are rejected with `false`; never truncated to 7 bits |
| `hz` | `uint32_t` | 100000 | 400000 | 1 Hz | two clocks are supported: 100000 (initialization) and 400000 (fast). A value of 0, or any clock the backend rejects, returns `false` and leaves the current clock untouched. The STM32 backend accepts exactly these two values; the C6 backend registers devices lazily, so it re-creates them when the clock changes |
| `len` (read and write) | `size_t` | 0 | TBD | 1 byte | a length above the accepted maximum is rejected before the transfer; no partial write |
| transfer timeout | `uint32_t` | 20 | 20 | 1 ms | fixed internal constant, not a caller parameter; no wrap at 20 ms |

## 4. Behaviour

- `halI2cInit` may be called once; a second call returns `false`.
- `halI2cSetSpeed` may be called only after `halI2cInit`; before init or with a
  zero/unsupported clock it returns `false` and the bus keeps its current clock.
  A repeated call with the clock already in force succeeds without touching the
  hardware.
- The MPU-family driver lowers the bus to 100 kHz, configures the part and
  raises it back to 400 kHz; the raise happens on success and on every failure
  path, so a failed probe does not leave the shared bus slow.
- Transfers use a 20 ms timeout, longer than the worst BMP180 transaction and
  shorter than the attitude deadline.
- `halI2cRead` performs a repeated start: write register, read `len` bytes.
- No retries inside the HAL. The driver decides.
- `main/` never includes `driver/i2c_master.h`.

## 5. Error handling

Every call returns `false` on NACK, timeout or invalid arguments. Buffers are
not partially written on failure: the driver passes a scratch buffer and
copies only on success.

## 6. Resource budget

| Item | Value |
|---|---|
| RAM | < 128 B static |
| Stack | < 256 B per call |
| Bus time | 14 B at 400 kHz ~0.39 ms |

## 7. Tests

- Contract test with `T1` mock: probe ACK/NACK, write, read, timeout.
- Speed change: the mock records every `halI2cSetSpeed` call; the MPU-family
  tests assert the 100000 -> 400000 transition, that configuration writes
  happen at 100 kHz, and that a NACK mid-sequence still ends at 400 kHz.
- HIL: `i2cscan` finds 0x68, 0x77 and the magnetometer.
- Failure: unplugged device returns `false` and does not hang.
- Failure: `halI2cProbe` on an absent address returns `false` (NACK), and
  `halI2cWrite` to a NACKing address returns `false` with the caller buffer
  unchanged.
- Failure: a bus held low returns `false` after the 20 ms timeout, measured
  under 25 ms, and the HAL issues no retry.
- Reject: NULL `cfg`, NULL `data`, `addr7 > 0x7F` and an unsupported `hz` return
  `false` and perform no bus transaction.

## 8. Acceptance evidence

Mock tests pass; HIL scan output; a timeout case measured under 25 ms.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Pull-ups present on the GY-87 board | assumed 4.7 kOhm |
| 2 | Fallback pins if 20/19 are used by the board | GPIO14/18, the free header pins per `docs/crsf_pwm_target_design.md` §2.2 |
| 3 | Maximum `len` accepted by `halI2cRead`/`halI2cWrite` (§3.1 is TBD) | TBD; at least the largest sensor transaction, 22 bytes (BMP180) |
