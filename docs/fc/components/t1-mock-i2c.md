# T1 — Mock I2C

Status: implemented; current contract
Layer: L0
Milestone: V0
Depends on: B2

## 1. Purpose

Let sensor drivers be tested on the host without hardware, by scripting ACK,
NACK, register maps and timeouts.

## 2. Responsibilities

- Provide the `hal_i2c` interface for host builds.
- Hold a per-address register map.
- Script failures: NACK on address, NACK on register, timeout.
- Record the call sequence for ordering tests.

## 3. Interface

`test/spec/mocks/mock_i2c.h`:

```c
typedef struct {
    uint8_t addr;
    uint8_t reg;
    uint8_t value;
} mock_reg_t;

void mockI2cReset(void);
void mockI2cSetDevice(uint8_t addr, bool present);
void mockI2cSetRegister(uint8_t addr, uint8_t reg, uint8_t value);
void mockI2cFailNext(uint8_t addr, int count);
void mockI2cSetTimeout(uint8_t addr, bool enabled);
int  mockI2cCallCount(void);
int  mockI2cLastAddr(void);
```

The mock implements the same `halI2c*` functions when `TEST_MODE` is defined.

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `addr` | `uint8_t`, 7-bit I2C address | 0 | 127 | 1 address | only 7-bit addresses can be registered; a probe above 0x7F matches no device and returns `false` |
| `reg` | `uint8_t`, register index | 0 | 255 | 1 register | the whole 8-bit register space is addressable, so no value is out of range |
| `value` | `uint8_t`, byte | 0 | 255 | 1 byte | 8 bits is the entire field; no truncation path exists |
| `count` in `mockI2cFailNext` | `int`, calls | 0 | 2147483647 | 1 call | decremented per call and stops at 0, so it cannot underflow; a negative count is out of contract |
| `enabled` in `mockI2cSetTimeout` | `bool` | 0 | 1 | — | only 0 and 1 are assigned |
| `mockI2cCallCount` | `int`, calls | 0 | 2147483647 | 1 call | increases once per call; a test run cannot reach the bound |
| `mockI2cLastAddr` | `int`, 7-bit address | TBD | 127 | 1 address | above 0x7F it is never returned; the value before the first call is TBD |

## 4. Behaviour

- Default: no device present; probe returns false.
- A present device ACKs on probe and supports register read/write.
- `mockI2cFailNext` injects NACK for the next N calls to that address.
- `mockI2cSetTimeout` makes reads return false after a simulated delay.
- Call counters let tests assert ordering (e.g. IMU before barometer).

## 5. Error handling

The mock never asserts inside the implementation; tests assert on return
values. Invalid register access returns 0xFF by default and can be overridden.

## 6. Resource budget

Host only; no target footprint.

## 7. Tests

Self-test: probe present/absent, read after write, injected NACK, timeout,
call ordering.

- Failure: probing an address with no device returns `false` and still
  increments the call counter.
- Failure: `mockI2cFailNext(addr, 3)` makes the next three accesses to that
  address return `false`; the fourth succeeds without a reset.
- Failure: with `mockI2cSetTimeout(addr, true)` the read returns `false` and
  the register map keeps its previous value.
- Failure: reading an unwritten register returns 0xFF.

## 8. Acceptance evidence

The mock's self-test output and its use by S1/S2/S3 tests.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Whether to simulate bus timing | no; timing tested on HIL |
| 2 | Sentinel returned by `mockI2cLastAddr` before the first call, currently `TBD` | TBD |
