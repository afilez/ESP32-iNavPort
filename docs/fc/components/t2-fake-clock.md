# T2 — Fake Clock

Status: implemented; current contract
Layer: L0
Milestone: V0
Depends on: B2

## 1. Purpose

Make time deterministic in host tests, so timeouts, filters and schedulers can
be tested without sleeping.

## 2. Responsibilities

- Replace `platformMillis` and `platformMicros` in `TEST_MODE`.
- Advance time explicitly.
- Provide a periodic callback driver for scheduler tests.

## 3. Interface

`test/spec/mocks/fake_clock.h`:

```c
void fakeClockReset(uint32_t startMs);
void fakeClockAdvanceMs(uint32_t ms);
void fakeClockAdvanceUs(uint32_t us);
uint32_t fakeClockNowMs(void);
uint32_t fakeClockNowUs(void);
void fakeClockRunPeriodic(int steps, uint32_t stepUs);
```

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `startMs` | `uint32_t`, ms | 0 | 4294967295 | 1 ms | a start value is stored as-is; no arithmetic happens at reset |
| `ms` in `fakeClockAdvanceMs` | `uint32_t`, ms | 0 | 4294967295 | 1 ms | added modulo 2^32 (about 49.7 days); a single wrap is a supported boundary test |
| `us` in `fakeClockAdvanceUs` | `uint32_t`, us | 0 | 4294967295 | 1 us | added modulo 2^32 (about 71.6 min); sub-ms residue stays in the us counter |
| `fakeClockNowMs` | `uint32_t`, ms | 0 | 4294967295 | 1 ms | wraps modulo 2^32 ms (about 49.7 days); age arithmetic is modular |
| `fakeClockNowUs` | `uint32_t`, us | 0 | 4294967295 | 1 us | wraps at 2^32 us (about 71.6 min) |
| `steps` | `int`, callbacks | 0 | 2147483647 | 1 callback | a loop bound, so 0 invokes nothing; a negative value is out of contract |
| `stepUs` | `uint32_t`, us | 0 | 4294967295 | 1 us | a zero step advances nothing, so no callback fires for that step |

`nowUs` is 32 bits, so the §4 identity `ms = us / 1000` can only hold until
the microsecond value wraps (~71.6 min); the millisecond counter is the
authoritative value over its full ~49.7 day span.

## 4. Behaviour

- Time starts at the given value and only moves when advanced.
- `fakeClockRunPeriodic` invokes the registered periodic callback the given
  number of times, advancing time between calls.
- Millisecond and microsecond counters stay consistent (ms = us / 1000).
- Wrap at 2^32 is supported for boundary tests.

## 5. Error handling

Advancing by 0 is allowed and does not call the callback. A negative advance
is impossible (unsigned).

## 6. Resource budget

Host only.

## 7. Tests

Self-test: advance, wrap, periodic count, ms/us consistency.

- Failure: `fakeClockAdvanceMs(0)` and `fakeClockAdvanceUs(0)` leave both
  counters unchanged and invoke no callback.
- Failure: `fakeClockRunPeriodic(3, 0)` runs no callback and does not move
  time, because a zero advance never fires the callback.
- Failure: `fakeClockRunPeriodic(0, 2000)` runs no callback and does not move
  time.
- Wrap: reset at `0xFFFFFF00`, advance `0x200` ms, `fakeClockNowMs()` returns
  `0x100`; the us counter wraps at 2^32.
- Consistency: reset at 0, `fakeClockAdvanceUs(1500)` gives `nowMs == 1` and
  `nowUs == 1500`.

## 8. Acceptance evidence

Self-test output and its use by M3/M4/O5/N5 tests.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Whether to simulate jitter | no; fixed steps only |
