# T2 / Fake clock

Input revision: `docs/fc/components/t2-fake-clock.md` (draft), `hw/platform.h`,
`main/sched/scheduler.h`, `test/spec/test_scheduler.c`,
`test/sil/sil_platform.c`, `test/spec/mocks/*`.

## Produced

- `test/spec/mocks/fake_clock.h`
- `test/spec/mocks/fake_clock.c`
- `test/spec/test_fake_clock.c`
- `test/CMakeLists.txt` (`test_fake_clock`, plus `fake_clock.c` linked into
  `test_attitude`, `test_control` and `test_nav`)
- `test/spec/test_attitude.c`, `test/spec/test_control.c`,
  `test/spec/test_nav.c`: local hand-rolled clocks replaced by the shared fake
  clock; no assertion changed
- `docs/fc/evidence/T2/T2-record.md`

## Interface

Section 3 is implemented unchanged:

```c
void fakeClockReset(uint32_t startMs);
void fakeClockAdvanceMs(uint32_t ms);
void fakeClockAdvanceUs(uint32_t us);
uint32_t fakeClockNowMs(void);
uint32_t fakeClockNowUs(void);
void fakeClockRunPeriodic(int steps, uint32_t stepUs);
```

The link-time hook is the existing `TEST_MODE` pattern: with `TEST_MODE`
defined, `fake_clock.c` supplies `platformMillis()`, `platformMicros()`,
`platformPeriodicStart()` and `platformPeriodicStop()`. Production modules are
unchanged. `FAKE_CLOCK_EXTERNAL_PLATFORM` suppresses those four symbols for a
test that must keep its own platform wrappers while still sharing the clock
state (used by M4, see below).

## Behaviour and decisions

- One 64-bit microsecond accumulator stores time. `fakeClockNowUs()` exposes
  its low 32 bits; `fakeClockNowMs()` divides the full accumulator, so the
  millisecond counter stays valid across the 2^32 us wrap and wraps modulo
  2^32 ms through the `uint32_t` return type. This matches section 3.1
  (milliseconds authoritative, microseconds wrap at about 71.6 minutes).
- `fakeClockReset()` sets the time from milliseconds, stops the periodic
  timer and clears its registration. Clearing the callback on reset is a
  documented choice so tests do not inherit a previous test's timer.
- `fakeClockAdvanceMs()` / `fakeClockAdvanceUs()` add unsigned amounts; no
  interval callback runs. Zero advances are accepted and change nothing.
- `fakeClockRunPeriodic(n, stepUs)` advances by `stepUs` and then invokes the
  callback registered through `platformPeriodicStart()`, `n` times. `n <= 0`,
  `stepUs == 0`, no registration, or a callback that stopped the timer invokes
  nothing further and moves no more time.
- Backward stepping is not representable: the API and section 5 only accept
  unsigned advances. A wrap is forward modular arithmetic, covered by the
  wrap test (`now - start == 0x200`).
- There is a single global instance, as the platform contract implies; the
  document does not define multiple independent instances.
- `platformPeriodicStart()` keeps the `platform.h` validation: non-zero `hz`,
  at most `PLATFORM_PERIODIC_MAX_HZ`, non-NULL callback, not already running.

## Refactored host tests

- M4 `test_attitude`: the clock state is now the shared fake clock. The file
  keeps a test-only `platformMicros()` wrapper because two tests simulate a
  3000 us slow update by advancing time on read; `FAKE_CLOCK_EXTERNAL_PLATFORM`
  prevents a duplicate `platformMicros` definition. Assertions and simulated
  update cost are unchanged.
- O5 `test_control`: `platformMillis()` is now the shared hook; `setUp` calls
  `fakeClockReset(1000U)` and timestamps use `fakeClockNowMs()`. Assertions
  unchanged.
- N5 `test_nav`: `setUp` resets the shared clock to the origin timestamp, the
  fix is applied after advancing to `TEST_FIX_TS_MS`, and the GNSS-loss/
  loiter steps use `fakeClockAdvanceMs`. Assertions unchanged.
- M3 `test_mahony` supplies no platform clock of its own, so there was nothing
  to replace.

## SIL

`test/sil/sil_platform.c` was not changed and keeps its own clock. It couples
time to scenario input injection and to the real scheduler callback inside
`platformDelayMs()` at a 1 ms tick; the shared fake clock has no input-injection
or timer-period state, so replacing it would move T3 harness behaviour into T2.
`sil_self_test` still passes (7/7) after the change.

## Tests

`test_fake_clock` (13 tests, 0 failures):

- reset sets milliseconds and the derived microseconds;
- millisecond and microsecond advances accumulate;
- `nowMs == nowUs / 1000` including sub-millisecond residue;
- millisecond wrap: reset `0xFFFFFF00`, advance `0x200` -> `0x100`;
- microsecond wrap at 2^32 and continuation afterwards;
- wrap arithmetic is forward/modular (`now - start == 0x200`);
- zero millisecond and microsecond advances change nothing and fire nothing;
- `fakeClockRunPeriodic(3, 0)` fires nothing and moves no time;
- `fakeClockRunPeriodic(0, 2000)` fires nothing and moves no time;
- `fakeClockRunPeriodic(3, 2000)` fires three times and advances 6000 us;
- no registered callback moves no time;
- reset stops the periodic callback;
- `platformMillis()` / `platformMicros()` read the fake clock.

## Build and verification evidence

```
$ cmake -S test -B test/build && cmake --build test/build -j
[100%] Built target test_control
[100%] Built target test_nav
[100%] Built target test_fake_clock

$ ctest --test-dir test/build --output-on-failure
1/36 Test  #1: test_units .......................   Passed
...
35/36 Test #35: test_nav ........................   Passed
36/36 Test #36: test_alt_hold ...................   Passed

100% tests passed, 0 tests failed out of 36

Total Test time (real) =   1.94 sec
```

```
$ ./test/build/sil_self_test
7 Tests 0 Failures 0 Ignored
OK
```

No production module, driver, config, protocol, CLI, target/Kconfig, `hw/*` or
`esp32c6/*` file was modified.
