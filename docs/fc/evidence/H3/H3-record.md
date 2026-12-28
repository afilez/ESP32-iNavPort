# H3 / 1 — Scheduler and monotonic time

Input revision: `docs/fc/components/h3-scheduler.md` (status: draft),
`main/fc_main.c`, `main/sensors/sensor_bus.h`, `main/attitude/attitude.h`,
`main/cli/console.h`, `hw/platform.h`, `esp32c6/platform.c`.

Produced:
- `main/sched/scheduler.h`
- `main/sched/scheduler.c`
- `hw/platform.h` (`platformPeriodicFn`, `platformPeriodicStart`,
  `platformPeriodicStop`, `PLATFORM_PERIODIC_MAX_HZ`)
- `esp32c6/platform.c` (`esp_timer` periodic backend)
- `stm32f401/platform.c` (failure stubs; this target is C6-only)
- `main/fc_main.c` (500/100/10 Hz slots, no polling busy loop)
- `test/spec/test_scheduler.c`
- `test/CMakeLists.txt` (`test_scheduler`)
- `main/CMakeLists.txt` (`sched/scheduler.c` in SRCS)
- `docs/fc/evidence/H3/H3-record.md`

## Interface

`hw/platform.h` matches §3:

```c
typedef void (*platformPeriodicFn)(void *arg);
bool platformPeriodicStart(uint32_t hz, platformPeriodicFn fn, void *arg);
bool platformPeriodicStop(void);
```

`platformMicros()`, `platformMillis()` and `platformDelayMs()` are unchanged.
`PLATFORM_PERIODIC_MAX_HZ` is `1000`.

The scheduler is an application-layer table on top of that hook:

```c
bool schedulerRegister(const char *name, uint32_t hz, schedulerTaskFn fn,
                       void *arg);
bool schedulerStart(void);
void schedulerStop(void);
bool schedulerIsRunning(void);
void schedulerRun(void);
void schedulerTick(void);
uint32_t schedulerTaskCount(void);
bool schedulerGetTaskStats(uint32_t index, schedulerTaskStats_t *out);
```

## Behaviour

- Registration is static: eight slots, no allocation, rejected after start.
  `hz == 0`, `hz > 1000`, a NULL callback and a full table return `false`.
- `schedulerStart` chooses the highest registered rate (500 Hz in the FC
  image) and calls `platformPeriodicStart` once. It seeds every deadline to
  `platformMicros() + period`, so the first callback occurs after one period.
  A platform start failure leaves the scheduler stopped.
- `schedulerTick` runs each due task at most once. Deadlines are absolute
  `uint32_t` microseconds compared with `(int32_t)(now - deadline) >= 0`, so
  the ~71 minute wrap is handled.
- Catch-up policy: after a task runs, its deadline advances by whole periods
  until it is strictly past the post-run `platformMicros()` value. Missed
  slots are skipped without replay, one run per tick maximum, and the phase is
  preserved (no drift).
- Per-task counters: `runs` and `overruns`. A run whose measured duration
  exceeds its period increments `overruns`. Missed deadlines are not counted
  by the scheduler (§5 assigns that to `attitudeMissedDeadlines`).
- `schedulerStop` clears the stop flag and stops the platform timer; `schedulerTick`
  returns immediately while stopped. `schedulerRun` only idles with
  `platformDelayMs(1)`, so all periodic work stays in the platform callback.
- `esp32c6/platform.c` uses one `esp_timer` in periodic mode, created lazily
  and reused. A second start while running returns `false` and leaves the
  running timer untouched. `esp_timer_stop` is used by the stop path.
- `fc_main.c`: 500 Hz = `sensorBusProcess500Hz` + `imuPoll` + `attitudeUpdate`;
  100 Hz = empty control placeholder + `consoleProcess` (CLI/MSP); 10 Hz =
  `sensorBusProcess10Hz`. The old `platformDelayMs(1)` work loop is replaced by
  `schedulerRun()`.

## Deviations

1. **Maximum rate.** §3.1 leaves the maximum `hz` TBD. The implementation
   accepts up to 1000 Hz, which covers the V0/V1 500 Hz contract with one
   platform callback.
2. **Second start wording.** §4 says a second start "replaces the first and
   returns false if the first is still running"; §7 says it returns `false`.
   The implementation follows §7: the running timer is left untouched and the
   second call returns `false`.
3. **Missed-deadline counter.** The scheduler skips missed slots but does not
   count them, following §5 (`attitudeMissedDeadlines` owns that metric). It
   does keep the per-task overrun counter required by this generation task.
4. **Console placement.** `consoleProcess` runs in the 100 Hz slot rather than
   between slots; 10 ms is the documented responsiveness target for the MSP
   router and CLI quiet timer.
5. **HIL evidence.** The host tests use a fake clock and fake timer. The 60 s
   counter, jitter histogram and `platformMicros` wrap measurement in §8 were
   not run on hardware in this session; the FC image builds but has not been
   flashed.

## Build and test evidence

Host:

```text
$ cmake -S test -B test/build && cmake --build test/build -j
...
[100%] Built target test_scheduler

$ ctest --test-dir test/build --output-on-failure
...
100% tests passed, 0 tests failed out of 18
Total Test time (real) =   1.96 sec
```

`test_scheduler`: 10 tests, 0 failures. Covered: invalid registration
(0 Hz, NULL callback, rate above maximum); start without tasks; platform start
failure leaves the scheduler stopped; second start, and registration while
running, rejected; exact 500/100/10 Hz counts over simulated 1 s (500/100/10);
ten seconds with no drift (5000/1000/100); 7 ms tick for a 2 ms period runs
once, does not replay at the same time, and fires again at 8 ms; overrun
counter with a 3 ms task on a 2 ms period (no immediate replay); stop flag
blocks dispatch; deadline comparison across the `uint32_t` wrap.

FC build:

```text
$ . tools/reference/esp-idf/export.sh
$ idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_gy87 build
...
[22/22] ... check_sizes.py ...
sensor_converter.bin binary size 0x3a010 bytes. Smallest app partition is 0x100000 bytes. 0xc5ff0 bytes (77%) free.

Project build complete.
exit 0
```

## Open questions

- Hardware timing is unverified: the 500 Hz callback counter, maximum interval
  over 10 000 callbacks and the `platformMicros` wrap counter from §8 still
  need a bench run.
- If `esp_timer` jitter proves too large for a 500 Hz deadline check, the base
  rate can be raised to 1000 Hz without changing the task table.
