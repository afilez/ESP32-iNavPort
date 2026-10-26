# H3 — Scheduler and Monotonic Time

Status: draft
Layer: L1
Milestone: V0
Depends on: B1

## 1. Purpose

Provide periodic callbacks and a monotonic clock without exposing FreeRTOS or
`esp_timer` to `main/`.

## 2. Responsibilities

- Start one periodic callback at a requested rate.
- Stop it.
- Provide microsecond and millisecond monotonic time.
- Keep the existing `platformMillis()` contract.

## 3. Interface

`hw/platform.h` additions:

```c
typedef void (*platformPeriodicFn)(void *arg);

bool platformPeriodicStart(uint32_t hz, platformPeriodicFn fn, void *arg);
bool platformPeriodicStop(void);
uint32_t platformMicros(void);
```

Existing, unchanged:

```c
void platformInit(void);
void platformDelayMs(uint32_t ms);
uint32_t platformMillis(void);
```

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `hz` | `uint32_t` | 1 | TBD | 1 Hz | 0 returns `false`; a rate above the accepted maximum returns `false` and leaves any running timer untouched |
| `platformMicros` | `uint32_t` | 0 | 4294967295 | 1 us | wraps at 2^32 (~71 minutes); only unsigned differences are valid |
| `platformMillis` | `uint32_t` | 0 | 4294967295 | 1 ms | wraps at 2^32 (~49.7 days); only unsigned differences are valid |
| `platformDelayMs` | `uint32_t` | 0 | 4294967295 | 1 ms | no wrap; blocks for the requested duration |

## 4. Behaviour

- On C6, the 500 Hz callback is driven by `esp_timer` in periodic mode.
- The callback must not block, allocate, or call `printf`.
- `platformMicros` is monotonic and wraps at 2^32 (~71 minutes). Callers use
  unsigned differences only.
- Only one periodic callback exists in V0/V1; a second `platformPeriodicStart`
  replaces the first and returns `false` if the first is still running.
- On STM32 the functions return `false`; this target is C6-only.

## 5. Error handling

Start returns `false` if the timer cannot be created or the rate is 0. A
missed deadline is counted by the caller (`attitudeMissedDeadlines`), not by
the scheduler.

## 6. Resource budget

| Item | Value |
|---|---|
| RAM | < 64 B timer handle and args |
| Jitter | measured, target < 50 us |
| CPU | < 0.1% |

## 7. Tests

- `T2` fake clock: deterministic time, no timer dependency.
- HIL: 500 Hz callback counter over 60 s, within 1%.
- Jitter: record max interval over 10 000 callbacks.
- Failure: `platformPeriodicStart(0, fn, arg)` returns `false` and installs no
  timer.
- Failure: `platformPeriodicStart(hz, NULL, arg)` returns `false`; a second
  start while the first is still running returns `false`.
- Missed deadline: the fake clock jumps 3 ms past a 2 ms period; the caller's
  `attitudeMissedDeadlines` increments once and the scheduler does not replay
  the skipped callback in a burst.

## 8. Acceptance evidence

Counter output, jitter histogram summary, `platformMicros` wrap test.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | `esp_timer` vs task notification | `esp_timer`; switch only if jitter exceeds 50 us |
| 2 | Maximum `hz` accepted by `platformPeriodicStart` (§3.1 is TBD) | TBD; the V0/V1 contract needs 500 Hz |
