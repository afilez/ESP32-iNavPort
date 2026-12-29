# H3 — Scheduler and Monotonic Time

Status: implemented; current contract (task map rechecked against `main/fc_main.c` on 2026-12-29)
Layer: L1
Milestone: V0
Depends on: B1

## 1. Purpose

Provide a deadline-based periodic task scheduler and a monotonic clock without
exposing FreeRTOS or `esp_timer` to `main/`.

## 2. Responsibilities

- Hold a static table of periodic tasks (`SCHEDULER_MAX_TASKS` = 12).
- Dispatch every due task from one platform periodic callback, in iNav dynamic
  priority order (static priority × task age), with an overdue REALTIME task
  forced.
- Advance deadlines past the current time instead of replaying skipped slots.
- Measure per-task runs, overruns and a 1 s windowed load.
- Publish the system-wide busy share for CLI and MSP.
- Provide microsecond and millisecond monotonic time.

Task periods are target/configuration values, not scheduler constants. Current
task map and control-cost analysis: `docs/fc/task-scheduling-remediation.md`.

## 3. Interface

```c
typedef void (*schedulerTaskFn)(void *arg);

typedef enum {
    SCHEDULER_PRIORITY_IDLE = 0,
    SCHEDULER_PRIORITY_LOW = 1,
    SCHEDULER_PRIORITY_MEDIUM = 3,
    SCHEDULER_PRIORITY_MEDIUM_HIGH = 4,
    SCHEDULER_PRIORITY_HIGH = 5,
    SCHEDULER_PRIORITY_REALTIME = 18
} schedulerPriority_t;

typedef struct { uint32_t runs; uint32_t overruns; } schedulerTaskStats_t;
typedef struct {
    const char *name;
    uint32_t hz;
    uint8_t priority;           /* schedulerPriority_t value */
    uint32_t runs;
    uint32_t overruns;
    uint32_t lastIntervalUs;   /* start-to-start of the last two runs */
    uint32_t lastRunUs;        /* execution time of the last run */
    uint16_t loadPermille;     /* task share of wall time, last closed window */
    uint32_t loadWindowUs;     /* length of that completed window */
} schedulerTaskInfo_t;

bool schedulerRegister(const char *name, uint32_t hz,
                       schedulerPriority_t priority, schedulerTaskFn fn,
                       void *arg);
bool schedulerStart(void);
void schedulerStop(void);
bool schedulerIsRunning(void);
void schedulerRun(void);
void schedulerTick(void);
uint32_t schedulerTaskCount(void);
bool schedulerGetTaskStats(uint32_t index, schedulerTaskStats_t *out);
bool schedulerGetTaskInfo(uint32_t index, schedulerTaskInfo_t *out);
uint32_t schedulerGetSystemLoadPercent(void);
```

Provenance:

| Public symbol | iNav reference | Difference |
|---|---|---|
| `schedulerPriority_t` constants | `scheduler/scheduler.h:22-30` (`cfTaskPriority_e`; values at `:23-29`) | same names and values: IDLE 0, LOW 1, MEDIUM 3, MEDIUM_HIGH 4, HIGH 5, REALTIME 18; `TASK_PRIORITY_MAX` is not exported |
| `schedulerRegister(..., priority, ...)` | `scheduler/scheduler.h:154,167` (`cfTask_t.staticPriority`), table in `fc/fc_tasks.c` | CUSTOM: priority is a registration argument instead of a table column |
| `schedulerTaskInfo_t.priority` | `scheduler/scheduler.h:39-49` (`cfTaskInfo_t.staticPriority`, `:41`) | CUSTOM: exposed as the static priority byte, not the live dynamic priority |
| `schedulerTaskInfo_t.lastRunUs` | `scheduler/scheduler.c` task stats | CUSTOM: iNav keeps moving sums; this tree measures each run |
| `schedulerTaskInfo_t.loadPermille` | `scheduler/scheduler.c:40,120-128` | CUSTOM: busy/elapsed over a 1 s window instead of the waiting-task counter |
| `schedulerGetSystemLoadPercent()` | `scheduler/scheduler.c:40,120-128` | CUSTOM getter for the same metric; iNav exposes the global directly |

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Behaviour |
|---|---|---|---|---|
| `hz` | `uint32_t` | 1 | `SCHEDULER_MAX_HZ` (1000) | 0 or above the maximum returns `false` |
| `priority` | `schedulerPriority_t` | IDLE (0) | REALTIME (18) | a value above REALTIME returns `false`; any other value up to 18 is accepted and used as the static priority |
| tasks | — | 0 | `SCHEDULER_MAX_TASKS` (12) | registration beyond the table returns `false` |
| `SCHEDULER_LOAD_WINDOW_US` | `uint32_t` | — | 1000000 | window closes on the first completed tick at or after 1 s |
| `loadPermille` | `uint16_t` | 0 | 1000 | clamped |
| system load | `uint32_t` | 0 | 100 | clamped percent |

## 4. Behaviour

- `schedulerStart()` sets the platform timer to the highest registered rate and
  sets every deadline to `now + period`.
- A tick repeatedly selects the next task (iNav `scheduler/scheduler.c:208-265`):
  - an overdue REALTIME task is forced; when more than one is overdue this tree
    picks the earliest deadline, while iNav's loop overwrites the selection and
    ends up keeping the last overdue one;
  - otherwise the highest dynamic priority wins, with
    `dynamicPriority = 1 + priority · age` and
    `age = (now - lastStart) / period`; a non-REALTIME task is a candidate only
    when `age > 0`;
  - each task runs **at most once per tick**; a bitmask excludes tasks that
    already ran, so an overrunning task cannot be selected twice.
- There is no preemption: a long `control` run still delays the next `imu`
  dispatch by its duration.
- After a run, the deadline advances by whole periods until it is past the end
  of the run. A late task therefore stretches its period; missed slots are not
  replayed.
- After the task loop, if `now - windowStart >= SCHEDULER_LOAD_WINDOW_US`, the
  window closes: `loadPermille = busy·1000/elapsed`, `systemLoadPercent =
  totalBusy·100/elapsed`, both clamped, then the accumulators reset. This is
  the equivalent of iNav's averaged load (`scheduler.c:120-128`) for a
  deadline-driven scheduler.
- The callback must not block, allocate or print. Console/MSP run in the
  separate 100 Hz `serial` task (`fc_tasks.c:488-493`).
- Overrun means `lastRunUs > periodUs`; it is counted, not corrected.

### 4.1 Current task map (`FC_C6_GY87`, rechecked 2026-12-29)

| Task | Rate | Priority | Contents |
|---|---:|---|---|
| `imu` | 250 Hz | REALTIME (18) | IMU read, `imuPoll()`, `attitudeUpdate()` |
| `sensor-slow` | 50 Hz | MEDIUM (3) | barometer state machine (start 10 Hz), compass sample 50 Hz |
| `nav` | 100 Hz | REALTIME (18) | GNSS fix fetch, wind estimator, landing detector, `navUpdate`, altitude target, launch output, `altitudeUpdate`, fixed-wing altitude/pitch/throttle block, `controlSetNavSetpoint` |
| `control` | configured `looptime` (default 5000 us = 200 Hz; 1 kHz ceiling) | REALTIME (18) | RX pump, failsafe, modes, `controlProcess`, servo/motor outputs, SBUS |
| `servo-trim` | 10 Hz | LOW (1) | `processServoAutotrim(100 ms)`; its own update interval is 500 ms. Early-outs unless `FEATURE_FW_AUTOTRIM` or `BOXSERVOAUTOTRIM` needs it (or a trim save is pending) |
| `serial` | 100 Hz | LOW (1) | `mspSerialProcess()` then `consoleProcess()`: MSP, CLI, console |
| `battery` | 50 Hz | MEDIUM (3) | voltage / current |
| `telemetry` | 100 Hz | IDLE (0) | CRSF/ESC telemetry schedulers |
| `rx-ibus` | 1000 Hz (IBUS RX port only; mutually exclusive with `ibus-telemetry`) | HIGH (5) | `rxServiceIbus()` poll |
| `ibus-telemetry` | 1000 Hz (standalone IBUS telemetry only) | HIGH (5) | same `rxIbusSlot` service under telemetry role |
| `ibus-master` | 1000 Hz (IBUS master port only) | MEDIUM (3) | accessory IBUS sensor chain master |
| `rx-jeti` | 500 Hz (JETIEXBUS RX provider only) | HIGH (5) | `rxServiceJeti()` + `jetiTelemProcess()` |
| `housekeeping` | 10 Hz | HIGH (5) | GNSS parse/UBX, HIL barometer feed, feature config, LED, boot record, reset request, deferred I2C scan |

The sensor bucket is split into `imu` (IMU + attitude) and `sensor-slow`
(baro/mag); MSP no longer runs in the control slot, and servo autotrim runs in
its own 10 Hz `servo-trim` task. The navigation/altitude/landing block runs in
its own 100 Hz `nav` task, registered before `control`; both are REALTIME and
`selectNextTask()` keeps the first task with the earliest deadline, so `nav`
runs first in the tick. The control period is bound at boot from `looptime`
(default 5000 us = 200 Hz); the scheduler's highest registered rate (1 kHz when
an IBUS service is active) caps it. Registration and priorities are in
`main/fc_main.c`; historical 100 Hz measurements are in
`docs/fc/task-scheduling-remediation.md`.

## 5. Error handling

- Registration fails for a NULL function, invalid rate, a full table, or after
  `schedulerStart()`.
- Start fails when no task is registered, when already running, or when the
  platform timer cannot be created; a failed start leaves the scheduler stopped.
- Indexed getters return `false` for a NULL output or an out-of-range index.
- No dynamic allocation; all state is static.

## 6. Resource budget

| Item | Value |
|---|---|
| RAM | task table: 12 × ~48 B, plus window counters |
| Scheduler overhead | worst case one full table scan per dispatched task (12 × 12 priority compares per tick); window close once per second |
| Jitter | bounded by the base tick (highest registered rate); 1 ms at 1 kHz |

## 7. Tests

- `test_scheduler`: fake clock, registration limits, deadline catch-up, wrap.
- Load window: values stay at the previous window until the next window closes;
  per-task permille and system percent use busy/elapsed; clamping.
- `test_console`: averaged CPU column and `System load:` line.
- `test_msp_fc`: MSP2_INAV_STATUS and MSP_STATUS_EX load fields.
- Failure cases: invalid hz, NULL fn, full table, start twice.

## 8. Acceptance evidence

Host tests above plus a **historical** bench `tasks` capture from 2026-11-18
on the `-O2` image 651200 B (S3 605728 B), when control ran at 100 Hz: `System
load: 56%`, `control` 12.6–12.9% in three windows with zero control overruns,
`nav` 9.4–9.5% with zero overruns, `rx-ibus` 4.8–5.1% with 2 cumulative
overruns, `sched_periodic` stack free 4648–6004 B, `control late ticks` 0. This
is §8.2 below. **The current default is 200 Hz (`looptime=5000 us`), with no
200 Hz bench capture recorded here; do not treat these historical measurements
as current load facts.**

The earlier captures are **historical `-Og` records**, not the current image:
the pre-nav-rate capture (10 Hz nav) read `System load: 48%`, `control` 14.7% /
14.8% in two windows with zero control overruns, `servo-trim` 0.2% and 0
overruns, `rx-ibus` 1 cumulative overrun; the post-nav-rate capture (100 Hz
nav, §8.1) read `control` 15.3–15.5%. The two windows are evidence of that run,
not a guarantee. Historical note: before the servo autotrim moved to the 10 Hz
`servo-trim` task, the capture read `System load: 50%` and `control` 17.5%.
Records: `docs/fc/evidence/port/2026-11-18-scheduler.md` and
`docs/fc/evidence/port/2026-11-18-nav-rate.md`.

The MSP load field is read back over MSP_STATUS_EX and compared with the CLI
value (host `test_msp_fc`).

### 8.1 Post-nav-rate capture — historical (`-Og`, 100 Hz `nav`)

Same board, `/dev/ttyACM0`, image `0xa4ee0` (675552 B), flashed 2026-11-18,
`nav` at 100 Hz. `status`: `System load: 61%, cycle time: 4689`. Three 1 s
`tasks` windows, per-task CPU-share range: `imu` 24.0–24.2% (2.96–3.85 ms
interval), `sensor-slow` 2.1–2.3%, `nav` 12.4–12.6% (9.23–10.72 ms),
`control` 15.3–15.5% (9.15–10.93 ms), `serial` 0.6%, `servo-trim` 0.1–0.2%,
`battery` 1.2–1.3%, `telemetry` 0.2%, `rx-ibus` 3.0–3.2%,
`housekeeping` 1.3–1.4%. Zero `nav` and zero `control`
overruns; `rx-ibus` 1 cumulative overrun; `sched_periodic` stack free 4788 B.

Caveat: **`control` 15.3–15.5% exceeds the < 15% acceptance target, so the
target is not met on this historical `-Og` image.** The nav-rate behaviour
change is flashed but not HIL- or flight-verified. Record:
`docs/fc/evidence/port/2026-11-18-nav-rate.md`.

### 8.2 Historical O2 capture (100 Hz control, 2026-11-18)

Same board, `/dev/ttyACM0`, image 651200 B, flashed 2026-11-18,
application `-O2` (`CONFIG_COMPILER_OPTIMIZATION_PERF=y`), bootloader `-Os`,
`nav` at 100 Hz. `status`: `System load: 56%, cycle time: ~4186`. Three 1 s
`tasks` windows, per-task CPU-share range: `imu` 23.8–24.0%, `nav` 9.4–9.5%,
`control` 12.6–12.9%, `serial` 0.6%, `servo-trim` 0.1–0.2%, `battery`
1.1–1.3%, `telemetry` 0.2%, `rx-ibus` 4.8–5.1%, `housekeeping` 1.3–1.4%.
Zero `nav` and zero `control` overruns; `rx-ibus` 2 cumulative
overruns; `sched_periodic` stack free 4648–6004 B; `control late ticks` 0 (not
printed).

Result: **`control` 12.6–12.9% is below the < 15% acceptance target, so the
target is met on the current O2 image.** The O2 build initially exposed an OSD
`formatWindSpeed` range warning; a defensive `if (ptr > 0)` guard was added and
host tests pass 103/103. The image is flashed but not HIL- or flight-verified.
Record: `docs/fc/evidence/port/2026-11-18-o2.md`.

### 8.3 S3 post-deadline-fix capture

The S3 target was flashed on 2026-11-19 with image 605728 B. Its
first capture before the scheduler fix showed `control` at 20 ms intervals
(`control late ticks: 869`). Anchoring `nextUs` to the actual run start in
`esp32s3/sched_dual.c` restored `control` to 10 ms intervals (`Int(us) =
10000`, CPU 12.7%); the residual `control late ticks: 143` is still under
observation. CLI `System load` was 64% and MSP `STATUS_EX`/`MSP2_INAV_STATUS`
reported 31. Record: `docs/fc/evidence/ESP32S3/bringup/p02-flash-240.md`.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Control rate | Resolved 2026-12-01: follows `looptime` at boot, default 5000 us = 200 Hz, bounded by the 1 kHz scheduler ceiling. The 12.6–12.9% / 15.3–15.5% figures are historical 100 Hz captures (§8.2/§8.1); current 200 Hz load requires a new bench capture. See `docs/fc/task-scheduling-remediation.md` |
