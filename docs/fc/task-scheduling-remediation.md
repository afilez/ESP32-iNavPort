# Task scheduling and control-cost remediation

Status: applied 2026-11-18; currentness note 2026-12-29. The scheduler runs
iNav-style priorities, the sensor bucket is split into `imu` and
`sensor-slow`, and the control-slot cost fixes are in the tree. Since
2026-12-01 the control rate follows `looptime` at boot (default 5000 us =
200 Hz; 1 kHz ceiling), so the 100 Hz bench captures in this file are
historical and do not describe current default load.
Scope: the periodic task map, the control-slot cost, and the fixed-rate control
policy on `FC_C6_GY87`.
Authority: iNav 8.0.0 (`tools/reference/inav/src/main`) plus the measured
bench data below.

Applied summary: priorities from iNav's `cfTaskPriority_e`; the 250/50 sensor
split; MSP in `serial`; fixed nominal control period; register-level LEDC writes
with an unchanged-duty skip; servo autotrim moved to the 10 Hz `servo-trim`
task; the temporary profiler removed. `nav` is now a 100 Hz REALTIME task
registered before `control` (up to 12 tasks with conditional IBUS/Jeti slots).
Host tests 103/103 at that snapshot; the historical `-O2`
build produces `FC_C6_GY87` 651200 B and `FC_S3_GY87` 605728 B; the bootloader
remains `-Os`. Current O2 bench (three windows,
§10): system load 56%, control 12.6–12.9%, zero control/nav overruns,
`rx-ibus` 2 cumulative overruns, `sched_periodic` stack free 4648–6004 B — the
< 15% target is met on this image. The earlier `-Og` captures are historical:
pre-nav-rate (10 Hz nav) 48% / 14.7–14.8%, post-nav-rate (100 Hz nav) 61% /
15.3–15.5%. No HIL or flight verification has been done.

## 1. Invariants and target capabilities

The design must separate what is fixed for this controller family from what the
target supplies. Treating a bench-specific sensor bus as an architectural limit
is a methodology error (the same class as asserting "no IMU" earlier).

**Invariants (design constraints):**

| Invariant | Value | Consequence |
|---|---|---|
| Compute | one HP core, 160 MHz, no FPU | integer/fixed point; cycles per control frame are measured, not enforced by a gate |
| Scheduler | one cooperative callback, no preemption, iNav dynamic priorities | a task's start time depends on priority, age and earlier run times; a long run still delays the next dispatch |
| Control law | discrete, needs a period T | T must be a configured constant per target, not a per-tick measurement |
| Flash/RAM | 4 MiB / 441.5 KiB usable | no dynamic allocation in the loop |

**Target capabilities (variables, supplied by the target/driver):**

| Capability | How it is obtained | Current FC_C6_GY87 |
|---|---|---|
| IMU bus and maximum sample rate | driver capability (`sampleRateIntervalUs`); iNav derives `gyro.targetLooptime` from it (`sensors/gyro.c:324`) | MPU6050 on I2C @400 kHz: 14-byte burst ≈ 337 µs, practical 250–400 Hz |
| Actuator update | PWM/DSHOT protocol capability | LEDC 50/400 Hz frames |
| GNSS rate | UART baud and protocol | 9600 baud: 10 Hz parse |
| Control loop period | `looptime`-style setting bounded by the IMU capability (iNav `PG_GYRO_CONFIG.looptime`, default 500 µs, max 9000, 0 = unlimited, `settings.yaml:231-235`) | follows `looptime` since 2026-12-01 (project default 5000 µs = 200 Hz); the scheduler 1 kHz ceiling is the only bound |

An SPI IMU target is a different capability set: it can raise the loop period
by an order of magnitude. The architecture must therefore take the control
period from the target default plus the `looptime`-style setting, not encode
"I2C ⇒ 250 Hz" anywhere. iNav does not add a build-time or startup budget gate:
each target ships its own default loop rate, the user may change it, and the
result is validated on the bench (`fc_tasks.c:352` reschedules TASK_PID from
`getLooptime()`; `settings.yaml:231-235` exposes `looptime`). The only runtime
enforcement in iNav is the coarse arming interlock at 100% average load
(`scheduler/scheduler.h:192`, `fc/fc_core.c:255-261`). The I2C number below is
a measurement of this board, not a design premise.

## 2. Task map as implemented (historical 2026-11-18 capture; conditional Jeti/IBUS rows added 2026-12-29)

| Task | Rate | Priority | Actual contents |
|---|---:|---|---|
| `imu` | 250 Hz | REALTIME (18) | `sensorBusProcessImu()`: IMU read every call. Then `imuPoll()` (calibration/dedup) and `attitudeUpdate()` (Mahony). |
| `sensor-slow` | 50 Hz | MEDIUM (3) | `sensorBusProcessSlow()`: barometer start every 100 ms (10 Hz) and read polled; compass sample every 20 ms (50 Hz). |
| `nav` | 100 Hz | REALTIME (18) | GNSS fix fetch, attitude snapshot, wind estimator, landing detector, `navUpdate`, navigation altitude target, launch slot/output, `s_navOutputValid`, base throttle, `altitudeUpdate`, fixed-wing altitude/pitch/throttle block, `controlSetNavSetpoint`. Registered before `control` (same rate/priority) so the tick runs it first. |
| `control` | 200 Hz (`looptime`, default 5000 µs) | REALTIME (18) | `rxProcess`, `fcBridgeProcess`, compass calibration, rangefinder service, `hilTick`, failsafe state machine, attitude snapshot, airmode/rc-modes/logic/mode switch/anti-windup/RC adjustments, `controlProcess` (setpoint → PID → mixer → `rcOutputProcess` → servo PWM), stick commands, motor mixer + motor PWM, SBUS output, status LED. |
| `servo-trim` | 10 Hz | LOW (1) | `processServoAutotrim(100 ms)`: the function's own update interval is 500 ms (`servo_autotrim.c:68`), so 10 Hz is 5× its cadence. |
| `serial` | 100 Hz | LOW (1) | `mspSerialProcess()` then `consoleProcess()`: MSP, CLI and console, after the iNav TASK_SERIAL split (`fc_tasks.c:488-493`). |
| `battery` | 50 Hz | MEDIUM (3) | voltage/current |
| `telemetry` | 100 Hz | IDLE (0) | CRSF/ESC telemetry schedulers |
| `rx-ibus` | 1 kHz (only when an IBUS serial RX port exists) | HIGH (5) | `rxServiceIbus()` poll; mutually exclusive with `ibus-telemetry` |
| `ibus-telemetry` | 1 kHz (standalone IBUS telemetry only) | HIGH (5) | same `rxIbusSlot` service under telemetry role |
| `ibus-master` | 1 kHz (only when `PORT_FUNCTION_IBUS_MASTER` exists) | MEDIUM (3) | external IBUS sensor chain master |
| `rx-jeti` | 500 Hz (only when `JETIEXBUS` is the boot receiver provider) | HIGH (5) | `rxServiceJeti()` + `jetiTelemProcess()` |
| `housekeeping` | 10 Hz | HIGH (5) | GNSS byte parse/UBX, HIL barometer feed, `featureConfigService`, LED, boot record, reset request, deferred I2C scan |

The map has 9 unconditional tasks plus up to 3 conditional tasks (`rx-ibus` or
`ibus-telemetry`, `ibus-master`, `rx-jeti`), within `SCHEDULER_MAX_TASKS=12`.
`nav` runs at 100 Hz as a REALTIME task registered
before `control`; it previously ran from the 10 Hz `housekeeping` task. The
`imu`/`sensor-slow` split is applied, MSP now runs in the `serial` task,
servo autotrim moved to the 10 Hz `servo-trim` task, and the static priorities
are iNav's values (`scheduler/scheduler.h:22-30`). The control rate follows
`looptime` since 2026-12-01 (project default 5000 µs = 200 Hz); the scheduler's
1 kHz ceiling is the only bound. Dispatch and
the dynamic-priority rule are in `docs/fc/components/h3-scheduler.md` §4.

## 3. Measured control-slot cost

### 3.1 Pre-fix baseline

Method: temporary per-section `platformMicros` counters in `controlSlot`, one
report per second, with the console already moved to the `serial` task and the
hot string-keyed parameters cached. Numbers are µs per control run, averaged
over 100 runs (retained as the baseline this work was measured against):

| Section | µs | Contents |
|---|---:|---|
| pre | 570 | RX pump, failsafe, attitude snapshot, mode/logic, adjustments |
| premix | 660 | rc-modes/arming, manual setpoint, `mixerApply` |
| servo filter | 140 | `rcOutputUpdateServoFilter()` coefficient recompute |
| servo PWM | 1042 | 7 × `pwmOutputSetChannelUs` → ESP-IDF LEDC |
| motor output | 289 | motor mixer + motor PWM |
| autotrim | 140 | `processServoAutotrim()` |
| stick + SBUS | 18 | — |

Total ≈ 3.4 ms per 10 ms period, i.e. the 37–39% reported by `tasks`.

### 3.2 Causes and their resolution

| Cause (pre-fix cost) | Fix now in the tree | Resolution |
|---|---|---|
| LEDC per-channel API: 1042 µs for 7 channels (~150 µs per channel) | `esp32c6/hal_pwm.c` writes the C6 LEDC registers directly: `duty.duty = duty << 4`, then `conf0.para_up = 1` — the same two operations `ledc_ll_set_duty_int_part()` and `ledc_ll_ls_channel_update()` perform (ESP-IDF `hal/esp32c6/include/hal/ledc_ll.h:330,285`); iNav likewise writes servo registers directly. An unchanged duty is skipped. | the platform cost is no longer in the control run; `ledc_set_duty_and_update()` was rejected because a real board logs `Fade service not installed` on every call and never updates the duty |
| Per-tick coefficient recompute: 140 µs | servo-filter coefficients are initialised once from the nominal `1/FC_CONTROL_HZ`; the measured dt only increments a late-tick counter when `dt > 1.5·T` | coefficients no longer change with tick jitter (iNav `flight/servos.c:122,229-234`); the late-tick counter prints as `control late ticks:` only when non-zero |
| `processServoAutotrim()` scanned the mixer table while disabled: 140 µs | `STATE(AIRPLANE)` is tested before `mixerLoadTable()` | the disabled path returns before the scan |
| Temporary profiler and `g_paramGetCalls` counter | removed | no diagnostic code remains in the control slot |

### 3.3 Post-fix bench capture (before the autotrim move)

Single capture on `FC_C6_GY87` (ESP32-C6FH4, MAC `c8:da:29:0b:54:54`) through the
USB Serial/JTAG console, after the fixes above. One run, one load window; the
numbers are evidence of that run, not guarantees.

```
System load: 50%, cycle time: 4903, PID rate: n/a, RX rate: n/a, System rate: n/a

Task                 Rate  Runs      Overruns  Int(us)  CPU%(1s)
imu                   250      3323         0      4420  22.8%
sensor-slow            50       660         0     20000  2.2%
control               100      1332         0     10951  17.5%
serial                100      1195         0     11291  0.7%
battery                50       652         0     20043  0.9%
telemetry             100      1191         0     11291  0.2%
rx-ibus              1000      6382         1      1753  3.5%
housekeeping           10       133         0    100000  2.6%
```

System load fell from 71% to 50% and the control slot from ~38.5% (the 37–39%
the §3.1 probe reported) to 17.5%. `control` recorded zero
overruns in this window; `rx-ibus` recorded one overrun, stated as measured.
`fade service` does not appear in the log. The control slot was still above
the 15% target at this capture; §3.4 is the follow-up that closed it on that
image.

### 3.4 Servo autotrim moved out of the control slot

The temporary per-section profile (16 counters, one report per second) measured
`processServoAutotrim()` at 130 µs per control run. The function's own update
interval is `SERVO_AUTOTRIM_UPDATE_INTERVAL_MS` = 500 ms
(`main/control/servo_autotrim.c:68`): the discrete path only steps then, and
the continuous path integrates the `dtMs` it is handed. A 10 Hz `servo-trim`
task (LOW priority) is therefore 5× finer than the function's own cadence, and
the control slot no longer carries the scan. The same change also moved the
three hot-path string-keyed parameter reads to the values cached by
`rcOutputRefreshConfig()` (iNav reads the PG struct directly).
`SCHEDULER_MAX_TASKS` rose to 12 so the table still has one free slot with both
IBUS tasks registered.

Two windows on the same image: `control` 14.7% (13 s) and 14.8% (42 s), zero
control overruns, `servo-trim` 0.2% CPU and 0 overruns. `System load` 48%.
These are a **pre-nav-rate `-Og` capture (10 Hz nav)**, historical for the
current `-O2` image; the 100 Hz-nav `-Og` image is captured in §9
(`control` 15.3–15.5%) and the historical 2026-11-18 O2 image in §10 (`control` 12.6–12.9%).
Capture in `docs/fc/evidence/port/2026-11-18-scheduler.md`.

The 10 Hz task still woke every 100 ms even when trim could not run. The
wrapper now mirrors iNav `servos.c:650-667`: it computes
`FEATURE_FW_AUTOTRIM` and the `BOXSERVOAUTOTRIM` mode, and returns before
either variant when both are inactive. A pending `AUTOTRIM_SAVE_PENDING`
still enters the discrete path so the restore runs when the mode is turned
off, and any other in-flight window is reset to IDLE as iNav's deactivation
branch does (`servos.c:566-580`), so toggling the mode restarts a fresh
window. The task stays registered at 10 Hz because the RC mode can be engaged
at runtime; the idle cost is the gate alone.

## 4. Why the task map differs from iNav

iNav's table (`fc/fc_tasks.c`):

| iNav task | Rate | Priority |
|---|---:|---|
| `TASK_PID` | 1000 µs | REALTIME (:476-481) |
| `TASK_GYRO` | gyro looptime | REALTIME (:482-487) |
| `TASK_SERIAL` (owns CLI/MSP) | 100 Hz | LOW (:488-493) |
| `TASK_RX` | 10 Hz fallback, event-driven | HIGH (:527-533) |
| `TASK_BATTERY` | 50 Hz | MEDIUM |
| `TASK_COMPASS` | 10 Hz | MEDIUM |
| `TASK_BARO` | 20 Hz | MEDIUM |
| `TASK_SYSTEM` | 10 Hz | HIGH |

The local tree keeps GYRO/ACCEL/ATTITUDE in `imu` and BARO/COMPASS in
`sensor-slow`, and still merges PID/SERVOS/RX/NAV plus miscellaneous services
into `control`. That is why the control figure cannot be attributed to the PID,
and why a rate change would drag unrelated work with it. `serial` owns MSP/CLI,
as iNav's `TASK_SERIAL` does.

## 5. Applied work and acceptance

The 2026-11-18 goal was to lower overhead and keep 100 Hz control stable. Since
2026-12-01 the control rate follows `looptime` at boot (default 5000 us =
200 Hz; see §1/§2); the original 100 Hz bench results remain historical.

Applied items (all five agreed items are done):

1. Removed the temporary profiler and the parameter-call counter.
2. Fixed-rate control law: `Ki·T`, `Kd/T`, level/rate `alpha` and the
   servo-filter coefficients come from the nominal period (`1/FC_CONTROL_HZ`);
   the measured dt only detects a skip (`dt > 1.5·T`) and records it as a late
   tick. Overruns cannot silently change gains.
3. LEDC write path: register-level `duty.duty = duty << 4` +
   `conf0.para_up = 1`, unchanged duty skipped.
4. `processServoAutotrim()` tests `STATE(AIRPLANE)` before `mixerLoadTable()`,
   so the disabled path does not scan the mixer table.
5. Console and MSP stay in the 100 Hz `serial` task; all serial writes are
   non-blocking.

Acceptance status (2026-11-18). Three evidence sets exist: the **pre-nav-rate
`-Og` image (10 Hz nav)** in `docs/fc/evidence/port/2026-11-18-scheduler.md`,
the **post-nav-rate `-Og` image (100 Hz nav)** in
`docs/fc/evidence/port/2026-11-18-nav-rate.md` (§9), and the **current `-O2`
image** in `docs/fc/evidence/port/2026-11-18-o2.md` (§10):

| Criterion | Target | Measured | Status |
|---|---|---|---|
| `control` overruns over the capture | 0 | 0 (all three images) | met |
| Overruns over all tasks | 0 | `rx-ibus` 2 cumulative on historical 2026-11-18 O2 image; 1 cumulative on each `-Og` image | NOT met (stated as measured, not explained away) |
| Control CPU share at 100 Hz | < 15% | O2 current: 12.6–12.9%; `-Og` pre-nav: 14.7% / 14.8%; `-Og` post-nav: 15.3–15.5% | **met on O2** and on the pre-nav `-Og` image; NOT met on the post-nav `-Og` image (historical) |
| System load | lower than 71% | O2 current: 56%; `-Og` pre-nav: 48%; `-Og` post-nav: 61% | met |
| CLI/MSP responsive at the same rates | unchanged | no rate/priority change to MSP; host 103/103 | met |
| Arming, failsafe and output semantics | unchanged | host tests unchanged | met |
| iNav provenance for each touched coefficient and task rule | present | §7 and the citations above | met |

The pre-nav `-Og` windows are 13 s and 42 s and the post-nav `-Og` capture is
three 1 s windows; the O2 capture is three 1 s windows, not the 60 s run the
original acceptance text named. Overrun counters
accumulate from `schedulerStart()`, so the `rx-ibus` count is not limited to
any window; no longer run is claimed.

The control share fell from ~38.5% to 17.5% with the first round of fixes, to
14.7% / 14.8% after the servo-autotrim move in §3.4 (pre-nav-rate `-Og`), and
to 12.6–12.9% on the historical `-O2` build (2026-11-18). The post-nav-rate `-Og` image read
15.3–15.5% and remains historical. All of these are single load sessions, not
long runs. **The < 15% target was met on the historical 2026-11-18 O2 image (control
12.6–12.9%, system load 56%)** and was met on the pre-nav-rate `-Og` image; the
post-nav-rate `-Og` capture did not meet it. No HIL or flight verification was
performed: no HIL RTH run was done, so none of these figures verifies flight
behaviour.

## 6. Deferred options (not authorised)

- The control rate now follows `looptime` (2026-12-01, default 5000 µs =
  200 Hz); a faster step is the user's choice and the scheduler's 1 kHz ceiling
  is the only bound, as in iNav (no build/startup rejection). Raising the
  default beyond 200 Hz is not part of this work.
- Further bucket splits (`rx`, `nav`, `output`) and making the control period a
  target parameter. The sensor split is applied (`imu` + `sensor-slow`).
- Task priorities are applied (iNav values, §2); no priority work is deferred.

## 7. Recorded deviations / inventions

| Item | Why | Effect |
|---|---|---|
| GYRO + attitude + PID + mixer + PWM merged into one task | single 160 MHz core; one queue/round trip costs more than the section itself | WCET is the sum of the sections; measured in §3; the period is a target parameter |
| `imu`/`sensor-slow` split at 250/50 Hz | isolate the I2C IMU hot path from the barometer and magnetometer services; they keep their internal 100 ms/20 ms due times | the slow task's CPU share is separate from the IMU/attitude path (2.2% in the capture) |
| Task priorities are iNav's static values | match iNav's scheduling order on one core | `imu`/`nav`/`control` REALTIME, `rx-ibus`/`housekeeping` HIGH, `sensor-slow`/`battery`/`ibus-master` MEDIUM, `serial` LOW, `telemetry` IDLE |
| Overdue REALTIME tie-break: earliest deadline | iNav overwrites its selection for each overdue REALTIME task, so its loop keeps the last one, which depends on registration order | differs from iNav only when two REALTIME tasks are overdue; this tree is deterministic |
| Control law uses a fixed nominal T | tick jitter changed gains every period | gains are fixed at `1/FC_CONTROL_HZ`; a late run is counted, not compensated |
| LEDC written at register level instead of `ledc_set_duty_and_update()` | that combined IDF call needs the fade service | hardware evidence: the board logs `Fade service not installed` on every call and the duty never updates; the direct register write does update it |
| IBUS accessory master as its own 1 kHz task | no iNav counterpart; the protocol needs a 2 ms gap | runs only when the accessory port exists |
| IBUS RX polled at 1 kHz | the local driver polls a byte stream | runs only when an IBUS RX port exists; scheduler base rate becomes 1 kHz |
| PID rate = configured loop rate, not the sensor ceiling | the loop must not pretend to sample faster than the driver delivers, and must not be architecturally capped by one bus | the target default plus `looptime` set T; overload is reported by the load metric and, as in iNav, the 100% arming interlock |

## 8. No-approach RTH landing descent ramp

`navRthLandingStep()` now ports the no-approach branch of
`navigation.c:1699-1783`: descent speed ramps between
`nav_land_slowdown_minalt` and `nav_land_slowdown_maxalt` and is clamped to
`nav_land_minalt_vspd..nav_land_maxalt_vspd`. `navSlot()` feeds the resulting
positive rate to `fwAltitudeSetClimbRate(-rate, 0, FW_ALT_CONSTANT)`. The four
parameters are cached and refreshed by `paramChangeCount()`. The
rangefinder-gated `FLARE` stage of the FW-approach autoland path is untouched
and is not claimed fixed by this change.

Both target images build with the change (`FC_C6_GY87` 651200 B;
`FC_S3_GY87` 605728 B, current `-O2`). No HIL or bench flight
verification of the ramp is claimed, and the bench figures above predate it.

## 9. Post-nav-rate bench capture — historical (`-Og`)

Board ESP32-C6FH4, `/dev/ttyACM0`, image `0xa4ee0` (675552 B), flashed
2026-11-18, MAC `c8:da:29:0b:54:54`. This is the **historical `-Og` image**
with `nav` at 100 Hz as a REALTIME task; the current `-O2` image is §10.

`status`: `System load: 61%, cycle time: 4689`.

Three 1 s `tasks` windows (values are the per-task range across the three
windows; `Int(us)` is start-to-start of the last two runs):

| Task | Rate | CPU%(1s) | Int (ms) | Overruns |
|---|---:|---:|---:|---:|
| `imu` | 250 Hz | 24.0–24.2% | 2.96–3.85 | 0 |
| `sensor-slow` | 50 Hz | 2.1–2.3% | — | 0 |
| `nav` | 100 Hz | 12.4–12.6% | 9.23–10.72 | 0 |
| `control` | 100 Hz | 15.3–15.5% | 9.15–10.93 | 0 |
| `serial` | 100 Hz | 0.6% | — | 0 |
| `servo-trim` | 10 Hz | 0.1–0.2% | — | 0 |
| `battery` | 50 Hz | 1.2–1.3% | — | 0 |
| `telemetry` | 100 Hz | 0.2% | — | 0 |
| `rx-ibus` | 1000 Hz | 3.0–3.2% | — | 1 (cumulative since `schedulerStart()`) |
| `housekeeping` | 10 Hz | 1.3–1.4% | — | 0 |

`sched_periodic` stack free: 4788 B.

Result: zero `nav` overruns and zero `control` overruns; `rx-ibus` keeps its
1 cumulative overrun. **`control` 15.3–15.5% is above the < 15% acceptance
target, so that target is NOT met on this historical `-Og` image.** The
nav-rate behaviour change is flashed but **not HIL- or flight-verified**: no HIL
RTH run was performed. Record: `docs/fc/evidence/port/2026-11-18-nav-rate.md`.

## 10. Current O2 bench capture

Board ESP32-C6FH4, `/dev/ttyACM0`, image 651200 B, flashed
2026-11-18, MAC `c8:da:29:0b:54:54`. This is the **historical 2026-11-18 O2 image**: application
`-O2` (`CONFIG_COMPILER_OPTIMIZATION_PERF=y`), bootloader `-Os`
(`CONFIG_BOOTLOADER_COMPILER_OPTIMIZATION_SIZE=y`), `nav` at 100 Hz as a
REALTIME task.

`status`: `System load: 56%, cycle time: ~4186`.

Three 1 s `tasks` windows (values are the per-task range across the three
windows):

| Task | Rate | CPU%(1s) | Overruns |
|---|---:|---:|---:|
| `imu` | 250 Hz | 23.8–24.0% | 0 |
| `nav` | 100 Hz | 9.4–9.5% | 0 |
| `control` | 100 Hz | 12.6–12.9% | 0 |
| `serial` | 100 Hz | 0.6% | 0 |
| `servo-trim` | 10 Hz | 0.1–0.2% | 0 |
| `battery` | 50 Hz | 1.1–1.3% | 0 |
| `telemetry` | 100 Hz | 0.2% | 0 |
| `rx-ibus` | 1000 Hz | 4.8–5.1% | 2 (cumulative since `schedulerStart()`) |
| `housekeeping` | 10 Hz | 1.3–1.4% | 0 |

`sched_periodic` stack free: 4648–6004 B. `control late ticks` 0 (the line was
not printed).

Result: zero `nav` overruns and zero `control` overruns; `rx-ibus` carries 2
cumulative overruns. **`control` 12.6–12.9% and system load 56%: the < 15%
acceptance target is met on this O2 image.** The O2 build initially exposed an
OSD `formatWindSpeed` range warning; a defensive `if (ptr > 0)` guard was added
and host tests pass 103/103. The image is flashed but **not HIL- or
flight-verified**: no HIL RTH run was performed. Record:
`docs/fc/evidence/port/2026-11-18-o2.md`.
