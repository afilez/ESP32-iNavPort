# 2026-11-18 — scheduler priorities and control-slot cost

Scope: the applied scheduling/control-cost work — iNav-style task priorities,
the `imu`/`sensor-slow` split, MSP in `serial`, the fixed nominal control
period, the register-level LEDC write, and the servo autotrim move to the 10 Hz
`servo-trim` task (the first capture still shows the earlier early-out). This
record contains two bench windows, not a timing guarantee.

## Environment

| Item | Value |
|---|---|
| Date | 2026-11-18 |
| Board | ESP32-C6FH4 (QFN32), single HP RISC-V core + LP core, 160 MHz |
| MAC | `c8:da:29:0b:54:54` |
| Console | USB Serial/JTAG (`/dev/ttyACM0`), `CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG` |
| Revision | HEAD `3181496` plus the uncommitted scheduler/control-cost worktree changes; the image was built from that worktree, not from a committed revision |
| Firmware | `FC_C6_GY87`, `sensor_converter.bin` `0xa4c60` (674912 B) |

Flash and monitor:

```
idf.py -p /dev/ttyACM0 flash monitor
```

Host tests for the same worktree: `100% tests passed, 0 tests failed out of 106`.
`FC_S3_GY87` builds at `0x9c920` (641312 B); no S3 hardware was flashed.

## CLI entry

The console needs the CLI entry character first. `status` and `tasks` are only
interpreted inside a CLI session:

```
#
status
tasks
```

Without the leading `#` the line is not a CLI command and the two outputs below
do not appear.

## Capture (`status` + `tasks`, verbatim)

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

`Int(us)` is the start-to-start interval of the last two runs, not the run
cost; `CPU%(1s)` is the task share of the last completed 1 s load window.

## Results

| Observation | Result |
|---|---|
| `System load` | 50% (previous capture: 71%) |
| `control` CPU share at 100 Hz | 17.5% (previous: ~38.5%) at this pre-autotrim capture; the < 15% acceptance target was not met here — the follow-up capture below reaches 14.7% / 14.8% |
| `control` overruns | 0 |
| `rx-ibus` overruns | 1 in the same window; recorded as measured, not explained away |
| `imu` / `sensor-slow` split | present as separate tasks at 250 Hz / 50 Hz |
| `serial` owns MSP/CLI | `serial` present at 100 Hz; no MSP work in `control` |
| `Fade service` | absent from the console log; the LEDC duty updates through the register path |

## LEDC write path

`ledc_set_duty_and_update()` was rejected: on this board it logs
`Fade service not installed` on every call and never updates the duty.
`esp32c6/hal_pwm.c` therefore writes the C6 LEDC registers directly,

```c
LEDC.channel_group[PWM_LEDC_MODE].channel[channel].duty.duty = duty << 4;
LEDC.channel_group[PWM_LEDC_MODE].channel[channel].conf0.para_up = 1;
```

the same two operations `ledc_ll_set_duty_int_part()` and
`ledc_ll_ls_channel_update()` perform (ESP-IDF
`hal/esp32c6/include/hal/ledc_ll.h:330,285`). An unchanged duty is skipped, and
`Fade service not installed` disappeared from the log.

## Control period

The servo filter and the control gains use the nominal `1/FC_CONTROL_HZ`; the
measured dt only increments a late-tick counter when `dt > 1.5·T`. `tasks`
prints `control late ticks: <n>` only when the counter is non-zero; the field
is absent from this capture. The temporary per-section profiler and the
parameter-call counter are removed.

## Follow-up capture: servo autotrim moved to `servo-trim` (same day)

`processServoAutotrim()` measured 130 µs per control run in the temporary
per-section profile; its own update interval is 500 ms
(`SERVO_AUTOTRIM_UPDATE_INTERVAL_MS`, `main/control/servo_autotrim.c:68`). It
now runs in a 10 Hz LOW-priority `servo-trim` task, so the profiler and the
hot-path string-keyed parameter reads were removed before this capture.
`SCHEDULER_MAX_TASKS` is 12 (11 registrations when both IBUS tasks exist).

Firmware `sensor_converter.bin` `0xa4c70` (674928 B); `FC_S3_GY87` builds at
`0x9c940` (641344 B). Host tests: `100% tests passed, 0 tests failed out of
106`. No `ledc` / `Fade service` line in the console output.

### Capture at 13 s (`status` + `tasks`, verbatim)

```
System load: 48%, cycle time: 3454, PID rate: n/a, RX rate: n/a, System rate: n/a

Task                 Rate  Runs      Overruns  Int(us)  CPU%(1s)
imu                   250      3537         0      3460  22.6%
sensor-slow            50       700         0     20002  2.4%
control               100      1417         0      9188  14.7%
serial                100      1286         0     10055  0.7%
servo-trim             10       141         0    100000  0.2%
battery                50       698         0     20058  1.1%
telemetry             100      1277         0     11228  0.2%
rx-ibus              1000      7085         1      3917  3.6%
housekeeping           10       141         0    100000  2.3%
```

### Capture at 42 s (second window)

```
System load: 48%, cycle time: 4000, PID rate: n/a, RX rate: n/a, System rate: n/a

Task                 Rate  Runs      Overruns  Int(us)  CPU%(1s)
imu                   250     10839         0      4000  22.8%
sensor-slow            50      2149         0     20217  2.3%
control               100      4342         0     10970  14.8%
serial                100      3930         0     10124  0.7%
servo-trim             10       432         0    100000  0.2%
battery                50      2141         0     23394  1.1%
telemetry             100      3913         0     11401  0.2%
rx-ibus              1000     21857         1      2916  3.6%
housekeeping           10       433         0    100000  2.4%
```

Result: `control` 14.7% and 14.8% in two windows, zero control overruns, so the
< 15% acceptance target is met in this capture. `servo-trim` ran 141/432 times
at 0.2% CPU with zero overruns. `rx-ibus` again records 1 overrun, counted from
`schedulerStart()`.

## Related records

- `docs/fc/task-scheduling-remediation.md` — task map, pre-fix baseline, the
  causes and their resolution, acceptance status.
- `docs/fc/components/h3-scheduler.md` §4 — dispatch rule and task table.
- `docs/fc/fix-list.md`, "Task cost and fixed-rate control" — the applied
  result (final 14.7/14.8%, historical 17.5% before the autotrim move).