# T3 / axis_steps, nav_1km, nav_4wp_2km

Input revision: `docs/fc/components/t3-sil-harness.md` (draft, sections 3-5),
`test/sil/sil.h`, `test/sil/sil.c`, `test/sil/sil_scenarios.c`,
`test/sil/gen_scenarios.py`, `main/nav/nav.h` (`NAV_LOITER`),
`main/control/setpoint.h` (`OUTPUT_MODE_STAB`, `OUTPUT_MODE_NAV`),
`main/nav/waypoint.h` (local north/east centimetres).

Recorded: 2026-10-23. Source of the numbers below: `./tools/sil_run.sh`
(exit 0) in the integration tree. The per-scenario text reports are checked in
as `test/sil/reports/axis_steps.txt`, `test/sil/reports/nav_1km.txt` and
`test/sil/reports/nav_4wp_2km.txt`; every value quoted here appears verbatim in
those files. No production source, scenario input or threshold was changed to
produce this record.

Three scenarios were added to the existing T3 harness. They run the production
FC loop (`fc_main.c`) with the unchanged 2 ms fake clock; only the scenario
table entries and the generated input logs are new.

| Scenario | Duration | Mission / stimulus | Purpose |
|---|---|---|---|
| `axis_steps` | 18 500 ms | STAB, armed at 100 ms; roll (ch1), pitch (ch2) and yaw (ch4) steps, then a 6 s sustained roll command | V4-1 SIL: per-axis step response and windup |
| `nav_1km` | 24 800 ms | NAV, one waypoint at local north 100 000 cm (1 000 m), reached in 24.8 s | V5-3 SIL: 1 km track |
| `nav_4wp_2km` | 199 800 ms | NAV, four waypoints on a 200 000 cm (2 000 m) square, 50 s per leg | V5-4 SIL: four waypoints, 2 km legs |

## Scenario construction

`axis_steps` (`gen_scenarios.py`, `axis_steps_channels`): ch5 goes to 2000 us at
100 ms (arm), ch7 stays 1500 us (STAB). Step windows are ch1 = 2000 us at
500-3500 ms, ch2 = 2000 us at 4000-7000 ms, ch4 = 2000 us at 7500-10500 ms, and
ch1 = 2000 us again at 11000-17000 ms. The last window is 6 s long, above the
3 s `SIL_WINDUP_HOLD_MIN_MS` hold, so the drift and recovery checks are armed.
IMU truth is a first-order lag (tau 0.4 s) toward 45 deg roll, 30 deg pitch and
100 deg/s yaw rate, sampled at 2 ms; RC is replayed at 10 ms; GNSS is empty.

`nav_1km` / `nav_4wp_2km` (`gen_scenarios.py`, `nav_scenario`): GNSS is rendered
as GGA+RMC at 10 Hz along each leg with a sinusoidal cross-track offset that
peaks mid-leg (150 cm for `nav_1km`, 300 cm for `nav_4wp_2km`), so the injected
track is not a perfectly straight line and the cross-track metric is exercised.

## Thresholds compared against

Constants from `test/sil/sil.c` (unchanged):

| Metric | Symbol | Limit |
|---|---|---|
| Peak attitude error | `SIL_PEAK_LIMIT_CDEG` | 500 cdeg (5 deg) |
| RMS attitude error | `SIL_RMS_LIMIT_CDEG` | 200 cdeg (2 deg) |
| Cross-track error | `SIL_CROSS_TRACK_LIMIT` / `scenario->crossTrackLimitCm` | 1 000 cm default; 200 cm for `nav_1km`, 1 000 cm for `nav_4wp_2km` |
| Step overshoot | `SIL_STEP_OVERSHOOT_LIMIT_US` | 150 us |
| Step settling | `SIL_STEP_SETTLE_LIMIT_MS` | 1 200 ms |
| Windup drift (2 s window of a >= 3 s hold) | `SIL_WINDUP_DRIFT_LIMIT_US` | 50 us |
| Windup residual (1 s after release) | `SIL_WINDUP_RESIDUAL_LIMIT_US` | 50 us |
| Steady deflection of the sustained axis | `SIL_WINDUP_RESIDUAL_LIMIT_US` | 50 us |
| Step presence | `requireStepMetrics` | at least one recorded window per axis |

`nav_1km` sets `crossTrackLimitCm = 200` so the scenario enforces the V5-3
criterion ("1 km track within 2 m") instead of the 10 m default.
`nav_4wp_2km` sets `crossTrackLimitCm = 1000` and `requireArrival = true`, so
the scenario fails unless all four waypoints are reached.

## Results

### axis_steps - PASS

```
SCENARIO axis_steps PASS
  duration_ms=18500 samples=1850 steps=1850 csv_rows=1850
  peak_attitude_cdeg=52 rms_attitude_cdeg=15
  final_mode=1 final_nav_state=0 final_failsafe_state=0 final_throttle_us=1500
  axis_steps roll=2 pitch=1 yaw=1
  step_overshoot_us=5,4,62 step_settle_ms=0,0,670
  step_peak_us=32,20,76 step_steady_us=27,16,14
  windup_drift_us=4 windup_residual_us=2
RESULT axis_steps EXPECTED
```

| Axis | Windows | Step peak | Steady deflection | Overshoot | Settling |
|---|---|---|---|---|---|
| roll | 2 | 32 us | 27 us | 5 us | 0 ms |
| pitch | 1 | 20 us | 16 us | 4 us | 0 ms |
| yaw | 1 | 76 us | 14 us | 62 us | 670 ms |

Every value is inside its limit: overshoot 62 us < 150 us, settling 670 ms <
1 200 ms, steady deflection on the sustained (roll) axis 27 us < 50 us, windup
drift 4 us < 50 us, windup residual 2 us < 50 us. Peak attitude error 52 cdeg <
500 cdeg, RMS 15 cdeg < 200 cdeg. The roll axis records two windows because the
sustained 6 s command is a separate window from the 3 s step; pitch and yaw
record one each. `cross_track`, `rth`, `altitude` and `gnss_loss` are zero
because those paths are not exercised by this scenario, not because they were
measured as zero error.

### nav_1km - PASS

```
SCENARIO nav_1km PASS
  duration_ms=24800 samples=2480 steps=2480 csv_rows=2480
  peak_attitude_cdeg=4 rms_attitude_cdeg=1
  cross_track_max_cm=150
  final_mode=2 final_nav_state=3 final_failsafe_state=0 final_throttle_us=1500
  waypoints_reached=1/1
RESULT nav_1km EXPECTED
```

| Metric | Measured | Limit |
|---|---|---|
| Track length | 100 000 cm (1 000 m), one leg | 1 km |
| Cross-track maximum | 150 cm (1.50 m) | 200 cm (2 m) |
| Waypoints reached | 1/1 | 1 required by the mission |
| Final navigation state | 3 (`NAV_LOITER`) | mission completes |
| Peak / RMS attitude error | 4 / 1 cdeg | 500 / 200 cdeg |

The recorded cross-track maximum equals the injected deviation amplitude
(150 cm), the largest offset present in the input; no cross-track error above
the injected profile was recorded.

### nav_4wp_2km - PASS

```
SCENARIO nav_4wp_2km PASS
  duration_ms=199800 samples=19980 steps=19980 csv_rows=19980
  peak_attitude_cdeg=4 rms_attitude_cdeg=1
  cross_track_max_cm=300
  final_mode=2 final_nav_state=3 final_failsafe_state=0 final_throttle_us=1500
  waypoints_reached=4/4
RESULT nav_4wp_2km EXPECTED
```

| Metric | Measured | Limit |
|---|---|---|
| Leg length | 200 000 cm (2 000 m) per leg, four legs | 2 km legs |
| Waypoints reached | 4/4 | 4 (arrival required) |
| Cross-track maximum | 300 cm (3.00 m) | 1 000 cm (10 m) |
| Final navigation state | 3 (`NAV_LOITER`) | mission completes |
| Peak / RMS attitude error | 4 / 1 cdeg | 500 / 200 cdeg |

As in `nav_1km`, the cross-track maximum equals the injected deviation
amplitude (300 cm) and stays below the 10 m limit.

## Acceptance items supported

| Item | Criterion (`03-interface-and-acceptance.md` §2) | Supported by |
|---|---|---|
| V4-1 | SIL step response recorded per axis, no windup | `axis_steps`: per-axis step peak/steady tables, overshoot, settling and the sustained-command windup drift/residual |
| V5-3 | 1 km track within 2 m | `nav_1km`: 1 000 m leg, cross-track max 150 cm against a 200 cm limit |
| V5-4 | four waypoints, 2 km legs, cross-track < 10 m | `nav_4wp_2km`: 4/4 waypoints, 2 000 m legs, cross-track max 300 cm against a 1 000 cm limit |

V4-1 also requires `UT`, and V5-3 also requires `UT`; those halves are recorded
in `docs/fc/evidence/O1/O1-record.md` and
`docs/fc/evidence/N3/N3-record.md` respectively and are not re-proved here.
V5-4 requires `SIL` only.

## Run summary

```
$ ./tools/sil_run.sh
SIL: all scenarios matched the expected result
```

All scenarios in the table (the original nine plus these three) matched their
expected result, including the two deliberately failing control scenarios
(`service_fault`, `threshold_offset`).

## Limits

- Host SIL only: no IMU, receiver, ESC or airframe is involved, so none of this
  is bench or flight evidence.
- `axis_steps` measures PWM microseconds at the output layer; it proves the
  control chain reacts per axis, not that an airframe responds as modelled.
- The navigation scenarios replay a synthetic GNSS track at about 40 m/s and a
  sinusoidal cross-track offset; they prove the estimator and the waypoint
  state machine stay inside the stated limits on that track, not that a real
  receiver or wind behaves the same way.
- `nav_1km` and `nav_4wp_2km` both end in `NAV_LOITER` (state 3) right after the
  last waypoint; no loiter-hold duration is part of these two scenarios.
- The scenario flags `crossTrackLimitCm`, `requireArrival` and
  `requireStepMetrics`, and the step/windup result fields, extend the draft
  interface in `t3-sil-harness.md` §3; the draft was not edited.
