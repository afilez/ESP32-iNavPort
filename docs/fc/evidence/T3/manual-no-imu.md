# T3 / manual_no_imu

Input revision: `docs/fc/components/o4-failsafe.md` (sections 4 and 5),
`main/rc/failsafe.c`, `main/rc/rc_output.c`, `main/rc/rc_source.c`,
`main/control/control.c`, `main/fc_main.c`, `main/fc/rc_modes.c`,
`test/sil/sil.c`, `test/sil/sil_scenarios.c`.

## Produced

- `test/sil/sil.h`, `test/sil/sil.c`: `SIL_PROFILE_MANUAL_NO_IMU` checks, the
  `requireManualNoImu` scenario flag, three failure codes
  (`SIL_FAIL_IMU_PRESENT`, `SIL_FAIL_MANUAL_STICK`, `SIL_FAIL_MODE_TABLE`) and
  nine result fields.
- `test/sil/sil_scenarios.c`: `manual_no_imu` entry (no new CMake target).
- `test/sil/gen_scenarios.py`: deterministic input generator for the scenario.
- `test/sil/scenarios/manual_no_imu.{imu,rc,gnss}.csv`.
- `test/sil/reports/manual_no_imu.txt`, `.csv`: run output.
- `tools/sil_run.sh`: unchanged; it discovers the new scenario through
  `sil_runner --list`.

`test/sil/sil_input.c/.h` needed no change: the RC replay already returns all
16 channels, so the aux channel reaches the production `rcModesUpdateActivated`
path unchanged.

No production source, `test/CMakeLists.txt` or `main/CMakeLists.txt` change.
No IDF build was run in this tree.

## Scenario

Duration 2400 ms, RC frames run the whole time. Channel map is the FC_GY87 RC
frame (`ch1` roll, `ch3` throttle, `ch5` arm, `ch7` flight mode):

| Window | ch3 | ch5 | ch7 | Expectation |
|---|---|---|---|---|
| 0..390 ms | 1600 | 1000 | 1000 | disarmed, MANUAL band, output throttle 1000 us |
| 400..790 ms | 1600 | 2000 | 1500 | armed, ANGLE band, output throttle 1600 us, mode STAB |
| 800..1190 ms | 1600 | 2000 | 2000 | armed, NAV RTH/WP band, output throttle 1600 us |
| 1200..2400 ms | 1600 | 1000 | 1000 | disarmed again, MANUAL band, output throttle 1000 us |

The IMU log has a row every 2 ms with `i2c_present = 0`, so the mock MPU6050 is
absent for the whole run (`missing_imu = 0` counts replay gaps, not absence).
GNSS is empty.

## Assertions

Manual, no IMU:

- `att_valid_samples == 0`: the attitude service never reports valid.
- The scenario exercised both ARM states.
- While ch5 is low (disarmed), the throttle output stays at
  `TARGET_THROTTLE_ZERO_US` (1000 us); `disarmed_throttle_max_dev_us` is 0.
- While ch5 is high (armed), the throttle output follows ch3;
  `armed_throttle_max_dev_us` is 0 (limit 15 us).
- The aux table is exercised in all three bands and
  `rcModesDeriveOutputMode(true)` returns MANUAL (1000 us band), STAB (1500 us
  band) and NAV (2000 us band). `loop_mode_manual` and `loop_mode_stab` check
  the same bands against the running output mode.

The fields are printed by `sil_runner` as `manual_no_imu ...` and
`aux_mode_manual/...` so `tools/progress.sh` consumers can cite them.

## Result

`bash tools/sil_run.sh` runs every scenario; the `manual_no_imu` part is:

```
SCENARIO manual_no_imu PASS
  duration_ms=2400 samples=240 steps=240 csv_rows=240
  peak_attitude_cdeg=0 rms_attitude_cdeg=0
  cross_track_max_cm=0 rth_distance_cm=0 altitude_error_mm=0
  gnss_loss_transition_ms=0 missing_imu=0 missing_rc=0 missing_gnss=0
  final_mode=0 final_nav_state=0 final_failsafe_state=0 final_throttle_us=1000
  waypoints_reached=0/0
  axis_steps roll=0 pitch=0 yaw=0
  step_overshoot_us=0,0,0 step_settle_ms=0,0,0
  step_peak_us=0,0,0 step_steady_us=0,0,0
  windup_drift_us=0 windup_residual_us=0
  manual_no_imu att_valid_samples=0 disarmed_throttle_max_dev_us=0 armed_throttle_max_dev_us=0
  aux_mode_manual=0 aux_mode_stab=1 aux_mode_nav=2 loop_mode_manual=0 loop_mode_stab=1 loop_mode_nav_band=0
RESULT manual_no_imu EXPECTED
```

Trace (`test/sil/reports/manual_no_imu.csv`; `mode` 0 = MANUAL, 1 = STAB,
`mode_pwm_us` is ch7, `pwm2_us` is the throttle output on this target):

```
time_ms,att_valid,mode,failsafe,rc_valid,mode_pwm_us,pwm2_us
390,0,0,0,1,1000,1000
410,0,1,0,1,1500,1600
790,0,1,0,1,1500,1600
810,0,0,0,1,2000,1600
1190,0,0,0,1,2000,1600
1210,0,0,0,1,1000,1000
```

Self test in the same run: `7 Tests 0 Failures 0 Ignored`.

The run also reports the two scenarios that were already `UNEXPECTED` at this
revision (`gnss_track`, `nav_4wp_2km`). They do not involve this scenario and
the result is unchanged by it; `tools/sil_run.sh` therefore still exits 1 on
that pre-existing pair.

## Negative controls

Each case was applied to the checked-in inputs, run directly through
`test/build/sil_runner manual_no_imu`, then restored byte-for-byte:

| Mutation | Observed | Failure code |
|---|---|---|
| ch5 held at 1000 (never armed) | no armed window, `final_throttle_us=1000` | `SIL_FAIL_MANUAL_STICK` (18, "the scenario did not exercise both ARM states") |
| ch7 held at 1500 (no band change) | only the STAB band seen | `SIL_FAIL_MODE_TABLE` (19, "the aux table did not exercise all three bands") |
| `i2c_present = 1`, az = 2048 | `att_valid_samples=240` | `SIL_FAIL_IMU_PRESENT` (17, "attitude was valid although the IMU was absent") |

## Deviations and limits

- `loop_mode_nav_band = 0` is expected: without a navigation solution the
  derived mode stays out of NAV (the NAV box only reaches `OUTPUT_MODE_NAV`
  when `navValid` is true). The NAV mapping is asserted on the aux table with
  `rcModesDeriveOutputMode(true)`, which is the manual-track property this
  checkpoint decides; a real NAV entry needs a GNSS/attitude solution and
  belongs to the navigation track.
- The scenario ends disarmed in the MANUAL band so the final-sample direction
  and level-hold checks are not triggered by an armed throttle value.
- IMU absence is modelled with `i2c_present = 0` rows rather than a header-only
  file, because `primeI2c()` would otherwise leave the mock device present at
  boot.
- Bench behaviour (real receiver, ESC) is out of scope; this is a host SIL
  record only. V4-4b keeps that half.
