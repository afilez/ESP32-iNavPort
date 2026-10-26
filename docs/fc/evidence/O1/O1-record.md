# O1 / PID

Input revision: `docs/fc/components/o1-pid.md` (draft), `main/math/fixed.h`,
`main/math/attitude_math.h`, `docs/fc/02-coordinate-and-units.md` §6
Produced:
- `main/control/pid.h`
- `main/control/pid.c`
- `test/spec/test_pid.c`
- `test/CMakeLists.txt` (`test_pid`, `main/control` include path)
- `main/CMakeLists.txt` (`control/pid.c` in SRCS)

## Build and test evidence

```
$ cmake -S test -B test/build && cmake --build test/build -j
[100%] Built target test_pid

$ cd test/build && ctest --output-on-failure
Test #1: test_units .......................   Passed
Test #2: test_scheduler ...................   Passed
Test #3: test_fixed_primitives ............   Passed
Test #4: test_fixed_transcendental ........   Passed
Test #5: test_fixed_composition ...........   Passed
Test #6: test_attitude_math ...............   Passed
Test #7: test_fc_log ......................   Passed
Test #8: test_param_defaults ..............   Passed
Test #9: test_mpu6050 .....................   Passed
Test #10: test_bmp180 .....................   Passed
Test #11: test_mag ........................   Passed
Test #12: test_sensor_bus .................   Passed
Test #13: test_msp_fc .....................   Passed
Test #14: test_console ....................   Passed
Test #15: test_param ......................   Passed
Test #16: test_quat .......................   Passed
Test #17: test_mahony .....................   Passed
Test #18: test_attitude ...................   Passed
Test #19: test_pid ........................   Passed    0.00 sec
Test #20: test_storage ....................   Passed

100% tests passed, 0 tests failed out of 20
```

`test_pid`: 12 tests, 0 failures.

```
$ ./test_pid
test_p_only_proportionality:PASS
test_output_saturation_both_rails:PASS
test_integrator_accumulates_and_clamps:PASS
test_antiwindup_recovery:PASS
test_no_windup_after_10s_saturation:PASS
test_derivative_on_measurement:PASS
test_zero_dt_holds_state:PASS
test_reset_clears_state:PASS
test_step_response_matches_double_reference:PASS
test_closed_loop_step_and_overshoot:PASS
test_dt_jitter_steady_state_gain:PASS
test_large_dt_no_overflow:PASS
12 Tests 0 Failures 0 Ignored
OK
```

```
$ . $IDF_PATH/export.sh
$ idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_gy87 build
[3/8] Building C object esp-idf/main/CMakeFiles/__idf_main.dir/control/pid.c.obj
[8/8] Generating binary image from built executable
sensor_converter.bin binary size 0x3a030 bytes. Smallest app partition is
0x100000 bytes. 0xc5fd0 bytes (77%) free.
Project build complete.
exit 0
```

## Step response per axis

Same-gain-normalized error step of 1.0 (rate feedforward 0, kd sees rate 0),
10 ms updates, output in loop units, integrator separately. Values printed from
the generated `pid.c` (temporary host harness, not part of the tree).

| axis | gains kp/ki/kd | t=0 | 10 ms | 20 ms | 50 ms | 100 ms | 200 ms | 300 ms | 400 ms | 500 ms |
|---|---|---|---|---|---|---|---|---|---|---|
| roll | 0.80 / 2.0 / 0.02 | 0.0000 | 0.8200 | 0.8400 | 0.8999 | 0.9999 | 1.1998 | 1.3997 | 1.5995 | 1.7994 |
| pitch | 0.70 / 1.8 / 0.02 | 0.0000 | 0.7180 | 0.7360 | 0.7899 | 0.8799 | 1.0598 | 1.2397 | 1.4196 | 1.5995 |
| yaw | 1.20 / 3.0 / 0.00 | 0.0000 | 1.2300 | 1.2600 | 1.3499 | 1.4998 | 1.7997 | 2.0995 | 2.3993 | 2.6992 |

Integrator at 500 ms: roll 0.9995, pitch 0.8995, yaw 1.4992. The ramp is
`kp * error + ki * error * t` with the documented dt truncation
(`dtUs * 65536 / 1000000`), which matches the double reference within 2e-3 per
step in `test_step_response_matches_double_reference`.

## Implementation notes

- Terms: `P = q16Mul(kp, error)`, `I += q16Mul(q16Mul(ki, error), dt)` with
  `dt = dtUs * 65536 / 1000000` computed once, `D = -q16Mul(kd, rate)`
  (derivative on measurement; `rate` is the measured rate in deg/s). Sums use a
  wide integer intermediate and are then clamped, so no int32 intermediate can
  wrap before the clamp.
- Anti-windup: the integrator is clamped to `[integMin, integMax]` every update;
  conditional integration holds it when the pre-integration output is already at
  a rail and `ki * error * dt` pushes further into that rail.
- `dtUs > 100000` is clamped to 100000; `dtUs == 0` performs no state change
  (integrator, `prevError` unchanged) and returns the clamped `P + I` part. The
  document's "returns the previous output" cannot be honoured exactly because
  the normative `pid_t` has no field for the last output; `P + I` with no D
  update is the closest state-free reading and matches the task's "zero dt = no
  integral/derivative update" rule. Flagged for the document owner.
- `prevError` is stored as-is on every non-zero-dt update; the measurement-based
  D term does not consume it.
- `outMin > outMax` / `integMin > integMax` remain TBD as in §9; the clamp order
  gives `outMin` precedence.

## Not done

- No mixer, output layer or control service.
- No hardware execution; host tests and the FC build only.
