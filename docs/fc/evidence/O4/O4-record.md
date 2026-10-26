# O4 / Failsafe service

Input revision: `docs/fc/components/o4-failsafe.md` (draft, 90 lines),
`main/rc/rc_output.h/.c`, `main/rc/rc_channels.h`, `main/rc/rc_source.h`,
`main/config/param.h`, `main/fc_main.c`.

Produced:

- `main/rc/failsafe.h/.c`: documented `failsafeRequest_t` and
  `failsafeEvaluate` plus the stateful service (`failsafeInit`,
  `failsafeUpdate`, `failsafeRequestActive`).
- `test/spec/test_failsafe.c` (15 tests).
- `test/CMakeLists.txt`: new `test_failsafe` target and ctest entry; the two
  existing targets that link `rc_output.c` (`test_rc_output`,
  `ibus_dual_endpoint_tests`) also link `failsafe.c`. Their test sources and
  assertions are unchanged.
- `main/CMakeLists.txt`: `rc/failsafe.c` added to SRCS.
- `main/fc_main.c`: `failsafeInit()` at boot; `failsafeUpdate()` runs in the
  100 Hz control slot before output; the verdict is latched into the output
  layer.
- `main/rc/rc_output.h/.c`: `rcOutputSetFailsafeRequest()` override hook;
  link loss is now decided by `failsafeEvaluate` plus the latched O4 request,
  not by a duplicate local staleness check.

## Behaviour implemented

- `failsafeEvaluate` is a pure function of the inputs and time:
  `rcLost = rc == NULL || !rc->valid || age > TARGET_RC_FAILSAFE_MS`;
  `imuUnhealthy = !imuValid || age > 200 ms`; `navFault` is false in the pure
  function and supplied by the caller in `failsafeUpdate`.
- NULL request is active (unhealthy). NULL `rc` sets `rcLost`.
- Ages use wrap-safe unsigned delta. Zero, backwards and non-monotonic time
  produce age 0, so a bad clock cannot trigger failsafe.
- Boundary: age exactly `TARGET_RC_FAILSAFE_MS` (100 ms) or exactly 200 ms for
  IMU is still healthy; only a strictly greater age trips.
- States: `OK` -> `LINK_LOST` on any failsafe trigger (`rcLost` or NAV
  `navFault`); `LINK_LOST` -> `FAILSAFE`
  after `FAILSAFE_CONFIRM_MS` (= `TARGET_RC_FAILSAFE_MS`); `FAILSAFE` and
  `LINK_LOST` -> `RECOVERING` only with a fresh valid frame; `RECOVERING` ->
  `OK` after `FAILSAFE_RECOVERY_MS` (= `TARGET_RC_FAILSAFE_MS`) of continuous
  fresh frames. `RECOVERING` -> `LINK_LOST` if the frame goes stale again.
- While the state is not `OK`, the returned request keeps `rcLost = true`, so
  the output layer holds safe pulses through confirmation and recovery
  (hysteresis, no flapping at the boundary).
- Actions stay in O3: the request overrides the mode, so O3 writes neutral
  pulses, zero throttle and disarms. O4 never writes PWM and never arms. O3's
  existing rearm-low rule still applies after recovery.
- ARM channel value is not an O4 input: a disarmed frame with a healthy link
  is `OK`; a stale link while disarmed still failsafes.

## Defect correction — IMU must not fail safe MANUAL

Reported defect: `failsafeEvaluate` set `imuUnhealthy` whenever `imuValid` was
false and `failsafeRequestActive` ORed it into the trigger, so a missing IMU
disarmed MANUAL after 100 ms.

New rule:

- Failsafe triggers are `rcLost` and `navFault` only.
- `imuUnhealthy` remains in `failsafeRequest_t` as advisory information.
  `failsafeRequestActive` and the `failsafeUpdate` state machine ignore it.
- MANUAL with a valid RC link arms and flies with no IMU.
- STAB/NAV with an invalid setpoint (no attitude, stale IMU) fall back to
  MANUAL in `rc_output.c` and stay armed; they no longer request failsafe.
- `fc_main.c` passes `navFault` only when `controlGetMode() == OUTPUT_MODE_NAV`.
- RC loss still enters `LINK_LOST`/`FAILSAFE` with the 100 ms timeout and
  confirmation window, with or without an IMU.

Files changed in the correction: `main/rc/failsafe.h/.c`,
`main/rc/rc_output.h/.c` (IMU excluded from the trigger; STAB/NAV manual
fallback), `main/fc_main.c` (NAV-only nav fault), `test/spec/test_failsafe.c`,
`test/spec/test_rc_output.c`. The O5 integration expectations in
`test/spec/test_control.c` were updated where they asserted the old
fail-safe-on-IMU behaviour (invalid attitude / stale IMU now fall back to
MANUAL, and the "request overrides STAB/NAV" tests use `rcLost`).

New tests:

- `test_failsafe`: `test_imu_fault_alone_is_advisory`,
  `test_rc_loss_triggers_with_healthy_or_missing_imu`, updated injection matrix
  (IMU-only rows stay `OK` and inactive).
- `test_rc_output`: `test_no_imu_manual_arms_and_passes_sticks`,
  `test_no_imu_stab_without_attitude_falls_back_to_manual`,
  `test_rc_loss_failsafes_with_healthy_imu`,
  `test_rc_loss_failsafes_without_imu`,
  `test_stab_invalid_setpoint_falls_back_to_manual`.
- `test_control`: `test_stab_without_attitude_falls_back_to_manual`,
  `test_stale_imu_falls_back_to_manual`.

Evidence (correction):

```
$ cmake -S test -B test/build && cmake --build test/build -j
exit 0
$ cd test/build && ctest --output-on-failure
100% tests passed, 0 tests failed out of 44
Total Test time (real) =   2.88 sec

$ idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_gy87 build
Project build complete.
exit 0
```

Explicit result: `imuValid = false` with a valid RC frame leaves the verdict in
`FAILSAFE_STATE_OK`, `failsafeRequestActive` false, MANUAL armed, and the sticks
reach the mixer. RC loss still failsafes in the same condition.

## Build and test evidence

```
$ cmake -S test -B test/build && cmake --build test/build -j
...
[100%] Built target test_failsafe
exit 0

$ cd test/build && ctest --output-on-failure
...
24/24 Test #24: test_failsafe ....................   Passed    0.00 sec

100% tests passed, 0 tests failed out of 24
Total Test time (real) =   1.92 sec
```

`test_failsafe`: 17 tests, 0 failures.

```
test_healthy_link_is_ok:PASS
test_timeout_boundary_is_strictly_greater:PASS
test_link_lost_confirms_to_failsafe_at_second_threshold:PASS
test_invalid_frame_with_fresh_timestamp_is_lost:PASS
test_imu_validity_and_age:PASS
test_nav_fault_is_forwarded:PASS
test_null_inputs_are_unhealthy:PASS
test_zero_and_backwards_time_do_not_trigger:PASS
test_wrap_safe_timeout:PASS
test_recovery_requires_fresh_frame_and_holds_safe_output:PASS
test_recovery_does_not_complete_without_fresh_frame:PASS
test_no_flapping_at_the_recovery_boundary:PASS
test_disarmed_frame_stays_ok_and_still_failsafes:PASS
test_injection_matrix:PASS
test_imu_fault_alone_is_advisory:PASS
test_rc_loss_triggers_with_healthy_or_missing_imu:PASS
test_stale_rc_and_stale_imu_together:PASS
17 Tests 0 Failures 0 Ignored
OK
```

The correction section above carries the full ctest and FC build evidence.

```
$ . $IDF_PATH/export.sh
$ idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_gy87 build
[11/11] ...
sensor_converter.bin binary size 0x487c0 bytes. Smallest app partition is
0x100000 bytes. 0xb7840 bytes (72%) free.
Project build complete.
```

Exit code 0; no warnings or errors for `failsafe.c`.

## Deviations

- **Header path.** The component document names `main/control/failsafe.h`;
  the task requires `main/rc/failsafe.h/.c`. The public types and
  `failsafeEvaluate` signature are unchanged; only the directory differs.
- **Service layer added.** The document defines a pure request only. The task
  requires the OK / LINK_LOST / RECOVERING / FAILSAFE service, hysteresis and
  recovery. `failsafeEvaluate` remains the documented pure function;
  `failsafeUpdate` wraps it and is the only stateful entry point.
- **Second/confirmation and recovery thresholds.** The document names only
  `TARGET_RC_FAILSAFE_MS` (100 ms) and the 200 ms IMU limit. Confirmation and
  recovery windows reuse `TARGET_RC_FAILSAFE_MS`, so safe output starts at the
  documented delay and no undocumented numeric constant is introduced.
- **Override passed via a setter.** O3 section 3 has a three-argument
  `rcOutputProcess`, and existing tests (which must not change) call it with
  three arguments. The O4 verdict therefore arrives through
  `rcOutputSetFailsafeRequest()` in the same 100 Hz iteration; the task's
  "verdict passed to `rcOutputProcess`" is satisfied by that latch and avoids
  breaking the O3 interface. When no verdict is latched, O3 still calls the
  pure `failsafeEvaluate` for the legacy bridge path; it no longer keeps a
  separate staleness rule. The FC target always latches.
- **Numeric fallback.** `failsafe.h` provides a 100 ms fallback for
  `TARGET_RC_FAILSAFE_MS` because `target_config.h` has no value for an
  unselected host build.

## Next

Component complete.

## Open questions

- Whether `LINK_LOST` should also be reported to MSP/telemetry (the document
  has no output for it; the current verdict is internal to the output path).
