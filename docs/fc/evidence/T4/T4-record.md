# T4 / Float reference

Input revision: `docs/fc/components/t4-float-reference.md` (draft, 101 lines),
`test/spec/fixed_ref.h`, and the existing double-reference tests
`test_fixed_*`, `test_quat`, `test_mahony`, `test_position`, `test_pid`,
`test_alt_hold`.

## Produced

- `test/spec/mocks/float_ref.h/.c`: test-only IEEE-754 helpers for Q15/Q16/Q30
  conversion in both directions, rounding and clamping, degree/radian
  conversion, wrap and wrap-difference, tolerance comparison, first-order low
  pass, quaternion identity/normalise/from-Euler/integrate/Euler, and the
  equirectangular north/east projection.
- `test/sil/attitude_ref.h/.c`: the section 3 interface (`attitudeRef_t`,
  `attitudeRefInit`, `attitudeRefUpdate`, `attitudeRefEuler`,
  `positionRefUpdate`) implemented in `double`. The Mahony update mirrors M3
  (accelerometer band check, unit gravity LPF, gravity error, proportional and
  integral terms, quaternion integration), using the fixed defaults
  kp = 0.5, ki = 1311/65536, accel LPF = 7282/32768 and a +-5 dps integral
  clamp. Invalid `dt`, out-of-range position inputs and a non-finite quaternion
  print the offending value and abort.
- `positionRefInit` / `positionRefReset` are added to give the position
  reference an explicit origin; without an explicit init the first
  `positionRefUpdate` captures the origin, matching N3.
- `test/spec/test_float_ref.c`: 13 tests covering section 7 and the requested
  helpers:
  fixed/double round trips and saturation; wrap boundaries in rad/deg/cdeg;
  tolerance pass/fail; degree/radian round trips; hand-computed LPF
  (0 -> 0.25 -> 0.4375); hand-computed quaternion integration for 90 deg about
  each axis; Euler golden vectors; static gravity 0/0; 90 deg gyro rotations;
  fixed Mahony vs reference peak/RMS; a 1 km position track against the
  production N3 estimator within 2 m; implicit origin capture; and
  failing-input aborts.
- `test/CMakeLists.txt`: new `test_float_ref` target, registered with ctest.
  `spec/mocks/float_ref.c` is also linked into the seven existing test targets
  that now use the shared helpers.
- `test/spec/fixed_ref.h`: now a thin alias layer over `float_ref.h`; the
  existing `fixedRef*` call sites and values are unchanged.
- Refactored tests to use the shared reference helpers, with no tolerance or
  assertion changes:
  - `test_fixed_composition.c`: `assertNear`, Euler-to-quaternion, yaw wrap.
  - `test_fixed_primitives.c`: `assertNear`.
  - `test_fixed_transcendental.c`: `assertNear`, wrapped difference.
  - `test_quat.c`: Q30 conversion, Euler-to-quaternion, component tolerance.
  - `test_mahony.c`: Q30 conversion, Euler-to-quaternion, tolerance.
  - `test_position.c`: north/east reference projection.
  - `test_pid.c`: Q16 conversion, `toD`, tolerance.
  - `test_alt_hold.c`: no double-reference arithmetic was present; unchanged.

## Production seams

None. Every new or changed source is under `test/`. No `main/`, `hw/`,
`esp32c6/`, `stm32f401/`, target, Kconfig or production CMake file was changed.
The new objects are not part of any firmware target.

## Build and verification evidence

```
$ cd test/build && cmake .. && make -j$(nproc)
...
[100%] Built target test_float_ref
```

```
$ ./test_float_ref
13 Tests 0 Failures 0 Ignored
OK
```

```
$ ctest --output-on-failure
100% tests passed, 0 tests failed out of 37
Total Test time (real) =   2.78 sec
```

The 36 pre-existing tests remain green; `test_float_ref` is test 37.

Strict host compile of the three new C files with
`-std=c11 -Wall -Wextra -Werror`: `STRICT_OK`.

## Deviations and limits

- The documented interface path is `test/sil/attitude_ref.h`; the generic
  helper module is also provided at the task's path
  `test/spec/mocks/float_ref.h/.c`. The documented header is the normative
  attitude/position interface and includes the generic helper header.
- The section 3 struct lists `q[4]` and `integral[3]`. A third field,
  `accelFilt[3]`, is appended because M3 keeps an accelerometer LPF state and
  the reference must model the same filter. Values and contracts of `q` and
  `integral` are unchanged.
- `imuSample_t` fields are `int16_t`, so NaN/Inf cannot be stored in a sample.
  The reference still checks all converted values; the non-finite-output guard
  is covered by the abort test that injects NaN into `q` before
  `attitudeRefEuler`.
- The failing-input tests use `fork` and `SIGABRT`, so they are POSIX host
  tests. This matches the host-only T4 scope.
- The reference Mahony uses the same gyro/accelerometer full-scale conversion
  as M3 (`GYRO_FS_DPS` / `ACCEL_FS_G` from `units.h`); differences are
  arithmetic, not tuning.
- `test_alt_hold.c` was inspected but contains only integer altitude-hold
  arithmetic and no duplicated double-reference math, so it was left unchanged.
