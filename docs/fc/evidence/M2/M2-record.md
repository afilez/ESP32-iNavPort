# M2 / quaternion

Input revision: `docs/fc/components/m2-quaternion.md` (draft), `main/math/fixed.h`
(F1 frozen), `docs/fc/02-coordinate-and-units.md` §9
Produced:
- `main/attitude/quat.h`
- `main/attitude/quat.c`
- `test/spec/test_quat.c`
- `test/CMakeLists.txt` (`test_quat`, `main/attitude` include dir)
- `main/CMakeLists.txt` (`attitude/quat.c` in SRCS)

## Build and test evidence

```
$ cmake -S test -B test/build && cmake --build test/build -j
[100%] Built target test_quat

$ cd test/build && ctest --output-on-failure
      Start  1: test_units
 1/14 Test  #1: test_units .......................   Passed    0.00 sec
 2/14 Test  #2: test_fixed_primitives ............   Passed    0.68 sec
 3/14 Test  #3: test_fixed_transcendental ........   Passed    0.66 sec
 4/14 Test  #4: test_fixed_composition ...........   Passed    0.38 sec
 5/14 Test  #5: test_fc_log ......................   Passed    0.00 sec
 6/14 Test  #6: test_param_defaults ..............   Passed    0.00 sec
 7/14 Test  #7: test_mpu6050 .....................   Passed    0.00 sec
 8/14 Test  #8: test_bmp180 ......................   Passed    0.00 sec
 9/14 Test  #9: test_mag .........................   Passed    0.00 sec
10/14 Test #10: test_msp_fc ......................   Passed    0.00 sec
11/14 Test #11: test_console .....................   Passed    0.00 sec
12/14 Test #12: test_param .......................   Passed    0.01 sec
13/14 Test #13: test_quat ........................   Passed    0.18 sec
14/14 Test #14: test_storage .....................   Passed    0.00 sec

100% tests passed, 0 tests failed out of 14

Total Test time (real) =   1.94 sec
```

`main/attitude/quat.c` also compiles clean under
`gcc -std=c11 -Wall -Wextra -Werror` (exit 0).

`test_quat` covers: identity; 90 deg rotation about each body axis plus the
identity rotation; first-order integration of 90 dps for 1 s about x
(roll 9000 +-50 cdeg); `dtUs` 0/10001 copy the input, 1/10000 integrate;
small-angle integration (10, -5, 3) dps for 1 s against a double exponential
reference; normalise of all-zero and all-`INT32_MIN` quaternions; normalise
idempotence; Euler 90 deg about each axis; the 02 §9 golden vectors (level,
right roll 90, nose up 90, inverted); pitch clamp at +-8999; yaw wrap at
-10 deg and 359/360 deg; 10^6-step drift.

Drift trace (host, 10^6 integrate+normalise steps, 90 dps about x, 1 ms):

```
q = 0.936410670 0.350906053 0.000000000 0.000000000
norm error = 4.879e-10
```

The angle differs from identity because the Q15 gyro code 1475 represents
90.0269 dps, and 10^6 steps span 1000 s; the metric required by §8 is the norm.

## Interface

`main/attitude/quat.h` is exactly §3: `quat_t` is four `q30_t`; the five
functions keep the documented signatures. `quatRotate` maps body to earth with
`v' = v + w*t + qvec x t`, `t = 2 * qvec x v`, using `q30MulQ15`, `q30Mul`
for every product. `quatIntegrate` builds
`q' = q + 0.5 * q (x) (0, omega) * dt` with `q30MulQ15` for the gyro ratio and
`q30MulQ16` for the `0.5 * dt * full-scale-rad/s` scale. `quatToEuler` delegates
to `q30ToRollCdeg`/`q30ToPitchCdeg`/`q30ToYawCdeg`.

## Deviations

- §4 says `quatNormalize` uses an integer inverse square root and one Newton
  step. It delegates to F1 `q30Normalize`, which uses an exact integer square
  root plus one division per component. F1 owns the only root implementation;
  adding a second one is forbidden by the generation task. Zero input still
  returns identity.
- §3.1 names `cdegWrap180`/`cdegWrap360`; F1 does not export them. The roll and
  yaw wraps are therefore integer modulo in `quatToEuler` (not fixed-point
  arithmetic). Roll keeps the closed range [-18000, 18000] that
  `q30ToRollCdeg` returns, so an inverted attitude may report +18000; §9 of 02
  accepts +-180. Yaw is wrapped to [0, 35999].
- `quatIntegrate` clamps `dtUs` by ignoring 0 and >10000 and copying the input,
  as §3.1/§7 require; in-range values are used unchanged.
- The `dtUs` to Q16 scale needs the microseconds-per-second factor. It is an
  integer unit conversion (`1000000`, `2000000` denominators) because F1
  exposes no time helper; no fixed-point operator or physics constant is
  declared locally.
- `quatIntegrate` does not renormalise its output; open question §9.1 defaults
  to renormalising every sample in the caller, and `test_quat` does that.

Next: component complete
Open questions: none
