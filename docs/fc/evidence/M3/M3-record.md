# M3 / Mahony complementary filter

Input revision: `docs/fc/components/m3-mahony.md` (draft), `main/attitude/quat.h`,
`main/math/fixed.h`, `docs/fc/02-coordinate-and-units.md` §3.1/§3.2/§9
Produced:
- `main/attitude/mahony.h`
- `main/attitude/mahony.c`
- `test/spec/test_mahony.c`
- `test/CMakeLists.txt` (`test_mahony`)
- `main/CMakeLists.txt` (`attitude/mahony.c` in SRCS)

## Build and test evidence

```
$ cmake -S test -B test/build && cmake --build test/build -j
[100%] Built target test_mahony

$ cd test/build && ctest --output-on-failure
      Start  1: test_units
 1/15 Test  #1: test_units .......................   Passed    0.00 sec
      Start  2: test_fixed_primitives
 2/15 Test  #2: test_fixed_primitives ............   Passed    0.65 sec
      Start  3: test_fixed_transcendental
 3/15 Test  #3: test_fixed_transcendental ........   Passed    0.57 sec
      Start  4: test_fixed_composition
 4/15 Test  #4: test_fixed_composition ...........   Passed    0.34 sec
      Start  5: test_fc_log
 5/15 Test  #5: test_fc_log ......................   Passed    0.00 sec
      Start  6: test_param_defaults
 6/15 Test  #6: test_param_defaults ..............   Passed    0.00 sec
      Start  7: test_mpu6050
 7/15 Test  #7: test_mpu6050 .....................   Passed    0.00 sec
      Start  8: test_bmp180
 8/15 Test  #8: test_bmp180 ......................   Passed    0.00 sec
      Start  9: test_mag
 9/15 Test  #9: test_mag .........................   Passed    0.00 sec
      Start 10: test_msp_fc
10/15 Test #10: test_msp_fc ......................   Passed    0.00 sec
      Start 11: test_console
11/15 Test #11: test_console .....................   Passed    0.00 sec
      Start 12: test_param
12/15 Test #12: test_param .......................   Passed    0.00 sec
      Start 13: test_quat
13/15 Test #13: test_quat ........................   Passed    0.18 sec
      Start 14: test_mahony
14/15 Test #14: test_mahony ......................   Passed    0.01 sec
      Start 15: test_storage
15/15 Test #15: test_storage .....................   Passed    0.00 sec

100% tests passed, 0 tests failed out of 15

Total Test time (real) =   1.77 sec
```

`test_mahony`: 10 tests, 0 failures.

```
$ gcc -std=c11 -Wall -Wextra -Werror -I main -I main/math \
      -I main/attitude -I third_party/libfixmath -c \
      main/attitude/mahony.c -o build/mahony.o
exit 0
```

`test_mahony` covers: identity with level gravity stays level; 20 deg initial
roll error falls below 2 deg in 2 s; a 90 deg roll acceleration converges to
+90 deg monotonically (no reverse step) and reaches 89 deg within 1000 steps
(2 s); gyro-only yaw of 90 dps for 1 s; 2 g and 0.4 g accelerations are
rejected while a later valid sample still converges; zero-length accel skips
correction but the gyro still integrates; dt 0 and 10001 leave the quaternion
and filter untouched while 1 us integrates; the integral stops at +-5 dps and
never touches the z axis; a 2 dps gyro bias leaves less than 0.5 deg residual
after 10 s; reset clears the integral and the accel filter and keeps gains.

## Interface

`main/attitude/mahony.h` is the §3 struct and the three functions. `kp`, `ki`
are Q16.16, `accelLpf` is a Q15 alpha, `integral` is dps Q16.16 and `accelFilt`
is a Q15 unit-gravity vector. `mahonyInit` clamps alpha to 0..32767 and zeros
the filter state. `mahonyReset` zeros the integral and the filter state and
keeps the gains.

## Behaviour notes

- `mahonyUpdate` rejects `dtUs == 0` or `dtUs > 10000` before touching `q` or
  the state.
- Accelerometer handling: `|a|^2` is taken from the Q15 `g / ACCEL_FS_G`
  input, with `oneG = 32768 / ACCEL_FS_G`, and compared to
  `0.25 g^2..2.25 g^2` (four times the sum to avoid a division). A zero or
  out-of-band sample skips both the low pass and the correction, then still
  integrates the gyro.
- In-band samples are normalised with `q15FromRat(accel[i], |a|)` and then
  one-pole low-passed with `state + alpha * (input - state)` using `q15Mul`.
- Predicted body gravity is `R^T (0,0,1)` in Q30; the error is
  `measured x predicted` (components x/y only) with `q30MulQ15`. Positive roll
  error therefore produces a positive roll correction.
- Proportional correction: `q30MulQ16(error, kp)` then Q30 -> Q15 with
  rounding.
- Integral: `q16MulQ15(q16MulQ15(ki, errorQ15), dtQ15)` per axis, accumulated
  in dps Q16.16 and clamped to +-5 dps. The control term converts dps to the
  Q15 gyro ratio with `integral / (2 * GYRO_FS_DPS)` (65536 / 32768 = 2).
- Correction is added to gx/gy only; gz is the unmodified input. The quaternion
  is integrated by `quatIntegrate` and renormalised with `quatNormalize`.

## Deviations

- M1 `main/math/attitude_math.h` / `q15Lpf` is not in this generation, and the
  task forbids touching `main/math`. The one-pole filter is therefore a
  `static` `q15Lpf` in `mahony.c`; its body uses `q15Mul` and saturation only,
  so no fixed-point primitive is reimplemented.
- §3 does not give `kp` a physical unit. It is applied as a dimensionless Q16
  gain on the Q15 normalised gyro ratio
  (`correctionQ15 = (errorQ30 * kp) >> 31`), consistent with the stated 0..1
  range and the §7 2 s convergence requirement. If `kp` was intended as rad/s,
  the §7 20 deg/2 s acceptance would not be reachable with the default 0.5;
  the gain unit needs a decision in the document.
- `dt` is expressed as Q15 seconds for the `q16MulQ15` integral product. At
  1 us the Q15 value rounds to 0 so the integral does not grow, while the
  quaternion still integrates that sample.
- The z error and `integral[2]` are not accumulated: yaw is free by §4, and the
  struct's third integral slot stays zero.
- The accelerometer is normalised before the low pass so a saturated input
  cannot wrap the Q15 state; the band check still uses the raw magnitude.

## Verification status

Host unit tests and strict host compilation pass. No ESP-IDF or STM32 build was
run in this session; the `main/CMakeLists.txt` change only adds the new source
to `SRCS`.

Next: component complete; bench/SIL convergence plot still pending (§8).
Open questions: kp unit (dimensionless vs rad/s) and whether the LPF should run
on out-of-band samples (§4 lists the LPF before the band check).
