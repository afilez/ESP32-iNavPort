# M1 / Attitude math utilities

Input revision: `docs/fc/components/m1-fixed-math.md` (draft), `main/math/fixed.h`,
`main/attitude/mahony.c`, `main/attitude/mahony.h`
Produced:
- `main/math/attitude_math.h`
- `main/math/attitude_math.c`
- `test/spec/test_attitude_math.c`
- `test/CMakeLists.txt` (`test_attitude_math`; `attitude_math.c` added to
  `test_mahony` and `test_attitude` link lines)
- `main/CMakeLists.txt` (`math/attitude_math.c` in SRCS)
- `main/attitude/mahony.c` now calls the shared `q15Lpf`; the local static
  `q15Lpf` is deleted

## Build and test evidence

```
$ cmake -S test -B test/build && cmake --build test/build -j
[100%] Built target test_attitude_math

$ cd test/build && ctest --output-on-failure
 1/19 Test  #1: test_units .......................   Passed    0.00 sec
 2/19 Test  #2: test_scheduler ...................   Passed    0.00 sec
 3/19 Test  #3: test_fixed_primitives ............   Passed    0.70 sec
 4/19 Test  #4: test_fixed_transcendental ........   Passed    0.62 sec
 5/19 Test  #5: test_fixed_composition ...........   Passed    0.38 sec
 6/19 Test  #6: test_attitude_math ...............   Passed    0.00 sec
 7/19 Test  #7: test_fc_log ......................   Passed    0.00 sec
 8/19 Test  #8: test_param_defaults ..............   Passed    0.00 sec
 9/19 Test  #9: test_mpu6050 .....................   Passed    0.00 sec
10/19 Test #10: test_bmp180 ......................   Passed    0.00 sec
11/19 Test #11: test_mag .........................   Passed    0.00 sec
12/19 Test #12: test_sensor_bus ..................   Passed    0.00 sec
13/19 Test #13: test_msp_fc ......................   Passed    0.00 sec
14/19 Test #14: test_console .....................   Passed    0.00 sec
15/19 Test #15: test_param .......................   Passed    0.00 sec
16/19 Test #16: test_quat ........................   Passed    0.19 sec
17/19 Test #17: test_mahony ......................   Passed    0.01 sec
18/19 Test #18: test_attitude ....................   Passed    0.00 sec
19/19 Test #19: test_storage .....................   Passed    0.00 sec

100% tests passed, 0 tests failed out of 19

Total Test time (real) =   1.95 sec
```

`test_attitude_math`: 14 tests, 0 failures.

```
$ . tools/reference/esp-idf/export.sh && idf.py build
...
Project build complete. To flash, run:
 idf.py flash
sensor_converter.bin binary size 0x37500 bytes. Smallest app partition is
0x100000 bytes. 0xc8b00 bytes (78%) free.
exit 0
```

`build/sensor_converter.bin`: 226560 bytes.

## Static check (no float, no libm)

```
$ grep -nE '\b(float|double)\b' main/math/attitude_math.c main/math/attitude_math.h
exit 1 (no match)

$ gcc -std=c11 -Wall -Wextra -Werror -I main/math -c main/math/attitude_math.c
exit 0

$ nm -u build/attitude_math.o
                 U q15Clamp
                 U q15Mul
```

The only undefined symbols are F1 primitives; there is no `libm` reference and
no `libfixmath` include.

## Interface

Exactly §3:

- `int32_t cdegWrap180(int32_t cdeg)` — `[-18000, 18000)`.
- `int32_t cdegWrap360(int32_t cdeg)` — `[0, 35999]`.
- `q15_t q15Lpf(q15_t state, q15_t input, q15_t alpha)`.
- `q15_t q15RateLimit(q15_t prev, q15_t target, q15_t maxDelta)`.

All functions are total; no error codes.

## Behaviour notes

- Wrapping reduces modulo 36000 in `int64`, so `INT32_MIN`/`INT32_MAX` cannot
  overflow; `cdegWrap180` then maps `[18000, 35999]` to `[-18000, -1]`.
- `q15Lpf` is `state + alpha * (input - state)` with alpha clamped to
  `[0, 32767]`; alpha 32767 returns the input unchanged. The difference is
  saturated to q15 before `q15Mul` because the two operands can span
  `[-65535, 65535]`; the sum saturates to q15. This reproduces the previous M3
  local filter body exactly for in-range alphas.
- `q15RateLimit` computes the step in `int32`, clamps it to
  `[-maxDelta, maxDelta]` (negative `maxDelta` treated as 0), adds it to `prev`
  and saturates to q15.
- State ownership: §3 takes the filter state as a parameter, so state is
  caller-owned (per instance as required) and M3 keeps zeroing `accelFilt` in
  `mahonyInit`/`mahonyReset`. The document does not define a first-sample
  initialisation flag, so none is added.

## Tests

`test_attitude_math` covers §7:

- wrap at `+-18000`, `+-36000`, `+-54000`, `+-1`, `35999`, `36001`,
  `INT32_MIN`, `INT32_MAX`, and limits `+-36000` away.
- LPF: 120-step step response against a double first-order reference within
  1 LSB (alpha 16384); alpha 0; alpha 32767; alpha `-1` and `INT16_MIN`
  clamped to 0; full-scale opposite step stays inside q15 and saturates the
  difference.
- Rate limit: positive/negative slope, in-range pass-through, zero delta,
  zero and negative `maxDelta`, and saturation at both q15 bounds.

## Deviations

- §10 lists 120 lines for the implementation; `attitude_math.c` is ~68 lines
  and the header ~37, well under the budget.
- The M3 record listed "M1 is not part of this generation" as a deviation;
  this record closes it by swapping in the shared helper without changing M3
  gains, ordering or state.

## Correction

The FC size reported above (`0x37500`, 226560 bytes) came from the default
build directory `build/`, not the `FC_GY87` target. The actual FC target build
is:

```
$ . tools/reference/esp-idf/export.sh
$ idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_gy87 build
...
sensor_converter.bin binary size 0x3a030 bytes. Smallest app partition is 0x100000 bytes. 0xc5fd0 bytes (77%) free.
Bootloader binary size 0x37b0 bytes. 0x4850 bytes (56%) free.
Project build complete.
exit 0
```

The real `FC_GY87` application image is 0x3a030 bytes (237616 bytes), built in
`build_fc/`. The earlier 0x37500 figure is retained above as the default-target
result.
