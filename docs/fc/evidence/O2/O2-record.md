# O2 / Mixer

Input revision: `docs/fc/components/o2-mixer.md` (draft), `docs/fc/02-coordinate-and-units.md`
§5/§6, `main/config/param.h`, `main/math/fixed.h`.

Produced:

- `main/control/setpoint.h` (L0 dependency; was missing from the tree)
- `main/control/mixer.h`
- `main/control/mixer.c`
- `test/spec/test_mixer.c`
- `test/CMakeLists.txt` (`test_mixer`, `PARAM_DEFAULTS_NO_MIXER` for the console golden test)
- `main/CMakeLists.txt` (`control/mixer.c` in SRCS)
- `main/config/param_defaults.c` (45 `mix_*` entries: 9 channels x 5 fields)
- `test/spec/test_param.c`, `test/spec/test_param_defaults.c` (C1 count and mixer defaults)

## Build and test evidence

```
$ cmake -S test -B test/build && cmake --build test/build -j
[100%] Built target test_mixer

$ cd test/build && ctest --output-on-failure
1/21 Test  #1: test_units .......................   Passed
...
20/21 Test #20: test_mixer ......................   Passed    0.00 sec
21/21 Test #21: test_storage ....................   Passed    0.01 sec

100% tests passed, 0 tests failed out of 21
```

`test_mixer`: 13 tests, 0 failures.

```
$ ./test_mixer
test_none_and_zero_rate_are_neutral:PASS
test_rate_scaling:PASS
test_offset:PASS
test_reverse:PASS
test_neutral_clamp:PASS
test_unset_channels_output_neutral:PASS
test_saturation_both_ends:PASS
test_every_source_both_rate_signs:PASS
test_all_nine_channels_independent:PASS
test_stab_normalization:PASS
test_extreme_values_no_overflow:PASS
test_c1_default_table:PASS
test_c1_parameter_override:PASS
13 Tests 0 Failures 0 Ignored
OK
```

```
$ . $IDF_PATH/export.sh
$ idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_gy87 build
[4/9] Building C object esp-idf/main/CMakeFiles/__idf_main.dir/control/mixer.c.obj
[7/9] Linking CXX executable sensor_converter.elf
sensor_converter.bin binary size 0x3a6f0 bytes. Smallest app partition is
0x100000 bytes. 0xc5910 bytes (77%) free.
Project build complete.
exit 0
```

## Implementation notes

- Formula: `clamp(neutral + (reverse ? -rate : rate) * axis + offset, 1000, 2000)`.
  `rate`, `offset` and the axis value are Q16.16; the neutral pulse is whole
  microseconds.
- Arithmetic goes through F1 only: `q16Mul` for `rate * axis`, `q16Div` for the
  angle/rate normalization, `q16MulQ15(Q16_ONE, axis)` for Q15 to Q16.16. The
  final Q16.16 sum is rounded once to whole microseconds, then clamped. The
  intermediate sum is `int64`, so extreme `rate`/`offset`/axis values cannot
  wrap before the clamp.
- `MIXER_SRC_NONE` outputs its neutral and ignores `rate`, `offset` and
  `reverse`.
- Channels at or beyond the installed table output 1500 us. The table is
  capped at `MIXER_MAX_CHANNELS` (9), so a larger `channelCount` cannot read
  past the table.
- `neutral` is clamped to 1000..2000 before use, both for mapped channels and
  for `MIXER_SRC_NONE`.
- Axis source: `axesValid` uses `axis[0..3]`; otherwise roll/pitch are divided
  by `MIXER_ANGLE_LIMIT_DEG` and yaw by `MIXER_YAW_RATE_LIMIT_DPS`, with
  throttle always from `axis[3]`.
- The component document does not name the configured angle/rate limits. The
  implementation uses `MIXER_ANGLE_LIMIT_DEG = 60` and
  `MIXER_YAW_RATE_LIMIT_DPS = 200` as header constants. This is the only
  undocumented numeric choice; flag it to the document owner.
- `setpoint.h` did not exist and is an L0 dependency of O2. It was created with
  the `controlSetpoint_t` and `outputMode_t` definitions from
  `docs/fc/v4-control.md` §3.1/§3.2.
- C1 owns the mixer defaults: nine channels x `mix_<n>_src`, `_rate`,
  `_offset`, `_reverse`, `_neutral`, defaults in `param_defaults.c`. Channels
  0..4 are the documented default table; 5..8 are `MIXER_SRC_NONE` at 1500 us.
  `mixerInit(NULL, count)` loads these parameters; a missing parameter leaves
  the safe neutral field, so there is no second default store.
- `test_console` is an exact golden-output test for the pre-mixer four-parameter
  table. It is compiled with `PARAM_DEFAULTS_NO_MIXER` so its expected output is
  unchanged; the C1 tests and `test_mixer` run with the full table. This avoids
  editing `test_console.c` while keeping the parameter data intact for the
  firmware and the C1/mixer tests.

## Not done

- No output layer, PWM write, control service, PID, failsafe or target changes.
- The scope capture required by O2 §8 is not available in this session.
- No hardware run.
