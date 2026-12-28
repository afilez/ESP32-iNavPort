# N6 / N6

Input revision: `docs/fc/components/n6-altitude-hold.md` (draft, read
2026-10-23), `main/sensors/sensor_bus.h`, `main/sensors/bmp180.h`,
`main/control/control.h`, `main/nav/nav.h`, `main/config/param.h`.

Produced:

- `main/nav/alt_hold.h` (new)
- `main/nav/alt_hold.c` (new)
- `test/spec/test_alt_hold.c` (new, 10 tests)
- `test/CMakeLists.txt` (`test_alt_hold`)
- `main/CMakeLists.txt` (`nav/alt_hold.c` in SRCS)
- `main/fc_main.c` (10 Hz altitude-hold step and NAV setpoint handoff)
- `docs/fc/evidence/N6/N6-record.md`

No change to the barometer driver, sensor bus, control internals, nav FSM,
drivers, config, protocol, CLI, target/Kconfig, `hw/*`, `esp32c6/*`,
`main/math/*` or another test.

## Implementation

- `altitudeHold_t` keeps a target altitude, a Q16.16 climb command and a home
  altitude. The documented three fields are first; the loop state is appended
  after them.
- `altitudeInit` starts the loop with a target, or with
  `ALT_HOLD_TARGET_UNSET` to capture the first valid altitude (section 5,
  "target not set"). `altitudeSetHome` sets the home reference and resets the
  filter and integrator.
- Pressure is converted to a height with the linear near-sea-level slope
  `8.324 cm/Pa` around `101325 Pa`. This is integer-only and adequate for the
  relative, short-range hold; it is not a full ISA model. Altitude is relative
  to the captured home value, positive up.
- Barometer samples older than 2 s, `NULL` samples, and zero pressure are all
  treated as "no barometer": `climbCmd = 0`, the integrator is cleared and the
  throttle returns to the base value.
- The loop is a PI controller on altitude error with filtered
  vertical-speed damping:
  - error is clamped to +-500 m before the gain;
  - deadband is 50 cm; inside it the error is zero and the integrator bleeds;
  - climb command is clamped to +-3 m/s (300 cm/s);
  - the altitude low-pass and vertical-speed low-pass both use a 1/4 factor;
  - throttle is `base + 0.001 * climb`, clamped to 0..1 (Q16.16);
  - a changed target clears the integrator before the next output.
- All arithmetic is integer. No float or double is used.

## Integration and precedence

- `fc_main` initialises the hold with target 0 (home altitude) and calls
  `altitudeUpdate` in the 10 Hz housekeeping slot with the latest baro sample.
- When N5 produces a valid setpoint, the N5 throttle is used as the N6 base
  throttle. The N6 throttle then replaces `axis[3]` in the N5 setpoint.
- The N6 climb command is converted to a pitch target only when the N5 pitch
  is zero (`0.05 deg per cm/s`, clamped to +-15 deg). A non-zero N5 pitch is
  left untouched, so the nav FSM keeps priority and N6 does not fight it.
- The resulting setpoint goes to the control service through
  `controlSetNavSetpoint`; NAV runs the same angle/rate path as STAB. The
  component itself never writes PWM and never changes attitude.
- With no barometer, the N6 throttle equals the N5 base throttle, so the
  manual/cruise throttle is held instead of being driven by the failed loop.

## Build and test evidence

Host tests:

```text
$ cmake -S test -B test/build
$ cmake --build test/build -j
...
[100%] Built target test_sensor_bus

$ ctest --test-dir test/build --output-on-failure
...
31/32 Test #31: test_nav ........................   Passed    0.00 sec
32/32 Test #32: test_alt_hold ....................   Passed    0.00 sec

100% tests passed, 0 tests failed out of 32
```

The task note said "31 tests"; that was the count before this component. The
new executable makes 32, all passing.

`test_alt_hold` output:

```text
test_init_captures_target:PASS
test_target_captured_when_unset:PASS
test_climb_and_descend_signs:PASS
test_deadband_holds_altitude:PASS
test_climb_clamped:PASS
test_throttle_clamped:PASS
test_baro_invalid_disables:PASS
test_baro_timeout_disables:PASS
test_target_change_resets_integrator:PASS
test_steady_state_altitude_error:PASS

-----------------------
10 Tests 0 Failures 0 Ignored
OK
```

FC build:

```text
$ source tools/reference/esp-idf/export.sh
$ idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_gy87 build
...
[3/9] Building C object esp-idf/main/CMakeFiles/__idf_main.dir/fc_main.c.obj
[4/9] Building C object esp-idf/main/CMakeFiles/__idf_main.dir/nav/alt_hold.c.obj
[5/9] Linking C static library esp-idf/main/libmain.a
[7/9] Linking CXX executable sensor_converter.elf
[8/9] Generating binary image from built executable
Successfully created esp32c6 image.
sensor_converter.bin binary size 0x4dcf0 bytes. Smallest app partition is
0x100000 bytes. 0xb2310 bytes (70%) free.

Project build complete.
```

Exit code 0; no warnings for `alt_hold.c` or `fc_main.c`.

## Deviations and limits

- The component document uses millimetres and m/s; this session's task
  requires centimetres and cm/s. The implementation follows the task units and
  keeps the documented clamps expressed in those units (+-500 m error,
  +-3 m/s climb).
- The task names the files `main/nav/alt_hold.*`; the older interface index
  names `main/nav/altitude.*`. The task name is used, with the documented
  function names (`altitudeInit`, `altitudeSetHome`, `altitudeUpdate`).
- No SIL altitude trace was produced: this session has no SIL harness or
  recorded flight input. Section 7's host cases are covered; the +-5 m SIL
  acceptance and bench barometer dropout remain open.
- The 16 B RAM line in section 6 covers the three normative fields (12 B).
  The appended filter, integrator and health state make the actual instance
  larger; no allocation is used.
- No hardware verification was performed.
