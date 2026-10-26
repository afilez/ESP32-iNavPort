# O3 / Output layer

Input revision: `docs/fc/components/o3-output-layer.md` (draft), `main/control/mixer.h`,
`main/control/setpoint.h`, `hw/hal_pwm.h`, `main/target_config.h`, `main/rc/*`,
`main/fc_main.c`, `docs/crsf_pwm_target_design.md` section 2.2.

Produced:

- `main/rc/rc_output.h` (three-argument `rcOutputProcess`, `rcOutputBuildManualSetpoint`)
- `main/rc/rc_output.c` (sanitise, ARM/rearm, failsafe, manual setpoint, mixer dispatch)
- `test/spec/test_rc_output.c` (11 tests, links the real `pwm_output`/`hal_pwm` chain
  against the H5 `mock_pwm` driver mock)
- `test/CMakeLists.txt`: new `test_rc_output` target and ctest entry; obsolete
  `rc_output_tests` target removed (it was a stale one-argument duplicate and was
  not registered with ctest)
- `main/fc_main.c`: `uartInit`, `rcSourceInit`, `rcOutputInit` at boot;
  `rcSourceProcess` + `rcOutputProcess` in the 100 Hz control slot
- `main/main.c`: call-site adaptation to the three-argument interface
- `main/CMakeLists.txt`: FC_GY87 now compiles the existing `esp32c6/lp_uart_msp.c`
  (see deviations)
- `test/spec/test_ibus_dual_endpoint.c` is not changed apart from the call site
  (see deviations): `rcOutputProcess(rcSourceGetChannels(), NULL, OUTPUT_MODE_MANUAL)`

## Behaviour implemented

- Link validity: `rc != NULL`, `rc->valid`, `lastUpdateMs` within
  `TARGET_RC_FAILSAFE_MS`, ARM/throttle/every mapped channel present and inside
  800..2200 us. Any failure holds the failsafe output.
- ARM: `armUs > TARGET_ARM_THRESHOLD_US`; boot and every failsafe entry set
  `rearmRequired`, so recovery needs the ARM channel low before it can arm again.
- Failsafe output: every channel `TARGET_PWM_FAILSAFE_US`, throttle index
  `TARGET_THROTTLE_ZERO_US`, disarm, rearm required.
- MANUAL with `ctl == NULL`: `TARGET_MANUAL_MIXER == 1` builds the RC axes and
  mixes them; otherwise passthrough reproduces the bridge mapping.
- MANUAL with `ctl != NULL`, STAB and NAV: mixer. `ctl == NULL` or invalid in
  STAB/NAV is failsafe.
- Output count is `TARGET_PWM_CHANNELS` (5 on FC_GY87, 9 elsewhere) and every
  pulse is clamped to 1000..2000 us.
- Disarmed: throttle axis is forced to zero before mixing and the mapped throttle
  output is forced to `TARGET_THROTTLE_ZERO_US`. Surfaces still follow the sticks
  (O3 section 4 gates the throttle only).
- `rc_output.c` is the only policy module calling `pwmOutputSetChannelUs`; that is
  the documented single path to `halPwmSetPulseUs`.

## Build and test evidence

```
$ cmake -S test -B test/build && cmake --build test/build -j
[100%] Built target test_rc_output

$ cd test/build && ctest --output-on-failure
...
23/23 Test #23: test_rc_output ...................   Passed    0.00 sec

100% tests passed, 0 tests failed out of 23
Total Test time (real) =   1.94 sec
```

`test_rc_output`: 11 tests, 0 failures.

```
test_no_pwm_write_before_init:PASS
test_init_failure_returns_false_and_writes_nothing:PASS
test_init_and_disarmed_outputs_failsafe_pulses:PASS
test_arming_requires_valid_channel_range_and_switch:PASS
test_stale_or_lost_link_enters_failsafe_and_requires_rearm:PASS
test_manual_setpoint_maps_sticks:PASS
test_armed_applies_mixer_and_disarmed_zeroes_throttle:PASS
test_stab_uses_mixer_and_invalid_setpoint_fails_safe:PASS
test_stab_output_is_clamped_to_pulse_range:PASS
test_manual_and_stab_equivalent_inputs_have_no_servo_jump:PASS
test_five_channel_target_binds_only_five_outputs:PASS
11 Tests 0 Failures 0 Ignored
OK
```

Existing non-ctest integration test (link/behaviour regression of the passthrough
path after the interface change):

```
$ ./ibus_dual_endpoint_tests
5 Tests 0 Failures 0 Ignored
OK
```

```
$ . $IDF_PATH/export.sh
$ idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_gy87 build
[8/8] cd .../esptool_py && ... check_sizes.py ...
sensor_converter.bin binary size 0x484d0 bytes. Smallest app partition is
0x100000 bytes. 0xb7b30 bytes (72%) free.
Project build complete.
```

Exit code 0.

## Deviations

- **Interface change touches one existing test call site.** The normative O3
  section 3 interface is three-argument. `main/main.c` and
  `test/spec/test_ibus_dual_endpoint.c` each had one old one-argument call; both
  were changed to `(rc, NULL, OUTPUT_MODE_MANUAL)`. No assertion or test behaviour
  changed, and the 5 assertions in that test still pass.
- **`main/CMakeLists.txt` change beyond the requested SRCS edit.** FC_GY87 declares
  `TARGET_LP_UART 1`, and `fcMain` now initialises UART and the CRSF source. Any
  `uart_manager.c` reference pulls `lpMspInit`, so the FC build must compile the
  existing `esp32c6/lp_uart_msp.c`; the previous explicit FC exclusion made the
  first UART reference an undefined symbol. Only the filter condition changed.
- **`rc_output_tests` target removed** from `test/CMakeLists.txt`. It was a stale
  duplicate of the new `test_rc_output` and was never registered with ctest.
- **No O4 failsafe-request hook.** O4 does not exist yet and O3 section 3 has no
  request parameter; failsafe is entered from the RC link and setpoint checks only.
- **No throttle-low arming interlock.** O3 section 4 defines arming solely as
  `armUs > TARGET_ARM_THRESHOLD_US` (plus the failsafe rearm-low rule). A
  throttle-low requirement is not in the contract and would break the existing
  IBUS2 integration test, which arms at 1300 us throttle.
- **STAB/NAV on builds without `TARGET_MANUAL_MIXER` fail safe.** Those targets do
  not link `mixer.c`, so the dispatch guards the mixer path compile-time; FC_GY87
  (`TARGET_MANUAL_MIXER 1`) uses the C1 default mixer table via
  `mixerInit(NULL, TARGET_PWM_CHANNELS)`.
- `fcMain` did not initialise UART before this change; `uartInit` is now called so
  the CRSF channel source has a live port. The RC path itself is still unverified
  on hardware.

## Next

Component complete (O3a + O3b in one session). Hardware bench work remaining:
scope capture in MANUAL and STAB, real receiver ARM/failsafe injection, and a
build for a non-FC PWM target to confirm the passthrough path on target.

Open questions: none beyond O3 section 9 (NAV gate until V5, no expo in V4).
