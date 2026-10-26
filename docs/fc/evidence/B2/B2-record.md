# B2 / 1

Input revision: `docs/fc/components/b2-test-registration.md` (status: draft)
Produced:
- `test/CMakeLists.txt`: `enable_testing()` moved to the top; the unused
  `file(GLOB TEST_SOURCES ...)` removed; the six previously unregistered host
  binaries now have `add_test()`.
- `tools/check_fixed.sh`: the float/double scan strips C comments before
  matching, because the headers in `main/nav` mention the prohibition in
  comments and the raw grep reported a false positive.
- `tools/verify.sh`: rewritten as the single gate; every step is recorded and
  the trap prints a PASS/FAIL summary; the FC_GY87 IDF build is added.
- `docs/fc/evidence/B2/B2-record.md` (this file).

## Registration

`enable_testing()` is called once, before any target. Every host test target
has exactly one `add_test` whose name equals the target name; there are no
duplicates and no orphan host targets.

Legacy binaries added in this session:

| Target | add_test | `TEST_MODE` | Extra definitions |
|---|---|---|---|
| `sensor_converter_tests` | yes | no | — |
| `ibus_master_tests` | yes | yes | — |
| `ibus_slave_tests` | yes | yes | — |
| `ibus_esc_tests` | yes | yes | — |
| `rc_source_ibus_tests` | yes | no | `CONFIG_TARGET_ESP32C6_LP_MSP_IBUS2_PWM=1` |
| `ibus_dual_endpoint_tests` | yes | no | `CONFIG_TARGET_ESP32C6_LP_MSP_IBUS2_PWM=1` |

`test_hal_pwm`, `test_rc_output`, `test_control`, `test_failsafe`,
`test_gnss_uart`, `test_nmea`, `test_position`, `test_waypoint`,
`test_ubx_cfg`, `test_nav`, `test_alt_hold` and `test_float_ref` keep their
existing target-instance definitions; nothing was added where it is not
required.

SIL targets `sil_runner` and `sil_self_test` remain outside `ctest` on purpose,
matching `docs/fc/evidence/T3/T3-record.md` ("None is registered with
`add_test`, so the default ctest suite is unchanged"). `sil_core` is a library
and needs no registration. `tools/sil_run.sh` stays the SIL entry point.

## ctest

```text
Test project /home/felix/Downloads/sensor_converter/test/build
  Test  #1: sensor_converter_tests
  Test  #2: ibus_master_tests
  Test  #3: ibus_slave_tests
  Test  #4: ibus_esc_tests
  Test  #5: rc_source_ibus_tests
  Test  #6: ibus_dual_endpoint_tests
  Test  #7: test_units
  Test  #8: test_scheduler
  Test  #9: test_fake_clock
  Test #10: test_fixed_primitives
  Test #11: test_fixed_transcendental
  Test #12: test_fixed_composition
  Test #13: test_attitude_math
  Test #14: test_fc_log
  Test #15: test_param_defaults
  Test #16: test_mpu6050
  Test #17: test_bmp180
  Test #18: test_mag
  Test #19: test_mag_cal
  Test #20: test_sensor_bus
  Test #21: test_msp_fc
  Test #22: test_console
  Test #23: test_param
  Test #24: test_quat
  Test #25: test_mahony
  Test #26: test_attitude
  Test #27: test_pid
  Test #28: test_mixer
  Test #29: test_storage
  Test #30: test_hal_pwm
  Test #31: test_rc_output
  Test #32: test_fc_bridge
  Test #33: test_crsf_telem
  Test #34: test_failsafe
  Test #35: test_control
  Test #36: test_gnss_uart
  Test #37: test_nmea
  Test #38: test_position
  Test #39: test_waypoint
  Test #40: test_ubx_cfg
  Test #41: test_nav
  Test #42: test_alt_hold
  Test #43: test_float_ref

Total Tests: 43
```

Full run: `100% tests passed, 0 tests failed out of 43`.

## Gate

`tools/verify.sh` runs, in order: host build and ctest, `check_fixed`,
`check_plan`, FC_GY87 IDF build (`-B build_fc -D SDKCONFIG=sdkconfig.fc_gy87`),
default IDF build. Each step appends to a summary printed by an `EXIT` trap, so
a failure shows the failing step as `FAIL` and the script exits non-zero. There
is no `|| true` and no optional step. Build output is kept in a temporary log
and only its tail is printed on failure.

```text
$ ./tools/verify.sh; echo exit=$?
...
100% tests passed, 0 tests failed out of 43

== check_fixed ==
check_fixed: OK

== check_plan ==
SUMMARY components=39 checkpoints=39 sessions=39 gaps=0

== IDF build (FC_GY87) ==

== IDF build (default) ==

== verify summary ==
PASS host ctest
PASS check_fixed
PASS check_plan
PASS IDF build (FC_GY87)
PASS IDF build (default)
verify: PASS
exit=0
```

Fail-fast was checked with a copy of the script whose first command is `false`:
exit code 1 and `FAIL host ctest` / `verify: FAIL (exit 1)` in the summary.

## Deviations

1. The check for `float`/`double` now strips comments. It previously failed on
   `main/nav/alt_hold.h`, `main/nav/nav.h` and `main/nav/waypoint.h`, which
   only state "no float or double is used" in comments. No production code was
   changed. A real `float` in code still fails the scan.
2. `test/CMakeLists.txt` no longer declares the unused `TEST_SOURCES` glob;
   the component document requires explicit source lists, and the variable was
   never referenced.
3. `check_plan` writes `docs/fc/PLAN-STATUS.md` on every run by design.

## Evidence gaps

- The IDF steps are incremental on the existing `build/` and `build_fc/` trees;
  the gate confirms they succeed, it does not clean-rebuild them.
- SIL scenarios are not part of this gate; `tools/sil_run.sh` remains separate
  as recorded by T3.
