# N5 / N5

Input revision: `docs/fc/components/n5-nav-fsm.md` (draft, read 2026-10-23),
`main/nav/position.h` (N3), `main/nav/waypoint.h` (N4),
`main/control/setpoint.h`, `main/control/control.h`, `main/rc/rc_output.h`.

Produced:

- `main/nav/nav.h` (new)
- `main/nav/nav.c` (new)
- `test/spec/test_nav.c` (new, 13 tests)
- `test/CMakeLists.txt` (`test_nav`)
- `main/CMakeLists.txt` (`nav/nav.c` in SRCS)
- `main/fc_main.c` (10 Hz nav step, RC mode switch, NAV setpoint dispatch)
- `docs/fc/evidence/N5/N5-record.md`

No change to `main/nav/position.*`, `main/nav/waypoint.*`, the control
service, PID, mixer, output, attitude, drivers, config, protocol, CLI,
target/Kconfig, `hw/*`, `esp32c6/*`, `main/math/*` or another test.

## Implementation

- States are the document's set: `NAV_MANUAL`, `NAV_WP`, `NAV_RTH`,
  `NAV_LOITER`. `navInit` resets the FSM and the N4 list.
- `navSetMode(NAV_WP)` is rejected with an empty list; the state stays
  `NAV_MANUAL` and false is returned. An out-of-range enum is rejected.
  RTH and LOITER are accepted without a mission.
- `navUpdate` forwards the fix to N3 and reads the local position from
  `positionGet`. A fix older than 1 s (or N3-invalid) produces an invalid
  setpoint. A valid fix with an invalid attitude also produces an invalid
  setpoint while holding the state.
- Waypoints: arrival radius 15 m. The leg origin is home for waypoint 0 and
  the previous target after an advance. The last waypoint latches the N4 hold
  flag and switches to LOITER. RTH targets the local origin (home), with the
  same 15 m arrival radius, then switches to LOITER.
- GNSS loss > 1 s moves WP to RTH; after the 30 s loiter timeout RTH becomes
  LOITER. The output stays invalid during the loss and becomes valid again
  after reacquisition in the current state.
- Heading: desired bearing plus a cross-track correction (right of leg is
  positive, corrected by subtracting). At or above 3 m/s the current heading
  is the GNSS course; below it the attitude yaw is used. Heading error wraps
  to +-180 deg.
- Output: roll angle is 0.5 deg per deg of heading error clamped to +-30 deg;
  yaw rate is 0.5 dps per deg of error clamped to +-45 dps; pitch is 0;
  throttle is the fixed cruise Q15 value 0.5 in `axis[3]`. All arithmetic is
  integer and no NaN-like state is produced.
- LOITER circles the last waypoint (WP) or home (RTH) at 50 m; outside the
  radius it turns inward, inside it turns outward, and beyond radius + 20 m it
  heads directly to the centre.

## Integration

- `fc_main` runs `navInit` at boot. The 10 Hz housekeeping slot calls
  `navUpdate` with the latest fix, attitude and barometer sample, and stores
  the resulting setpoint.
- RC channel 7 (1-based) selects the flight mode:
  `< 1300 us` MANUAL, `1300..1700 us` STAB, `> 1700 us` NAV. With no mission
  loaded, NAV selects RTH; with waypoints loaded it selects WP.
- NAV stays inactive without a valid N5 setpoint: the control slot leaves the
  control service in MANUAL instead of dispatching a stale NAV command.
- With a valid setpoint, the control slot latches the O4 verdict and calls
  `rcOutputProcess(rc, &navSetpoint, OUTPUT_MODE_NAV)`. MANUAL/STAB still run
  through `controlProcess`.
- `positionUpdate` moved from the old housekeeping call into `navUpdate` so a
  fix is consumed once per 10 Hz step.

## Build and test evidence

```
$ cmake -S test -B test/build
$ cmake --build test/build -j
[100%] Built target test_nav

$ ctest --test-dir test/build --output-on-failure
...
30/31 Test #30: test_ubx_cfg ....................   Passed    0.00 sec
31/31 Test #31: test_nav ........................   Passed    0.00 sec

100% tests passed, 0 tests failed out of 31
```

`test_nav`: 13 tests, 0 failures.

```
test_manual_output_is_invalid:PASS
test_empty_waypoints_reject_wp:PASS
test_heading_error_sign:PASS
test_waypoint_advance:PASS
test_last_waypoint_switches_to_loiter:PASS
test_cross_track_sign:PASS
test_turn_limit_and_throttle_clamp:PASS
test_rth_entry_and_arrival:PASS
test_invalid_fix_holds_state_and_invalidates_output:PASS
test_invalid_attitude_invalidates_output:PASS
test_gnss_loss_timeout_and_recovery:PASS
test_waypoint_load_rejects_overflow:PASS
test_mode_transitions:PASS
13 Tests 0 Failures 0 Ignored
OK
```

FC build:

```
$ source tools/reference/esp-idf/export.sh
$ idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_gy87 build
...
[3/9] Building C object esp-idf/main/CMakeFiles/__idf_main.dir/fc_main.c.obj
[4/9] Building C object esp-idf/main/CMakeFiles/__idf_main.dir/nav/nav.c.obj
[5/9] Linking C static library esp-idf/main/libmain.a
[7/9] Linking CXX executable sensor_converter.elf
sensor_converter.bin binary size 0x4d4f0 bytes. Smallest app partition is
0x100000 bytes. 0xb2b10 bytes (70%) free.
Project build complete.
```

Exit code 0; no warnings for `nav.c` or `fc_main.c`.

## Deviations

1. **Control-service handoff.** The task forbids modifying the control
   service, and `controlProcess` has no NAV setpoint input. The 100 Hz control
   slot therefore dispatches the N5 setpoint directly to O3 with
   `OUTPUT_MODE_NAV`; O4 failsafe is latched explicitly in the same slot.
   MANUAL and STAB still go through `controlProcess`. A future O5 change can
   replace this by adding a NAV setpoint argument without changing N5.
2. **Altitude hook.** N6 is not present in the tree and reading its component
   document was outside this task's whitelist. N5 therefore leaves the climb
   command at zero and uses a fixed cruise throttle; it does not implement
   altitude hold.
3. **Home definition.** RTH targets local north/east = 0, which is the origin
   captured by N3. No separate home accessor exists in N3.
4. **`navLoadWaypoints(NULL, 0)`.** Section 7 requires false even for a zero
   count, while N4 `waypointLoad(NULL, 0)` returns true. N5 rejects NULL
   before calling N4.
5. **Throttle field.** The setpoint type stores throttle in `axis[3]` (Q15),
   as `setpoint.h` states; the section 3.1 table names a Q16.16 `throttle`
   field that the frozen header does not contain.
6. **Mode switch.** The document leaves the mode channel open. Channel 7 is
   used because the FC target already consumes channels 1-6 for five PWM
   outputs and ARM; the thresholds are documented above and in `fc_main.c`.
7. **Fix-to-position ownership.** `navUpdate` feeds N3 rather than requiring a
   separate `position_t` argument, because the section 3 signature supplies
   the GNSS fix only.

## Next

N5 complete for this generation. Bench/SIL work still required: four-waypoint
mission cross-track < 10 m, RTH < 15 m, real receiver mode-switch positions,
and the actual GNSS loss timeout on hardware.

## Resolution: control-service handoff

The earlier direct `OUTPUT_MODE_NAV` dispatch in `fc_main.c` is removed.

New control API (documented in `main/control/control.h`):

```c
#define CONTROL_NAV_TIMEOUT_MS 250U
void controlSetNavSetpoint(const controlSetpoint_t *setpoint);
```

- The 10 Hz housekeeping slot calls `controlSetNavSetpoint(&s_navSetpoint)`
  after every `navUpdate`. `NULL` or `setpoint->valid == false` marks the
  handoff invalid. A refresh resets the age.
- `controlProcess` increments the nav age by its `dtUs`. A setpoint older than
  `CONTROL_NAV_TIMEOUT_MS` is stale.
- NAV mode now uses `rollDeg`/`pitchDeg` as desired angles, `yawRateDps` as a
  desired rate and `axis[3]` as throttle. It runs the same angle-P plus rate
  PID helper as STAB and calls `rcOutputProcess` with the resulting setpoint.
- Stale or invalid NAV setpoints fall back to MANUAL (RC sticks drive O3),
  never to a fixed throttle. MANUAL/STAB behaviour is unchanged.
- `fc_main.c` no longer calls `rcOutputSetFailsafeRequest` or
  `rcOutputProcess` directly; the control service owns both paths and the
  failsafe verdict still overrides NAV.

Test/build evidence for this resolution:

```text
$ ctest --test-dir test/build --output-on-failure
31/31 Test #31: test_nav ........................   Passed    0.00 sec
100% tests passed, 0 tests failed out of 31

test_control: 15 Tests 0 Failures 0 Ignored
test_nav:     13 Tests 0 Failures 0 Ignored

$ idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_gy87 build
sensor_converter.bin binary size 0x4d680 bytes. Smallest app partition is
0x100000 bytes. 0xb2980 bytes (70%) free.
Project build complete.
exit 0
```

The added control tests are `test_nav_setpoint_reaches_mixer`,
`test_nav_pitch_and_throttle_affect_outputs`,
`test_stale_nav_setpoint_falls_back_to_manual`,
`test_invalid_nav_setpoint_falls_back_to_manual` and
`test_failsafe_overrides_nav`.
