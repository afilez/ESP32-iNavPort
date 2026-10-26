# N3 / N3-record

Input revision: `docs/fc/components/n3-position.md` (draft, read 2026-10-23),
`main/nav/nmea.h` (N1 `gnssFix_t` and `NMEA_FIX_TIMEOUT_MS`),
`docs/fc/02-coordinate-and-units.md` sections 4 and 5, and
`docs/fc/v5-navigation.md` section 3.3 for the same public signature.

Produced:

- `main/nav/position.h` (new)
- `main/nav/position.c` (new)
- `test/spec/test_position.c` (new, 13 tests)
- `test/CMakeLists.txt` (`test_position`)
- `main/CMakeLists.txt` (`nav/position.c` in SRCS)
- `main/fc_main.c` (`positionInit(NULL)`, 10 Hz `gnssGetFix()` ->
  `positionUpdate()`)
- `docs/fc/evidence/N3/N3-record.md`

No change to NMEA/UBX/transport, the nav FSM, waypoints, control, drivers,
config, protocol, CLI, target/Kconfig, `hw/*`, `esp32c6/*`, `main/math/*` or
another test.

## Implementation

- The first valid fix after boot, or an explicit `positionInit(origin)` /
  `positionSetOrigin(origin)`, is captured as the origin (home). The local
  position is reset to the origin.
- Latitude/longitude differences are projected with an integer
  equirectangular model: mean Earth radius 6371000 m, one rounding per
  conversion. `northCm` uses `deltaLatE7 * 1111949266 / 1000000000`; east
  multiplies that constant by a Q15 cosine of the origin latitude.
  All intermediates are `int64`; the result saturates to `int32`.
- `vNorth`/`vEast` come from the position delta divided by the fix timestamp
  delta in Q16.16 m/s, then a one-pole low pass with alpha 1/4. The first
  sample, or a zero/out-of-window dt, uses GNSS `speedCms` and `courseCdeg`.
- `altMm` is relative to the origin, positive up. `vDown` is
  `-(deltaAltMm * 65536) / dtMs`, Q16.16 m/s, NED down.
- `groundSpeedCms` and `headingCdeg` are the GNSS speed and normalized course.
- `fixAgeMs` is `platformMillis() - fix->timestampMs`; a fix older than
  `NMEA_FIX_TIMEOUT_MS` (2000 ms) is stale and sets `valid = false` without
  moving the last position.
- A step larger than 100 m (10000 cm) is rejected as a glitch: the position
  and velocities are unchanged and `glitchCount` increments.
- `positionDistanceSqCm()` uses `int64` with saturating squares and returns
  `INT64_MAX` for extreme positions.

## Build and test evidence

Host tests:

```
$ cmake -S test -B test/build
$ cmake --build test/build -j
[100%] Built target test_position

$ cd test/build && ctest --output-on-failure
...
28/29 Test #28: test_position ....................   Passed    0.00 sec
29/29 Test #29: test_ubx_cfg .....................   Passed    0.00 sec

100% tests passed, 0 tests failed out of 29
```

`test_position`: 13 tests, 0 failures.

```
test_known_coordinates_centimetres:PASS
test_home_captured_once_and_origin_stays:PASS
test_distance_quadrants_and_signs:PASS
test_one_km_track_reconstruction:PASS
test_distance_squared_reference:PASS
test_altitude_delta_and_vertical_speed:PASS
test_velocity_from_position_delta:PASS
test_gnss_fallback_velocity_and_heading:PASS
test_stale_fix_keeps_position:PASS
test_no_fix_keeps_position:PASS
test_glitch_rejected:PASS
test_out_of_range_fix_rejected:PASS
test_extreme_coordinates_no_overflow:PASS
13 Tests 0 Failures 0 Ignored
OK
```

FC build:

```
$ . $IDF_PATH/export.sh
$ idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_gy87 build
...
[4/9] Building C object esp-idf/main/CMakeFiles/__idf_main.dir/nav/position.c.obj
[5/9] Linking C static library esp-idf/main/libmain.a
[7/9] Linking CXX executable sensor_converter.elf
sensor_converter.bin binary size 0x4c490 bytes. Smallest app partition is
0x100000 bytes. 0xb3b70 bytes (70%) free.
Project build complete.
exit 0
```

## Deviations

1. **Appended state.** Section 3 defines six fields. This task also requires
   altitude, vertical speed, GNSS ground speed/heading, fix age, the origin
   flag and the glitch counter. They are appended after `valid`, so the
   normative layout and all five signatures are unchanged.
2. **Earth radius.** The N3 document names no radius. The mean radius
   6371000 m is used for the integer equirectangular projection.
3. **Staleness source.** `positionUpdate()` takes no `now` argument, so the
   age uses `platformMillis()` and the freshness window is
   `NMEA_FIX_TIMEOUT_MS` from N1 (2000 ms).
4. **Glitch boundary.** "More than 100 m" is implemented as `> 10000 cm`;
   exactly 100 m is accepted.
5. **First sample after an explicit origin.** With `positionInit(origin)` no
   previous fix exists, so the first update is accepted even if it is far
   from the origin (the projection still saturates safely). Subsequent
   updates apply the glitch check.
6. **Origin reset.** `positionSetOrigin()` resets the local position,
   velocities and validity to the new home frame. The prior origin and
   glitch counter are discarded.
7. **RAM.** The normative state was budgeted at 32 B; the appended task
   state makes `position_t` larger. State remains static, no allocation.

## Not done

- No waypoint navigation, altitude hold, nav FSM or SIL track plot.
- No hardware execution for N3.

## Next

Component complete. Open questions: none for the documented behaviour; the
mean-radius choice is recorded above for the document owner.
