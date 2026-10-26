# N4 / N4

Input revision: `docs/fc/components/n4-waypoint.md` (draft, read 2026-10-23),
`main/nav/position.h` (N3 `position_t`), and
`docs/fc/02-coordinate-and-units.md` (navigation frame: north/east centimetres,
centidegree bearings clockwise from north, centimetre distances).

Produced:

- `main/nav/waypoint.h` (new)
- `main/nav/waypoint.c` (new)
- `test/spec/test_waypoint.c` (new, 15 tests)
- `test/CMakeLists.txt` (`test_waypoint`)
- `main/CMakeLists.txt` (`nav/waypoint.c` in SRCS)
- `docs/fc/evidence/N4/N4-record.md`

No change to `main/nav/position.*`, the nav FSM, altitude hold, control,
drivers, config, protocol, CLI, target/Kconfig, `hw/*`, `esp32c6/*`,
`main/math/*` or another test.

## Implementation

- Math: `waypointBearingCdeg`, `waypointDistanceCm`, `waypointCrossTrackCm`,
  `waypointReached` with the section 3 signatures. Bearing uses
  `radAtan2(east, north)` after scaling both components to Q15, then normalises
  to 0..35999 centidegrees. Distance uses integer square root of a saturating
  `int64` squared distance and saturates at `INT32_MAX`. Cross-track is
  `(legNorth * offEast - legEast * offNorth) / legLength`, right positive;
  a zero-length leg returns the distance to the start point.
- List: static capacity `NAV_MAX_WAYPOINTS` (16), no allocation.
  `waypointLoad` replaces the list, resets the active index to 0 and clears
  hold; counts above 16 or a NULL list with a non-zero count are rejected
  without touching the previous list. `waypointClear` resets list, index and
  hold.
- Activation: `waypointActivate` accepts an existing index and clears hold;
  out-of-range indices are rejected.
- Advance: `waypointAdvance` uses `waypointReached` with the metre radius. It
  increments the active index before the last waypoint; at the last waypoint
  it keeps the index and latches `waypointHolding`, which is the documented
  loiter/stop policy. There is no wrap to waypoint 0.
- Invalid (`NULL` or `valid == false`) positions make bearing and distance
  return 0 and `waypointReached` false, per section 5.
- Integers only; the build compiles with `-Wall -Werror=all` on ESP32-C6.

## Build and test evidence

Host tests:

```
$ cmake -S test -B test/build
$ cmake --build test/build -j
...
[100%] Built target test_waypoint

$ ctest --test-dir test/build --output-on-failure
...
28/30 Test #28: test_position ....................   Passed    0.00 sec
29/30 Test #29: test_waypoint ....................   Passed    0.00 sec
30/30 Test #30: test_ubx_cfg .....................   Passed    0.00 sec

100% tests passed, 0 tests failed out of 30
```

`test_waypoint`: 15 tests, 0 failures.

```
test_load_and_clear_list:PASS
test_activation_selects_waypoint:PASS
test_arrival_radius_boundary:PASS
test_advance_order:PASS
test_last_waypoint_holds_only_after_arrival:PASS
test_bearing_cardinal_directions:PASS
test_bearing_is_normalised:PASS
test_distance_one_kilometre_and_diagonal:PASS
test_cross_track_sign_and_zero_length_leg:PASS
test_identical_waypoint:PASS
test_capacity_overflow_rejected:PASS
test_empty_list_has_no_active_waypoint:PASS
test_invalid_position_is_rejected:PASS
test_active_distance_and_bearing:PASS
test_clear_resets_active_and_hold:PASS
15 Tests 0 Failures 0 Ignored
OK
```

FC build:

```
$ . $IDF_PATH/export.sh
$ idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_gy87 build
...
[3/8] Building C object esp-idf/main/CMakeFiles/__idf_main.dir/nav/waypoint.c.obj
[4/8] Linking C static library esp-idf/main/libmain.a
[6/8] Linking CXX executable sensor_converter.elf
sensor_converter.bin binary size 0x4c490 bytes. Smallest app partition is
0x100000 bytes. 0xb3b70 bytes (70%) free.
Project build complete.
exit 0
```

## Deviations

1. **Local-frame waypoint representation.** Section 3 names the waypoint
   fields `latE7`/`lonE7` and describes E7 geodetic storage, but the section 3
   math signatures accept `position_t` (local centimetres) and N3 exposes no
   geodetic-origin accessor. Converting E7 to the local frame inside N4 would
   require modifying N3. Therefore the local-frame math consumes `latE7` as
   north centimetres and `lonE7` as east centimetres; the field names and
   structure layout are unchanged. A mission-upload layer must convert E7
   once before loading the list. This is the only way to keep N3 untouched and
   still implement the required list and math in one session.
2. **Active-waypoint conversion.** Section 4 says the active waypoint is
   converted once on activation. With deviation 1 there is no geodetic
   conversion to perform; loading and activation copy local-frame values.
3. **Hold/loiter.** Section 7 and the navigation scheme state that the last
   waypoint switches to loiter. `waypointHolding` is latched when the last
   waypoint is reached; repeated advance calls keep the last index.
4. **Added list API.** Sections 3/4/5 document only the four math functions.
   The fixed-capacity list, load/clear, active index, advance and hold API are
   task requirements and are added in the same header without changing the
   four documented signatures.
5. **RAM.** Static list is 16 x 12 B plus index/count/hold flags; no
   allocation after init.

## Next

Component complete. Open questions: waypoint E7-to-local conversion and
waypoint range validation remain with the document owner; the list currently
accepts any int32 coordinate pair.
