# N4 — Waypoint Math

Status: implemented; current contract
Layer: L1
Milestone: V5
Depends on: N3

## 1. Purpose

Compute bearing, distance, cross-track error and arrival for waypoints in the
local frame.

## 2. Responsibilities

- Bearing from current position to a waypoint.
- Distance in centimetres.
- Cross-track error relative to a leg.
- Arrival test against a radius.

## 3. Interface

`main/nav/waypoint.h`:

```c
#define NAV_MAX_WAYPOINTS 15

typedef struct {
    int32_t lat;    /* degrees x 1e7 */
    int32_t lon;    /* degrees x 1e7 */
    int32_t alt;    /* centimetres */
    int16_t p1, p2, p3;
    uint8_t action;
    uint8_t flag;
} waypoint_t;

int32_t waypointBearingCdeg(const position_t *from, const waypoint_t *to);
int32_t waypointDistanceCm(const position_t *from, const waypoint_t *to);
int32_t waypointCrossTrackCm(const position_t *pos, const waypoint_t *from,
                             const waypoint_t *to);
bool waypointReached(const position_t *pos, const waypoint_t *wp,
                     uint16_t radiusM);
bool waypointReachedCm(const position_t *pos, const waypoint_t *wp,
                       int32_t radiusCm);
bool waypointReachedPassedBy(const position_t *pos, const waypoint_t *wp,
                             int32_t radiusCm, int32_t initialBearingCdeg,
                             bool haveInitialBearing);
int32_t waypointAltitudeMm(const waypoint_t *wp);
bool waypointAdvanceNext(void);
uint32_t waypointMissionGeneration(void);
```

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `waypoint_t.latE7` | `int32` E7 degrees | -900000000 | 900000000 | 1e-7 deg | TBD: waypoint range validation is unspecified |
| `waypoint_t.lonE7` | `int32` E7 degrees | -1800000000 | 1800000000 | 1e-7 deg | TBD: waypoint range validation is unspecified |
| `waypoint_t.alt` | `int32` cm | -2147483648 | 2147483647 | 1 cm | converted to mm by `waypointAltitudeMm()`; not used by bearing/distance |
| `radiusM` | `uint16` m | 0 | 65535 | 1 m | no arithmetic; radii above 65535 m are not representable |
| `radiusCm` | `int32` cm | 0 | 2147483647 | 1 cm | used by `waypointReachedCm()` / `waypointAdvanceCm()` |
| `waypointBearingCdeg` return | `int32` centidegrees | 0 | 35999 | 0.01 deg | normalised into 0..35999 (wrap) |
| `waypointDistanceCm` return | `int32` cm | 0 | 2147483647 | 1 cm | saturates at 2147483647 cm (about 21475 km) |
| `waypointCrossTrackCm` return | `int32` cm | -2147483648 | 2147483647 | 1 cm | saturates at the int32 limits |
| squared distance (internal) | `int64` cm^2 | 0 | 9223372036854775807 | 1 cm^2 | two int32-cm squares always fit; saturates at INT64_MAX |

## 4. Behaviour

- Waypoints are stored as E7 geodetic; the active waypoint is converted to the
  local frame once when it becomes active.
- Bearing: `atan2(east, north)` in Q15, converted to centidegrees 0..35999.
- Distance: integer sqrt of int64 squared distance, in centimetres.
- Cross-track: perpendicular distance from the leg, signed right positive.
- Arrival: distance <= radius; navigation passes `nav_wp_radius` in centimetres.
  `waypointReachedPassedBy()` adds iNav's passed-by test
  (`navigation/navigation.c:2852-2875`): once the leg's initial bearing is
  known, a bearing to the waypoint that deviates by more than 100 degrees
  also counts as reached.  The fixed-wing turn-smoothing 60-degree variant
  is not ported because `nav_fw_wp_turn_smoothing` is absent.
- `waypointAdvanceNext()` moves to the next mission waypoint without a reach
  test, as iNav's `NAV_STATE_WAYPOINT_NEXT` / `nextForNonGeoStates()` do; the
  last waypoint latches the hold flag.
- `waypointMissionGeneration()` changes on init/load/clear/set so N5 can drop
  captured leg, jump and hold state when the mission is edited through the
  CLI/MSP loaders instead of `navLoadWaypoints()`.
- All math is fixed point; no float.
- The mission list itself is persisted by `nav/mission.c` through the storage
  block; this module only owns the live list and the math.

## 5. Error handling

- Empty waypoint list: callers must not call with an unset waypoint.
- Invalid position: bearing and distance return 0, `waypointReached` false.
- Zero-length leg: cross-track falls back to distance to the point.

## 6. Resource budget

| Item | Value |
|---|---|
| RAM | 15 waypoints x 20 B = 300 B plus home |
| CPU | < 0.2% at 10 Hz |

## 7. Tests

- `test_waypoint`: known geodesic pairs, cardinal directions, cross-track
  sign, arrival boundary, passed-by bearing boundary and the no-bearing case.
- 1 km north/east legs produce the expected bearing and distance within 1 m.
- Zero-length leg.
- Failure: zero-length leg (`from == to`): cross-track falls back to the
  distance to the point, no divide by zero.
- Failure: identical waypoints (position, `from` and `to` equal): bearing 0,
  distance 0, `waypointReached` true for radius 0.

## 8. Acceptance evidence

Test output and a table of reference distances.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Waypoint storage location | storage block id 58, 300-byte mission copy |
| 2 | Maximum count | 15 mission waypoints (`NAV_MAX_WAYPOINTS`) |
| 3 | Out-of-range waypoint E7: reject at load or clamp | rejected by `waypointListValid()` |
