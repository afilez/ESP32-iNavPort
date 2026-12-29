# OSD renderer gap — what the port actually draws

Updated: 2026-12-29 (original record 2026-11-04; 2026-12-01 count update;
historical 2026-11-19 snapshot retained below for provenance).
Reference: `tools/reference/inav` (iNav 8.0.0)
Target: `FC_C6_GY87`

## Current status

The OSD **element table** is a faithful copy of iNav 8.0.0 (167 element slots,
`OSD_ITEM_COUNT_PINNED`). The **renderer** is a local subset: every element
with a live data source in this firmware renders a computed value, while
elements whose owning hardware/subsystem is absent stay blank exactly as iNav
leaves them when a feature is disabled.

`renderItem()` in `main/osd/osd.c` currently contains **109 unique
`case OSD_*` labels** against the 167-entry `OSD_ITEM_COUNT` table; 58 slots
have no renderer case/data source in this build.

| Metric | Value (2026-12-29) |
|---|---:|
| Elements declared | 167 (`OSD_ITEM_COUNT`) |
| Unique `case OSD_*` labels in `renderItem()` | **109** |
| Elements without a renderer case in this build | **58** |

Rendered values include battery trio, unit selection, attitude/heading,
GPS lat/lon/sats/speed/hdop, RTC time from GPS (no RTC chip), IMU/baro
temperature, flight time, energy (Wh), efficiency (mAh/km, Wh/km), trip
distance, odometer, GPS/air/3-D max speed, G/FORCE axes, home
direction/heading error, CRSF link quality, TPA, board alignment, sag-comp
voltage, operator profile, mission index, cross-track, glideslope, plus code
and RTH/glide estimates, computed from `gnssFix_t`, `position_t`, `waypoint_t`,
battery, attitude and control-rate data.

Still blank by category (no data source/subsystem in this build):

- external hardware: `ADSB_INFO/WARNING`, `RADAR`, `RANGEFINDER`,
  `ESC_RPM/TEMPERATURE`, `TEMP_SENSOR_0..7`, `VTX_CHANNEL/POWER`,
  `RX_BAND/MODE/POWER_DOWNLINK`, `LQ_DOWNLINK`, `BLACKBOX`,
  `FORMATION_FLIGHT`.
- configuration/subsystem absent: `GVAR_0..3`, `PLIMIT_*`,
  `CUSTOM_ELEMENT_1..8`, `SWITCH_INDICATOR_0..3`, `MULTI_FUNCTION`,
  `PAN_SERVO_CENTRED`, `PILOT_LOGO`, `PILOT_NAME`, `CRAFT_NAME`, `DEBUG`.
- navigation/PID internals not exposed: `FW_ALT/FW_POS_PID_OUTPUTS`,
  `MC_*_OUTPUTS`, `NAV_FW_ALT_CONTROL_RESPONSE`,
  `NAV_FW_CONTROL_SMOOTHNESS`, `NAV_WP_MULTI_MISSION_INDEX`,
  `FW_MIN_THROTTLE_DOWN_PITCH_ANGLE`, `COURSE_HOLD_*`.
- map canvas: `MAP_NORTH/REFERENCE/SCALE/TAKEOFF` require iNav `osdDrawMap()`;
  position data exists, but the map draw routine is not ported.

Verification: `test/spec/test_osd.c` (50 tests) asserts computed values,
including the Open Location Code reference vector
(47.365590, 8.524997 -> 8FVC9G8F+6X).

## Reproduction

```bash
# Unique renderer case labels (expected: 109)
grep -oE 'case OSD_[A-Z0-9_]+' main/osd/osd.c | sort -u | wc -l

# Declared item count (expected: OSD_ITEM_COUNT_PINNED = 167)
grep -n 'OSD_ITEM_COUNT_PINNED\|OSD_ITEM_COUNT' main/osd/osd.h | head
python3 - <<'PY'
import re
src = open('main/osd/osd.h').read()
body = re.search(
    r'typedef enum \{(?:(?!typedef enum).)*?\bOSD_ITEM_COUNT\b',
    src, re.S).group(0)
names = re.findall(r'^\s*(OSD_[A-Z0-9_]+)\s*(?:=[^,]*)?,', body, re.M)
print(len([n for n in names if n != 'OSD_ITEM_COUNT']))  # 167
PY
```

## Historical record (superseded)

The 2026-11-19 audit recorded 29 rendered cases against a 167-entry table and
listed older gaps (for example GPS latitude/longitude, home distance, battery
cell voltage, messages, and PID fields as unrendered). Those counts and lists
were superseded by the 2026-12-01 renderer expansion and the 2026-12-29
verification above; do not use the old 29/167 figure as current. The historical
snapshot remains in `docs/fc/fix-list.md` and archived evidence only.

## Related protocol gaps

OSD layout/MSP transport is independent of renderer coverage; current MSP
conformance is owned by `docs/fc/msp-conformance.md`. The OSD gap is a
render-coverage gap, not evidence that the OSD MSP surface is missing.
