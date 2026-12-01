# OSD renderer gap — what the port actually draws

Updated: 2026-11-19 (original record 2026-11-04)
Reference: `/home/felix/Downloads/inav` (iNav 8.0.0)
Target: `FC_C6_GY87`

## 2026-12-01 update (supersedes the counts below)

Every element with a live data source in this firmware now renders a computed
value. `renderItem()` handles 103 of the 167 element slots; the other 64 have
no backing in this build and stay blank exactly as iNav leaves them when the
owning feature is disabled. Battery trio, unit selection, attitude, heading,
GPS lat/lon/sats/speed/hdop, RTC_TIME (GPS time; this board has no RTC chip),
IMU/baro temperature, flight time, energy (Wh), efficiency (mAh/km, Wh/km),
trip distance, odometer, GPS/air/3-D max speed, G/FORCE axes, home
direction/heading error, CRSF link quality, TPA, board alignment, sag-comp
voltage, operator profile, mission index, cross-track, glideslope, plus code
and the remaining RTH/glide estimates are computed from `gnssFix_t`,
`position_t`, `waypoint_t`, the battery, attitude and control-rate data.

Still blank, by category (no data source in this build):
- external hardware: `ADSB_INFO/WARNING`, `RADAR`, `RANGEFINDER`,
  `ESC_RPM/TEMPERATURE`, `TEMP_SENSOR_0..7`, `VTX_CHANNEL/POWER`,
  `RX_BAND/MODE/POWER_DOWNLINK`, `LQ_DOWNLINK`, `BLACKBOX`,
  `FORMATION_FLIGHT`.
- configuration/subsystem absent: `GVAR_0..3`, `PLIMIT_*`,
  `CUSTOM_ELEMENT_1..8`, `SWITCH_INDICATOR_0..3`, `MULTI_FUNCTION`,
  `PAN_SERVO_CENTRED`, `PILOT_LOGO`, `PILOT_NAME`, `CRAFT_NAME`, `DEBUG`.
- nav PID internals not exposed: `FW_ALT/FW_POS_PID_OUTPUTS`, `MC_*_OUTPUTS`,
  `NAV_FW_ALT_CONTROL_RESPONSE`, `NAV_FW_CONTROL_SMOOTHNESS`,
  `NAV_WP_MULTI_MISSION_INDEX`, `FW_MIN_THROTTLE_DOWN_PITCH_ANGLE`,
  `COURSE_HOLD_*`.
- map canvas: `MAP_NORTH/REFERENCE/SCALE/TAKEOFF` need iNav `osdDrawMap()`;
  the position data exists but the map draw routine is not ported.

Verification: `test/spec/test_osd.c` (50 tests) asserts the computed values,
including the Open Location Code against the reference example
(47.365590, 8.524997 -> 8FVC9G8F+6X). The sections below are the historical
2026-11-19 record.

## Conclusion

The OSD **element table** is a faithful copy of iNav 8.0.0: 160 enum entries,
zero index differences. The **renderer** is not: `renderItem()` in
`main/osd/osd.c` currently has 29 `OSD_*` cases against the 167-entry
`OSD_ITEM_COUNT` table (the 2026-11-04 record had 14 of 159; the table and
renderer have grown). The remaining elements can be placed in a layout, are
transmitted to the Configurator, and are streamed to the X-Plane HIL through
the MSP_SIMULATOR reply (`writeSimulatorOsd()`, `msp_fc.c:3266`, 400-byte OSD
segment). They then stay blank forever because no case exists. For some of them a data source already exists but is never read;
for others no accessor exists at all.

This is a port-coverage gap, not a protocol mismatch. Layout editing is
therefore capable of producing an OSD that looks almost empty.

## Coverage

| Metric | Value |
|---|---|
| Elements declared | 167 (`OSD_ITEM_COUNT`) |
| Elements rendered | **29** (`case OSD_*` in `renderItem`) |
| Elements never rendered | **138 (82.6 %)** |

Rendered: `RSSI_VALUE`, `MAIN_BATT_VOLTAGE`, `CROSSHAIRS`, `ARTIFICIAL_HORIZON`,
`THROTTLE_POS`, `CURRENT_DRAW`, `MAH_DRAWN`, `ONTIME_FLYTIME`, `FLYMODE`,
`ATTITUDE_ROLL`, `ATTITUDE_PITCH`, `HEADING`, `AIR_SPEED`, `ALTITUDE`.

## Missing, grouped

| Area | Count | Representative elements |
|---|---|---|
| misc / custom | 84 | `OSD_ADSB_WARNING`, `OSD_BLACKBOX`, `OSD_FORMATION_FLIGHT`, `CUSTOM_ELEMENT_*`, ESC and temperature blocks |
| GPS / navigation | 20 | `OSD_GPS_SPEED`, `OSD_GPS_SATS`, `OSD_GPS_LON`, `OSD_GPS_LAT`, `OSD_HOME_DIR`, `OSD_HOME_DIST`, `OSD_MAP_*`, `OSD_RADAR`, `OSD_WIND_*`, `OSD_COURSE_HOLD_*`, `OSD_REMAINING_*` |
| PID | 13 | `OSD_ROLL/PITCH/YAW/LEVEL_PIDS`, `OSD_POS_XY/Z_PIDS`, `OSD_VEL_XY/Z_PIDS`, and the `*_PID_OUTPUTS` fixed-wing / multicopter labels |
| battery / power | 10 | `OSD_MAIN_BATT_CELL_VOLTAGE`, `OSD_SAG_COMPENSATED_MAIN_BATT_VOLTAGE`, `OSD_POWER`, `OSD_WH_DRAWN`, `OSD_BATTERY_REMAINING_*`, `OSD_EFFICIENCY_*` |
| time | 6 | `OSD_ONTIME`, `OSD_FLYTIME`, `OSD_RTC_TIME` |
| attitude | 5 | `OSD_HORIZON_SIDEBARS`, `OSD_VARIO`, `OSD_VARIO_NUM`, `OSD_HEADING_GRAPH`, `OSD_HEADING_P` |
| craft / status | 5 | `OSD_CRAFT_NAME`, `OSD_VTX_CHANNEL`, `OSD_VTX_POWER`, `OSD_SCALED_THROTTLE_POS`, `OSD_THROTTLE_EXPO` |
| messages / warnings | 2 | `OSD_MESSAGES`, `OSD_ADSB_WARNING` |

## Why the obvious ones are still blank

| Element | Blocker |
|---|---|
| `OSD_ROLL_PIDS`, `OSD_PITCH_PIDS`, `OSD_YAW_PIDS` | `renderItem()` has no case. `controlGetPidBank()` is defined in `main/control/control.c:579` and declared in `control.h:135`, but has no caller anywhere in the tree, so nothing feeds it into the OSD. |
| `OSD_MESSAGES` | No message queue exists; there is no producer to render. |
| `OSD_GPS_*`, `OSD_HOME_*` | `gnssGetFix()` returns `gnssFix_t` with `latE7`/`lonE7`/`satellites` (`nmea.h:29-35`) and is already used by `fc_main`, MSP and CRSF telemetry; `position_t` adds local north/east, ground speed, course and altitude. The OSD renderer calls neither. |
| `OSD_CRAFT_NAME`, `OSD_VTX_CHANNEL` | No storage exists: `handleSetName()` validates and ACKs without persisting (`msp_fc.c:1515-1528`), and the firmware has no VTX configuration. |

## Reproduction

```bash
# Elements rendered by renderItem()
grep -oE 'case OSD_[A-Z0-9_]+' main/osd/osd.c | sort -u | wc -l   # 29

# Elements declared, minus the sentinel
python3 - <<'PY'
import re
src = open('main/osd/osd.h').read()
body = re.search(r'typedef enum \{(.*?)\}\s*osdItem_e;', src, re.S).group(1)
names = re.findall(r'^\s*(OSD_[A-Z0-9_]+)\s*(?:=[^,]*)?,', body, re.M)
print(len([n for n in names if n != 'OSD_ITEM_COUNT']))   # 167
PY

# Enumeration comparison against iNav 8.0.0 (expect: local 167; the iNav
# parser below is historical and needs revalidation before quoting a count)
python3 - <<'PY'
import re
def items(path, enum):
    src = open(path).read()
    body = re.search(r'typedef enum \{(.*?)\}\s*' + enum + r';', src, re.S).group(1)
    names = re.findall(r'^\s*(OSD_[A-Z0-9_]+)\s*(?:=[^,]*)?,', body, re.M)
    return [n for n in names if n != 'OSD_ITEM_COUNT']
a = items('main/osd/osd.h', 'osdItem_e')
b = items('/home/felix/Downloads/inav/src/main/io/osd.h', 'osd_items_e')
print('local', len(a), 'inav8', len(b))
print('mismatches', sum(x != y for x, y in zip(a, b)))
PY
```

## Related protocol gaps

The same porting pattern appears on the MSP side; `docs/fc/msp-conformance.md`
records the missing command handlers (D2 rate dynamics, D3 servo config, D5
output mapping extension, D6 timer output mode, D11 ADSB list, D12 debug).
The OSD gap is the visual counterpart: the surface is announced, the behaviour
behind it is not implemented.
