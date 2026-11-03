# OSD renderer gap — what the port actually draws

Recorded: 2026-11-04
Reference: `/home/felix/Downloads/inav` (iNav 8.0.0)
Target: `FC_C6_GY87`

## Conclusion

The OSD **element table** is a faithful copy of iNav 8.0.0: 160 enum entries,
zero index differences. The **renderer** is not: `renderItem()` in
`main/osd/osd.c` implements 14 of the 159 elements. The remaining 145 can be
placed in a layout, are transmitted to the Configurator and to the X-Plane HIL
canvas, and then stay blank forever because no case exists and, for most of
them, no data source is wired.

This is a port-coverage gap, not a protocol mismatch. Layout editing is
therefore capable of producing an OSD that looks almost empty.

## Coverage

| Metric | Value |
|---|---|
| Elements declared | 159 |
| Elements rendered | **14** |
| Elements never rendered | **145 (91.2 %)** |

Rendered: `RSSI_VALUE`, `MAIN_BATT_VOLTAGE`, `CROSSHAIRS`, `ARTIFICIAL_HORIZON`,
`THROTTLE_POS`, `CURRENT_DRAW`, `MAH_DRAWN`, `ONTIME_FLYTIME`, `FLYMODE`,
`ATTITUDE_ROLL`, `ATTITUDE_PITCH`, `HEADING`, `AIR_SPEED`, `ALTITUDE`.

## Missing, grouped

| Area | Count | Representative elements |
|---|---|---|
| misc / custom | 84 | `OSD_ADSB_WARNING`, `OSD_BLACKBOX`, `OSD_FORMATION_FLIGHT`, `CUSTOM_ELEMENT_*`, ESC and temperature blocks |
| GPS / navigation | 20 | `OSD_GPS_SPEED`, `OSD_GPS_SATS`, `OSD_GPS_LON`, `OSD_GPS_LAT`, `OSD_HOME_DIR`, `OSD_HOME_DIST`, `OSD_MAP_*`, `OSD_RADAR`, `OSD_WIND_*`, `OSD_COURSE_HOLD_*`, `OSD_REMAINING_*` |
| PID | 13 | `OSD_ROLL_PIDS`, `OSD_PITCH_PIDS`, `OSD_YAW_PIDS` and the PID/rate-profile labels |
| battery / power | 10 | `OSD_MAIN_BATT_CELL_VOLTAGE`, `OSD_SAG_COMPENSATED_MAIN_BATT_VOLTAGE`, `OSD_POWER`, `OSD_WH_DRAWN`, `OSD_BATTERY_REMAINING_*`, `OSD_EFFICIENCY_*` |
| time | 6 | `OSD_ONTIME`, `OSD_FLYTIME`, `OSD_RTC_TIME` |
| attitude | 5 | `OSD_HORIZON_SIDEBARS`, `OSD_HEADING_GRAPH`, remaining attitude labels |
| craft / status | 5 | `OSD_CRAFT_NAME`, `OSD_VTX_CHANNEL`, `OSD_SCALED_THROTTLE_POS` |
| messages / warnings | 2 | `OSD_MESSAGES`, warning banners |

## Why the obvious ones are still blank

| Element | Blocker |
|---|---|
| `OSD_ROLL_PIDS`, `OSD_PITCH_PIDS`, `OSD_YAW_PIDS` | `renderItem()` has no case. `controlGetPidBank()` exists and is used by MSP, but nothing feeds it into the OSD canvas. |
| `OSD_MESSAGES` | No message queue exists; there is no producer to render. |
| `OSD_GPS_*`, `OSD_HOME_*` | GNSS values are available through `nav/`, but the renderer never reads them. |
| `OSD_CRAFT_NAME`, `OSD_VTX_CHANNEL` | Stored in parameters/legacy config, never read by `renderItem()`. |

## Reproduction

```bash
grep -oE 'case OSD_[A-Z0-9_]+' main/osd/osd.c | sort -u | wc -l   # 14
python3 - <<'PY'
import re
h=open('main/osd/osd.h').read()
m=re.search(r'typedef enum \{(.*?)\}\}?\s*osdItem_e;', h, re.S)
PY
```

The enumeration comparison against iNav 8.0.0:

```bash
grep -c 'OSD_' main/osd/osd.h
grep -n 'OSD_ITEM_COUNT' main/osd/osd.h       # 160th entry
grep -n 'OSD_ITEM_COUNT' /home/felix/Downloads/inav/src/main/io/osd.h
```

## Related protocol gaps

The same porting pattern appears on the MSP side; `docs/fc/msp-conformance.md`
records the missing command handlers (D2 rate dynamics, D3 servo config, D5
output mapping extension, D6 timer output mode, D11 ADSB list, D12 debug).
The OSD gap is the visual counterpart: the surface is announced, the behaviour
behind it is not implemented.
