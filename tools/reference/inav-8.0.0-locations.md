# Official iNav 8.0.0 reference localization

Source: `third_party/inav-8.0.0`, tag `8.0.0`, commit
`ec2106af46720453f46855b23e4781f07fe79a93` (2025-01-21).
Vendored settings copy: `tools/reference/inav-8.0.0-settings.yaml`.

Every `[official] file:line` citation in
`.sisyphus/plans/fc-control-config-geozone-remediation.md` was resolved by
symbol name, not by trusting the number. Rows marked **correction** mean the
plan's number is off or points at a different symbol; later tasks (G1-G7) must
use the verified line/symbol below.

## navigation_geozone.c (2104 lines)

| Plan citation | Verified symbol(s) | Verified line(s) | Range length | Note |
|---|---|---|---|---|
| 122-167 | `geozone` global, `PG_RESET_TEMPLATE(geoZoneConfig)`, `pgResetFn_geoZonesConfig`, `pgResetFn_geoZoneVertices` | 125, 127-136, 140-153, 157-167 | 46 | range starts at static state (`rthHomeSwitchLastState` 122, `lockRTZ` 123) |
| 169-277 | `geozoneGetUsedVerticesCount` .. `geozoneGetVertexIdx` | 169-176, 178-275, 267-275 | 109 | exact |
| 278-729 | `isPointInCircle` .. `calcLine3dPolygonIntersection` | 278-728 | 452 | exact (last symbol ends 728) |
| 730-830 | `areSticksDeflectdFromChannelValue`, `isNonGeozoneModeFromBoxInput`, `isPointOnBorder`, `isInZoneAltitudeRange`, `isInGeozone`, `isPointInAnyOtherZone`, `getZonesForPos`, `getCurrentZones`, `geoZoneRTComp` | 730, 735, 740, 761, 766, 786, 798, 809, 814-826 | 101 | **correction**: `calcTime` starts at 829 and its body continues to 836, so this range cuts a function. G4 must take 730-828; G3/G5 must start their block at `calcTime` 829-836, not 831 |
| 831-1017 | `calcPreviewPoint` (first whole helper) .. `isPointDirectReachable` | 838-842, 844-880, 882-904, 906-917, 919-952, 954-1016 | 187 | first symbol in the literal 831-1017 window is the body of `calcTime` (829-836); see correction above |
| 1018-1277 | `geozoneGetDetectionDistance` .. `calcRthCourse` | 1018-1027, 1029-1054, 1056-1067, 1069-1079, 1081-1119, 1121-1276 | 260 | exact |
| 1278-1457 | `updateCurrentZones`, `updateZoneInfos` | 1278-1291, 1293-1456 | 180 | exact |
| 1458-1605 | `performeFenceAction`, `endFenceAction` | 1458-1572, 1574-1604 | 148 | exact body-wise (trailing blank lines only) |
| 1606-1738 | `geoZoneInit` | 1606-1736 | 133 | exact; 1738 is the "Called by Scheduler" comment for `geozoneUpdate` |
| 1739-1989 | `geozoneUpdate` | 1739-1987 | 251 | **note**: the range ends on the declaration line of `geozoneGetCurrentRthAvoidWaypoint` (1989); `geozoneUpdate` itself ends 1987 |
| 1989-2050 | `geozoneGetCurrentRthAvoidWaypoint`, `geozoneAdvanceRthAvoidWaypoint`, `geoZoneIsLastRthWaypoint`, `geozoneResetRTH`, `geozoneSetupRTH`, `geozoneCheckForNFZAtCourse` | 1989, 1994, 2001, 2006, 2013, 2025-2049 | 62 | exact |
| 2051 | `isGeozoneActive` | 2051-2054 | 4 | exact |
| 2056-2072 | `geozoneUpdateMaxHomeAltitude` | 2056-2072 | 17 | exact |
| 2074-2103 | `geozoneIsBlockingArming` | 2074 (comment), 2075-2101 | 30 | **minor correction**: body is 2075-2101; 2103 is blank, 2104 is `#endif` |

### Verified symbol inventory (use these names, not line numbers)

| Symbol | Line | Kind |
|---|---|---|
| `geozoneGetUsedVerticesCount` | 169 | public function |
| `geozoneReset` | 178 | public function |
| `geozoneResetVertices` | 201 | public function |
| `geozoneSetVertex` | 245 | public function |
| `geozoneGetVertexIdx` | 267 | public function |
| `isPointInCircle` | 278 | static |
| `isPointInPloygon` (official spelling) | 283 | static |
| `calcLineLineIntersection` | 340 | public function |
| `calcLine3dPolygonIntersection` | 671 | static |
| `areSticksDeflectdFromChannelValue` | 730 | static |
| `isNonGeozoneModeFromBoxInput` | 735 | static |
| `isPointOnBorder` | 740 | static |
| `isInZoneAltitudeRange` | 761 | static |
| `isInGeozone` | 766 | static |
| `isPointInAnyOtherZone` | 786 | static |
| `getZonesForPos` | 798 | static |
| `getCurrentZones` | 809 | static |
| `geoZoneRTComp` | 814 | static |
| `calcTime` | 829 | static (spans the 830/831 boundary) |
| `geozoneGetDetectionDistance` | 1018 | public function |
| `calcBounceCourseForZone` | 1029 | static |
| `initPathPoint` | 1056 | static |
| `isPosInGreenAlt` | 1069 | static |
| `checkPathPointOrSetAlt` | 1081 | static |
| `calcRthCourse` | 1121 | static |
| `updateCurrentZones` | 1278 | static |
| `updateZoneInfos` | 1293 | static |
| `performeFenceAction` (official spelling) | 1458 | public function |
| `endFenceAction` | 1574 | static |
| `geoZoneInit` | 1606 | static |
| `geozoneUpdate` | 1739 | public function (scheduler) |
| `geozoneGetCurrentRthAvoidWaypoint` | 1989 | public function |
| `geozoneAdvanceRthAvoidWaypoint` | 1994 | public function |
| `geoZoneIsLastRthWaypoint` | 2001 | public function |
| `geozoneResetRTH` | 2006 | public function |
| `geozoneSetupRTH` | 2013 | public function |
| `geozoneCheckForNFZAtCourse` | 2025 | public function |
| `isGeozoneActive` | 2051 | public function |
| `geozoneUpdateMaxHomeAltitude` | 2056 | public function |
| `geozoneIsBlockingArming` | 2075 | public function |

## navigation.h (841 lines)

| Plan citation | Verified symbol(s) | Verified line(s) | Range length | Note |
|---|---|---|---|---|
| 47-61 | `MAX_SAFE_HOMES`, `navSafeHome_t`, `safehomeUsageMode_e`, `PG_DECLARE_ARRAY(navSafeHome_t, MAX_SAFE_HOMES, safeHomeConfig)` | 47, 49-53, 55-59, 61 | 15 | exact |
| 119-208 | `USE_GEOZONE` block: `geozoneMessageState_e`, `fenceAction_e`/`noWayHomeAction`, `GEOZONE_SHAPE_*`, `GEOZONE_TYPE_*`, `geoZoneConfig_t`, `geozone_config_t`, `vertexConfig_t`, `PG_DECLARE*`, `geozone_t` | 119-208 | 90 | exact (`geozone_t` is 190-208) |
| 167-175 | `geozone_config_t` fields `fenceDetectionDistance` (uint32), `avoidAltitudeRange` (uint16), `safeAltitudeDistance` (uint16) | 167-176 | 10 | cited by G1 for the U16 clamp |

## navigation_private.h (612 lines)

| Plan citation | Verified symbol(s) | Verified line(s) | Range length | Note |
|---|---|---|---|---|
| 435-440 | `safehomeState_t` (`nearestSafeHome`, `distance`, `index`, `isApplied`) | 434-439 | 6 | 434 is `typedef struct {` |
| 471 | `safehomeState` field of `navDestination_t`/`nav` struct | 471 | 1 | exact |

## navigation.c (5372 lines)

| Plan citation | Verified symbol(s) | Verified line(s) | Range length | Note |
|---|---|---|---|---|
| 1196-1245 | `navFSM[]` entries `NAV_STATE_SEND_TO_INITALIZE` (1197), `NAV_STATE_SEND_TO_IN_PROGESS` (1212), `NAV_STATE_SEND_TO_FINISHED` (1232) | 1196-1250 | 55 | range ends inside the FINISHED entry; the entry closes at 1250 |
| 2567-2635 | `navOnEnteringState_NAV_STATE_SEND_TO_INITALIZE` (2568), `..._IN_PROGRESS` (2589), `..._FINISHED` (2616) | 2567-2623 | 69 | **correction**: the three entry handlers end at 2623; 2625-2635 is `navSetNewFSMState` |
| 1834-1849 | `shIdx = posControl.safehomeState.index`, fw-autoland approach slot selection | 1834-1851 | 18 | cited by G6 |
| 3263-3325 | `checkSafeHomeState` body start (3263) and `findNearestSafeHome` (3297-3325) | 3260-3326 | 67 | cited by G6 |
| 3294-3325 | `findNearestSafeHome` | 3297-3325 | 32 | **correction**: `safehome_usage_mode` application is `checkSafeHomeState` 3261-3291, not 3294-3325 (that is the nearest-safehome search) |

## target/common.h (229 lines)

| Plan citation | Verified symbol(s) | Verified line(s) | Range length | Note |
|---|---|---|---|---|
| 213-215 | `USE_GEOZONE`, `MAX_GEOZONES_IN_CONFIG 63`, `MAX_VERTICES_IN_CONFIG 126` | 213, 214, 215 | 3 | exact |
| 214-215 | the two MAX defines | 214, 215 | 2 | exact |

## parameter_group_ids.h (149 lines)

| Plan citation | Verified symbol(s) | Verified line(s) | Range length | Note |
|---|---|---|---|---|
| 120 | *(plan says `PG_SAFE_HOME_CONFIG 1026`)* | — | — | **correction**: line 120 is `PG_POWER_LIMITS_CONFIG 1030`; `PG_SAFE_HOME_CONFIG 1026` is line **116** |
| 132-135 | `PG_GEOZONE_CONFIG 1042`, `PG_GEOZONES 1043`, `PG_GEOZONE_VERTICES 1044`, `PG_INAV_END` | 132, 133, 134, 135 | 4 | exact |

## settings.yaml (official, 4427 lines)

| Plan citation | Verified symbol(s) | Verified line(s) | Range length | Note |
|---|---|---|---|---|
| 2772 | `safehome_usage_mode` (table entry under `PG_NAV_CONFIG`/`general.flags`) | name 2770, `default_value: "RTH"` 2772 | 6 (2770-2775) | **correction**: 2772 is the default line; the setting name is 2770 |
| 4387-4426 | `geozone_detection_distance` (4387), `geozone_avoid_altitude_range` (4393), `geozone_safe_altitude_distance` (4399), `geozone_safehome_as_inclusive` (4405), `geozone_safehome_zone_action` (4410), `geozone_mr_stop_distance` (4416), `geozone_no_way_home_action` (4422) | 4387-4427 | 141 | exact; the block closes at 4427 (`type: uint8_t`) |
| 4399-4420 | `geozone_safe_altitude_distance` .. `geozone_mr_stop_distance` max | 4399-4420 | 22 | exact |

Note: `- name: geozone_rth_no_way_home` at line 210 is a `tables:` enum value list, not a setting; the parser excludes 2-space entries.

## fc/config.h (154 lines)

| Plan citation | Verified symbol(s) | Verified line(s) | Range length | Note |
|---|---|---|---|---|
| 39 | `FEATURE_GEOZONE = 1 << 4` | 39 | 1 | exact |

## fc/rc_modes.h (147 lines)

| Plan citation | Verified symbol(s) | Verified line(s) | Range length | Note |
|---|---|---|---|---|
| 54 | `BOXTURNASSIST = 26` | 54 | 1 | exact |

## fc/fc_msp_box.c (496 lines)

| Plan citation | Verified symbol(s) | Verified line(s) | Range length | Note |
|---|---|---|---|---|
| 79 | `{ BOXTURNASSIST, "TURN ASSIST", permanentId 35 }` | 79 | 1 | exact |

## fc/runtime_config.h (217 lines)

| Plan citation | Verified symbol(s) | Verified line(s) | Range length | Note |
|---|---|---|---|---|
| 25 | `ARMING_DISABLED_GEOZONE = (1 << 6)` | **26** | 1 | **correction**: line 25 is `SIMULATOR_MODE_SITL` |

## fc/cli.c (5080 lines)

| Plan citation | Verified symbol(s) | Verified line(s) | Range length | Note |
|---|---|---|---|---|
| 1506 | `printSafeHomes` format `safehome %u %u %d %d` | `printSafeHomes` 1504-1519, format 1506, caller `cliSafeHomes` 1521 | — | **correction**: `cliSafeHomes` is at 1521; 1506 is its dump printer's format string. CLI command def at 4877 |
| 1568 | `printGeozones` format `geozone %u %u %u %d %d %u %u %u` | `printGeozones` 1566-1585, format 1568 | — | exact as "the dump printer" |
| 1610-1810 | `cliGeozone` | 1610-1884 | 275 | **correction**: the function ends at 1884 (`cliWaypoints` starts 1885); 1610-1810 is only its first two-thirds |
| 1624, 1632, 1641, 1731-1735 | `cliGeozone` sub-commands (`vertex`, `vertex reset`, zone set, vertex set) | within 1610-1884 | — | resolve by `cliGeozone`, not by these offsets |
| 4461-4464 | `cliPrintHashLine("geozone")`, `printGeozones(dump)`, `cliPrintHashLine("geozone vertices")` | 4461-4465 | 5 | exact (4465 prints the vertices) |
| 4852 | `CLI_COMMAND_DEF("geozone", ..., cliGeozone)` | 4852 | 1 | exact; `safehome` command at 4877 |

## fc/fc_msp.c (4396 lines)

| Plan citation | Verified symbol(s) | Verified line(s) | Range length | Note |
|---|---|---|---|---|
| 1748-1815 | `mspFcSafeHomeOutCommand` (1748-1760), `mspFcGeozoneOutCommand` (1783-1799), `mspFcGeozoneVerteciesOutCommand` (1801-1827) | 1748-1827 | 80 | multi-symbol range; exact start/end symbols |
| 1783-1815 | `mspFcGeozoneOutCommand` + start of `mspFcGeozoneVerteciesOutCommand` | 1783-1827 | 45 | **correction**: the vertex out command continues to 1827 |
| 1806/1813 | `geozoneGetVertexIdx(zoneId, vertexId)` / `geozoneGetVertexIdx(zoneId, vertexId + 1)` (circular radius) | 1806 / 1813 | — | exact |
| 3377-3391 | `case MSP2_INAV_SET_SAFEHOME`, writes enabled/lat/lon | 3377-3392 | 16 | exact |
| 3388 | *(plan says "reset the matching FW-approach slot as 3388 does")* | **3387** | 1 | **correction**: `resetFwAutolandApproach(i)` is line 3387; 3388 is `#endif` |
| 3430-3461 | `case MSP2_INAV_SET_GEOZONE` (3428) and `case MSP2_INAV_SET_GEOZONE_VERTEX` (3447); `geozoneResetVertices` 3435, `geozoneSetVertex` 3456/3461 | 3428-3466 | 39 | exact symbols |
| 4054-4060 | `case MSP2_INAV_GEOZONE` / `MSP2_INAV_GEOZONE_VERTEX` dispatch to the out commands | 4054-4060 | 7 | exact; `MSP2_INAV_SAFEHOME` dispatch at 4044 |

## flight/pid.c (1456 lines)

| Plan citation | Verified symbol(s) | Verified line(s) | Range length | Note |
|---|---|---|---|---|
| 1011-1087 | `pidTurnAssistant` | 1011-1066 | 56 | **correction**: the function ends at 1066; 1068-1085 is `pidApplyFpvCameraAngleMix` and 1087 is `checkItermLimitingActive` |
| 1250 | turn-assistant gate `FLIGHT_MODE(TURN_ASSISTANT) && (FLIGHT_MODE(ANGLE_MODE) || FLIGHT_MODE(HORIZON_MODE))` | 1250 | 1 | exact |

## flight/rate_dynamics.c (85 lines)

| Plan citation | Verified symbol(s) | Verified line(s) | Range length | Note |
|---|---|---|---|---|
| 49-84 | `applyRateDynamics` | 49-84 | 36 | exact (`calculateK` helper ends 47) |

## fc/fc_core.c (1055 lines)

| Plan citation | Verified symbol(s) | Verified line(s) | Range length | Note |
|---|---|---|---|---|
| 282 | `if (feature(FEATURE_GEOZONE) && geozoneIsBlockingArming()) ENABLE_ARMING_FLAG(...)` | 281-287 | 7 | exact |
| 401-409 | rate-dynamics application block starts at 402 (`if (FLIGHT_MODE(MANUAL_MODE))`); `applyRateDynamics(ROLL)` 408 | 401-419 | 19 | **correction**: the ROLL/PITCH/YAW `applyRateDynamics` calls span 408, 412, 416; the else-block closes at 419 |

## fc/fc_tasks.c (763 lines)

| Plan citation | Verified symbol(s) | Verified line(s) | Range length | Note |
|---|---|---|---|---|
| 464 | `setTaskEnabled(TASK_GEOZONE, feature(FEATURE_GEOZONE))` | 463-465 | 3 | exact |
| 755-759 | `[TASK_GEOZONE]` task entry `GEOZONE`, `geozoneUpdateTask`, `TASK_PERIOD_HZ(5)` | 755-760 | 6 | exact (closing brace 760) |

## io/osd.c (6421 lines)

| Plan citation | Verified symbol(s) | Verified line(s) | Range length | Note |
|---|---|---|---|---|
| 871 | `case ARMING_DISABLED_GEOZONE: return OSD_MESSAGE_STR(OSD_MSG_NFZ)` | 871-876 | 6 | exact |
| 3910-3950 | `OSD_COURSE_TO_FENCE` (3911), `OSD_H_DIST_TO_FENCE` (3930), `OSD_V_DIST_TO_FENCE` (3942) rendering | 3910-3955 | 46 | exact |
| 6011-6100 | geozone message state block (`geozone.avoidInRTHInProgress` 6012; `GEOZONE_MESSAGE_STATE_*` switch to 6097) | 6011-6097 | 87 | exact |

## io/osd.h (555 lines)

| Plan citation | Verified symbol(s) | Verified line(s) | Range length | Note |
|---|---|---|---|---|
| 145 | `OSD_MSG_GEOZONE_ACTION "PERFORM ACTION IN %s %s"` | 145 | 1 | exact |
| 309-317 | `OSD_RX_POWER_DOWNLINK` (309) .. `OSD_NAV_FW_ALT_CONTROL_RESPONSE` (315), `OSD_ITEM_COUNT` (316), `} osd_items_e` (317) | 308-317 | 10 | **correction for G7**: the 8 official items after `OSD_CUSTOM_ELEMENT_8` start at `OSD_LQ_DOWNLINK` (308); the cited 309-317 omits it and includes the terminator |

## msp/msp_protocol_v2_inav.h (121 lines)

| Plan citation | Verified symbol(s) | Verified line(s) | Range length | Note |
|---|---|---|---|---|
| 119-122 | `MSP2_INAV_GEOZONE 0x2210`, `MSP2_INAV_SET_GEOZONE 0x2211`, `MSP2_INAV_GEOZONE_VERTEX 0x2212`, `MSP2_INAV_SET_GEOZONE_VERTEX 0x2213` | 119, 120, 121, 122 | 4 | exact; `MSP2_INAV_SAFEHOME 0x2038` / `SET_SAFEHOME 0x2039` at 85/86 |
