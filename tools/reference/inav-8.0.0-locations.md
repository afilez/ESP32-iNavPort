# Historical iNav 8.0.0 reference localization

Historical: this line map was captured from the deleted tag-`8.0.0` clone
(commit `ec2106af46720453f46855b23e4781f07fe79a93`, 2025-01-21). The declared
authority is `/home/felix/Downloads/inav` (HEAD
`87c503bceda9fc6d2fdc1c7d10d43caeac06610b`, `project(INAV VERSION 8.0.0)`).
The numbers below are a historical snapshot, not a current reference.

Only the rows still referenced by current code and documentation are retained;
the removed feature's line map was part of the old remediation plan and is not
current project surface. Vendored
settings copy: `tools/reference/inav-8.0.0-settings.yaml`.

Rows marked **correction** mean the original plan's number is off or points at
a different symbol.

## navigation.h (841 lines)

| Plan citation | Verified symbol(s) | Verified line(s) | Range length | Note |
|---|---|---|---|---|
| 47-61 | `MAX_SAFE_HOMES`, `navSafeHome_t`, `safehomeUsageMode_e`, `PG_DECLARE_ARRAY(navSafeHome_t, MAX_SAFE_HOMES, safeHomeConfig)` | 47, 49-53, 55-59, 61 | 15 | exact |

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

## parameter_group_ids.h (149 lines)

| Plan citation | Verified symbol(s) | Verified line(s) | Range length | Note |
|---|---|---|---|---|
| 120 | *(plan says `PG_SAFE_HOME_CONFIG 1026`)* | — | — | **correction**: line 120 is `PG_POWER_LIMITS_CONFIG 1030`; `PG_SAFE_HOME_CONFIG 1026` is line **116** |

## settings.yaml (official, 4427 lines)

| Plan citation | Verified symbol(s) | Verified line(s) | Range length | Note |
|---|---|---|---|---|
| 2772 | `safehome_usage_mode` (table entry under `PG_NAV_CONFIG`/`general.flags`) | name 2770, `default_value: "RTH"` 2772 | 6 (2770-2775) | **correction**: 2772 is the default line; the setting name is 2770 |

## fc/rc_modes.h (147 lines)

| Plan citation | Verified symbol(s) | Verified line(s) | Range length | Note |
|---|---|---|---|---|
| 54 | `BOXTURNASSIST = 26` | 54 | 1 | exact |

## fc/fc_msp_box.c (496 lines)

| Plan citation | Verified symbol(s) | Verified line(s) | Range length | Note |
|---|---|---|---|---|
| 79 | `{ BOXTURNASSIST, "TURN ASSIST", permanentId 35 }` | 79 | 1 | exact |

## fc/cli.c (5080 lines)

| Plan citation | Verified symbol(s) | Verified line(s) | Range length | Note |
|---|---|---|---|---|
| 1506 | `printSafeHomes` format `safehome %u %u %d %d` | `printSafeHomes` 1504-1519, format 1506, caller `cliSafeHomes` 1521 | — | **correction**: `cliSafeHomes` is at 1521; 1506 is its dump printer's format string. CLI command def at 4877 |

## fc/fc_msp.c (4396 lines)

| Plan citation | Verified symbol(s) | Verified line(s) | Range length | Note |
|---|---|---|---|---|
| 1748-1760 | `mspFcSafeHomeOutCommand` | 1748-1760 | 13 | exact |
| 3377-3391 | `case MSP2_INAV_SET_SAFEHOME`, writes enabled/lat/lon | 3377-3392 | 16 | exact |
| 3388 | *(plan says "reset the matching FW-approach slot as 3388 does")* | **3387** | 1 | **correction**: `resetFwAutolandApproach(i)` is line 3387; 3388 is `#endif` |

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
| 401-409 | rate-dynamics application block starts at 402 (`if (FLIGHT_MODE(MANUAL_MODE))`); `applyRateDynamics(ROLL)` 408 | 401-419 | 19 | **correction**: the ROLL/PITCH/YAW `applyRateDynamics` calls span 408, 412, 416; the else-block closes at 419 |

## io/osd.c (6421 lines)

| Plan citation | Verified symbol(s) | Verified line(s) | Range length | Note |
|---|---|---|---|---|
| 3910-3950 | `OSD_COURSE_TO_FENCE` (3911), `OSD_H_DIST_TO_FENCE` (3930), `OSD_V_DIST_TO_FENCE` (3942) rendering | 3910-3955 | 46 | exact |

## io/osd.h (555 lines)

| Plan citation | Verified symbol(s) | Verified line(s) | Range length | Note |
|---|---|---|---|---|
| 309-317 | `OSD_RX_POWER_DOWNLINK` (309) .. `OSD_NAV_FW_ALT_CONTROL_RESPONSE` (315), `OSD_ITEM_COUNT` (316), `} osd_items_e` (317) | 308-317 | 10 | **correction for G7**: the 8 official items after `OSD_CUSTOM_ELEMENT_8` start at `OSD_LQ_DOWNLINK` (308); the cited 309-317 omits it and includes the terminator |
