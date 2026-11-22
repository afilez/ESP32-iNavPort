> Historical record. Superseded; not a current source.

# iNav Port Scheme — Core, Battery and Fixed-Wing Features

Status: draft for approval
Parent: `docs/fc_development_scheme.md`
Reference: `/home/felix/Downloads/inav` (INAV 8.0.0)

## 1. Rules

**Port the semantics and the protocol, not the source text.** INAV assumes
float DSP and a 1-4 kHz control loop; this firmware is fixed point with a
250 Hz sensor slot. Exact transcription is impossible and is not the goal.

- **Required, byte-for-byte where the wire is concerned**: control flow, value
  source, state ownership, call order, default values, error behaviour, MSP
  command ids, MSP field layout and order, CLI command names and setting names.
  The Configurator must not be able to tell which firmware it talks to.
- **Allowed, when the hardware forces it**: number representation and
  precision, memory layout, task rate, filter realisation, and any arithmetic
  reformulation that preserves the same input-to-output relation.
- **Recorded**: every allowed deviation is written next to its item with the
  reason and the test that demonstrates equivalence. An unrecorded deviation is
  a defect.
- **Forbidden**: behaviour INAV does not have, a default INAV does not use, a
  state transition INAV does not make, a parameter INAV does not expose, a
  "temporary" shim, a neutral reply that hides a missing feature, or a fallback
  to a data source INAV would not read. If the reference is ambiguous the item
  is marked `UNRESOLVED` and work stops until it is settled.

1. Port only behaviour that exists in INAV 8.0. Every item cites `path:line`.
2. No design INAV does not have. If the behaviour cannot be identified in the
   reference tree, the item stays `UNRESOLVED` and is not implemented.
3. Every item carries an acceptance check that runs in the host test suite or
   over MSP/HIL. "It looks right on the bench" is not acceptance.
4. A box registration without its behaviour is not accepted.
5. Every item delivers its full INAV configuration surface as well: the MSP
   commands and the CLI/setting names that INAV exposes for that feature. A
   behaviour that cannot be read or tuned the way INAV allows it is not
   accepted. The matrix in section 4 is the minimum; the reference is INAV's
   `fc_msp.c` dispatch table and `fc/settings.yaml`, not this list.

## 2. Baseline

| Area | Project today | Gap |
|---|---|---|
| Attitude | Mahony complementary filter (`main/attitude/`), 250 Hz sensor slot (`main/fc_main.c:89`) | no fixed-wing angle outer loop, no airspeed fusion |
| PID | MC rate PID (`main/control/pid.c`) | no `pidControllerType` / PIFF selection (iNav `flight/pid.c:1338-1348`) |
| Navigation | `main/nav/` with `NAV_WP` / `NAV_RTH` / `NAV_LOITER`; the P8 pitch controller and N6 `alt_hold` exist.  The Z estimator is in `main/nav/alt_estimator.c/.h`: ground-relative baro + GNSS fused into one positive-up altitude/climb that `position.altMm`, NAV, `alt_hold`, `MSP_ALTITUDE`, OSD and IBUS share | remaining deviations recorded in `docs/fc/altitude-z-estimator-gap.md` (no IMU vertical accel term, default GNSS EPV, merged baro ground reference) |
| Mission planning | `main/nav/waypoint.c` RAM list, `MSP_WP` echoes an empty 21-byte record (`msp_fc.c:4154-4164`), CLI `wp` prints the count only (`console.c:613-626`) | no waypoint read/write, no `MSP_WP_MISSION_LOAD/SAVE`, no NVRAM storage, no CLI detail |
| Wind | none | no wind estimator; `OSD_WIND_SPEED_HORIZONTAL/VERTICAL` enums exist but render nothing |
| Battery | `batteryProfiles` / `batteryMetersConfig` PG, predicates only (`main/sensors/battery.c`); `MSP_VOLTAGE_METER_CONFIG` 56 / `MSP_SET_VOLTAGE_METER_CONFIG` 57, `MSP_CURRENT_METER_CONFIG` 40 and `MSP2_INAV_BATTERY_CONFIG` 0x2005 already implemented — verification only, not construction | no measurement model, no HIL vbat/airspeed, no voltage source |
| AIRMODE | feature bit (`main/config/feature_map.h:28`) and CLI name (`main/cli/console.c:1259`) only | no `ANTI_WINDUP` behaviour |
| Boxes | 11 boxes (`main/fc/rc_modes.c:36-48`) | AUTO TUNE 21, SERVO AUTOTRIM 37, AUTO LEVEL TRIM 54, NAV LAUNCH 36 absent |

Real task rates: 250 Hz sensor, 100 Hz control, 10 Hz housekeeping
(`main/fc_main.c:89-91`).

## 3. Port items

### P1 — HIL power and airspeed fields

INAV: `fc_msp.c:4067-4085`

- `HITL_EXT_BATTERY_VOLTAGE` consumes one byte into `simulatorData.vbat`;
  otherwise `SIMULATOR_FULL_BATTERY`.
- `HITL_AIRSPEED` consumes a `uint16`; without it the same two bytes are
  consumed only when `HITL_EXTENDED_FLAGS` is set.
- `HITL_EXTENDED_FLAGS` merges a second flags byte into bits 8..15.

Project: `handleSimulator()` stops at the magnetometer block
(`main/protocol/msp/msp_fc.c:3476-3490`), so the simulator battery and
airspeed never reach the firmware.

Landing: `handleSimulator()` parser; publish through the existing `analog`
snapshot and pitot plumbing.

Acceptance: a synthetic 0x201F frame carrying vbat = 126 reports 12.6 V in
`MSP_ANALOG`; an airspeed field yields the INAV conversion. Host test covers
both the option-present and option-absent lengths.

Deps: none.

### P2 — Battery measurement model

INAV: `sensors/battery.c:265-520` — `updateBatteryVoltage()`,
`batteryUpdate()`, `getBatteryCellCount()`, `getBatteryRemainingCapacity()`,
capacity warning thresholds.

Project: `main/sensors/battery.c` only answers `isBatteryVoltageConfigured`,
`isAmperageConfigured` and the profile accessors. Its header states the values
never feed a measurement.

Landing: `main/sensors/battery.c` and the `analog` snapshot. The MSP surface
already exists — `MSP_VOLTAGE_METER_CONFIG` 56 /
`MSP_SET_VOLTAGE_METER_CONFIG` 57, `MSP_CURRENT_METER_CONFIG` 40 and
`MSP2_INAV_BATTERY_CONFIG` 0x2005 — so this item is verification only, not
construction.

Acceptance: HIL vbat drives cell count and remaining capacity; the
`battery_capacity` and warning parameters change the reported thresholds.

Deps: P1.

### P3 — FEATURE_AIRMODE

INAV: `fc_core.c:760-809` (`ANTI_WINDUP` state machine), `rc_controls.c:69`
(`AIRMODE_DEADBAND 25`), settings `airmode_type` (`STICK_CENTER`,
`STICK_CENTER_ONCE`, `THROTTLE_THRESHOLD`) and `airmode_throttle_threshold`
(default 1150), state bit `AIRMODE_ACTIVE` (`runtime_config.h:135`).

Project: feature bit and CLI entry only.

Landing: `main/control/control.c` I-term policy, `main/fc/rc_modes.*`,
`main/config/feature_map.*`, new parameters.

Acceptance: with AIRMODE on and throttle low, centred sticks keep the I term
and deflected sticks stop it in `STICK_CENTER`; `THROTTLE_THRESHOLD` resumes
full stabilisation above the configured threshold and never enables
`ANTI_WINDUP`.

Deps: none.

### P4 — SERVO AUTOTRIM (box 37)

INAV: `flight/servos.c:479-560`, `SERVO_AUTOTRIM_TIMER_MS 2000`.

Landing: `main/control/mixer.c` state machine called from the control slot;
persistence through `storageSaveForce`; I-term reset through the existing
control reset path.

Acceptance: with the box active and armed for two seconds, `servoParams[].middle`
becomes the collected average; disarm persists it; a reboot reads the same
value.

Deps: none.

### P5 — Fixed-wing PID (PIFF) and angle mode

INAV: `flight/pid.c:1338-1348` selects `PID_TYPE_PIFF` for
`PLATFORM_AIRPLANE | PLATFORM_BOAT | PLATFORM_ROVER` when
`pidControllerType == PID_TYPE_AUTO`; PIFF terms and TPA at
`pid.c:531-560`; parameters `fw_p_pitch`, `fw_p_level`,
`max_angle_inclination_rll/pit`, `fw_level_pitch_trim`,
`fw_level_pitch_gain`.

Project: MC rate PID only.

Landing: `main/control/pid.c` PIFF branch, `main/control/control.c` angle outer
loop, `main/control/setpoint.h`.

Acceptance: host test reproduces `pidRcCommandToAngle()` and the PIFF output
for a fixed input vector; in HIL the model follows roll/pitch commands in
ANGLE mode.

Deps: `pidControllerType`, `pidBank_t` FF term, `PLATFORM_*`,
`max_angle_inclination[]`, `getPidSumLimit` (`flight/pid.c:1455`). PIFF never
reads airspeed; only the coordinated-turn path does (`flight/pid.c:1028-1039`,
with `fw_reference_airspeed` as the fallback when the pitot is unhealthy).

### P6 — AUTO LEVEL TRIM (box 54)

INAV: `flight/pid.c:1387-1450` (`isFixedWingLevelTrimActive()`,
`updateFixedWingLevelTrim()`).

Acceptance: with ANGLE/HORIZON, sticks centred and armed, a simulated climb
bias moves `fixedWingLevelTrim` towards the clamp and the value persists on
disarm.

Deps: P5.

### P7 — AUTO TUNE (box 21)

INAV: `flight/pid_autotune.c` (`autotuneStart:118`, `autotuneUpdateState:134`,
`autotuneFixedWingUpdate:171`), hook at `fc_core.c:819`.

Acceptance: a recorded INAV rate trace replayed through the host build
produces the same gain updates.

Deps: P5.

### P8 — Fixed-wing navigation

INAV: `navigation/navigation_fixedwing.c` —
`applyFixedWingPitchRollThrottleController:612`,
`applyFixedWingPositionController:506`, altitude/throttle controllers
`101-196`.

Project: `main/nav/` implements only the horizontal position loop; there is no
altitude loop (`main/nav/nav.h:66-68`, `main/nav/nav.c:291`).

Acceptance: an HIL waypoint and RTH run with the fixed-wing model reaches the
target within the INAV climb and airspeed limits.

Deps: P5.

### P9 — Mission planning: MSP and CLI waypoint transfer

INAV:

- `MSP_WP` (118) is read-only: it returns one waypoint
  (`fc_msp.c:1802-1817`); writing one waypoint is `MSP_SET_WP` (209), which
  accepts exactly 21 payload bytes (`fc_msp.c:2814-2832`);
- the mission holds at most `NAV_MAX_WAYPOINTS` = 15 waypoints
  (`navigation/navigation.h:119-120`); waypoint 0 is home;
- the 21-byte wire record is `wp_no(1) + action(1) + lat(4) + lon(4) + alt(4) +
  p1(2) + p2(2) + p3(2) + flag(1)`, altitude in cm (`fc_msp.c:1802-1817`);
- `MSP_WP_MISSION_LOAD` (18) and `MSP_WP_MISSION_SAVE` (19) with a reserved
  mission-id byte (`fc_msp.c:3068-3080`), gated on
  `NAV_NON_VOLATILE_WAYPOINT_STORAGE`;
- backing store `loadNonVolatileWaypointList()` / `saveNonVolatileWaypointList()`
  (`navigation/navigation.c:3855/3903`);
- CLI `wp` lists the mission (`cli.c:4891`, `cliWaypoints`).

Project:

- `handleWaypoint()` only mirrors the requested index into an otherwise empty
  21-byte reply (`main/protocol/msp/msp_fc.c:4154-4164`);
- `main/nav/waypoint.c` keeps a RAM list but has no persistence;
- `MSP_WP_MISSION_LOAD/SAVE` are not in the dispatch table;
- CLI `wp` prints `#wp N` and then "detail listing requires a waypoint getter"
  (`main/cli/console.c:613-626`).

Landing: `msp_fc.c` handlers, `nav/waypoint.c` storage, `cli/console.c` `wp`.

Acceptance: the Configurator waypoint page uploads N points, `MSP_WP_MISSION_SAVE`
persists them, a reboot plus `MSP_WP_MISSION_LOAD` returns the same list, and
CLI `wp` prints each point's coordinates.

Deps: none (independent of P8; P8 consumes the list).

### P10 — Fixed-wing autoland and emergency landing

INAV has two separate mechanisms.

Planned autoland (`USE_FW_AUTOLAND`):

- PG blocks `navFwAutolandConfig_t` and `fwAutolandApproachConfig[]`
  (`navigation/navigation.c:97-100`);
- waypoint stages `FW_AUTOLAND_WP_TURN`, `FW_AUTOLAND_WP_FINAL_APPROACH`,
  `FW_AUTOLAND_WP_LAND` (`navigation_private.h:378-383`);
- FSM entries that map to `NAV_FW_AUTOLAND` (`navigation.c:1052-1150`);
- settings `nav_fw_land_approach_length`,
  `nav_fw_land_final_approach_pitch2throttle_mod`, `nav_fw_land_glide_alt`,
  `nav_fw_land_flare_alt`, `nav_fw_land_glide_pitch`, `nav_fw_land_dive_angle`,
  `nav_fw_land_flare_pitch` (`settings.yaml:4439`),
  `nav_fw_land_max_tailwind` (`settings.yaml:4445`) and the generic
  `nav_land_*` set at `settings.yaml:2666-2800`, including
  `nav_land_detect_sensitivity` (`settings.yaml:2666`).

Emergency landing:

- persistent states `NAV_STATE_EMERGENCY_LANDING_INITIALIZE`,
  `..._IN_PROGRESS`, `..._FINISHED` (`navigation_private.h:280-282`);
- controller `applyFixedWingEmergencyLandingController()`
  (`navigation_fixedwing.c:783`);
- landing detection `isFixedWingLandingDetected()` (`navigation_fixedwing.c:720`).

Project: neither exists; `main/nav/` stops at waypoint, RTH and loiter.

Landing: `main/nav/` FSM additions plus a PG block for the autoland config and
the approach table.

Acceptance: an HIL mission ends with the model touching down inside the
configured approach corridor; the emergency path enters on the same FSM events
as INAV and reports FINISHED.

Deps: P8, P5.

### P11 — Wind estimation

INAV: `flight/wind_estimator.c` (195 lines)

- `updateWindEstimator()` at `:85`, scheduled from `fc_tasks.c:175`.
- `getEstimatedHorizontalWindSpeed()` at `:67` returns magnitude in cm/s and an
  optional EF heading in centidegrees.
- Validity is dropped after `WINDESTIMATOR_TIMEOUT` (15 min, `:46`) or the time
  equivalent of a 500 m altitude change (`:47`).
- Updates are gated on `USE_GPS`, `STATE(FIXED_WING_LEGACY)`, a valid GPS
  heading and valid NE/D velocity (`:93-102`).
- Consumers: OSD `io/osd.c:3504-3525` (`OSD_WIND_SPEED_HORIZONTAL`,
  `OSD_WIND_SPEED_VERTICAL`) and navigation/rth estimators.

Project: no estimator. `OSD_WIND_SPEED_HORIZONTAL` and
`OSD_WIND_SPEED_VERTICAL` exist in `main/osd/osd.h` but no renderer uses them.

Landing: new `main/flight/wind_estimator.*` fed from the existing GNSS
velocity (`main/nav/`) and the attitude snapshot; OSD items wired to it.

Acceptance: a host replay of a GNSS + attitude trace reproduces INAV's
estimated wind vector; the two OSD elements show the estimate and blank it
after the timeout.

Deps: P5 (fixed-wing state), GNSS velocity (already present).

### P12 — NAV LAUNCH (box 36)

INAV: `navigation/navigation_fw_launch.c` (642 lines, 12 states at `:85-99`,
17 `nav_fw_launch_*` settings — `settings.yaml:1314,1320,3124-3207`), box
gating at `fc_msp_box.c:273`. Note that `nav_fw_launch_thr` and
`nav_fw_launch_idle_thr` are stored in `batteryProfile_t.nav`
(`sensors/battery.c:145-146`), not in the navigation PG; verify the owner
before writing.

Acceptance: the state machine reproduces INAV transitions for a recorded
detection trace; motor delay and spin-up timing stay within one task period.

Deps: P5, P8.

## 4. MSP/CLI surface matrix

Each row is a hard acceptance requirement, not a suggestion. Command ids are
from `msp_protocol.h` / `msp_protocol_v2_inav.h`; setting names from
`fc/settings.yaml`.

| Item | MSP | CLI / settings |
|---|---|---|
| P1 | `MSP_SIMULATOR` 0x201F (`HITL_EXT_BATTERY_VOLTAGE`, `HITL_AIRSPEED`, `HITL_EXTENDED_FLAGS`) | none (input only) |
| P2 | already implemented, verification only: `MSP_VOLTAGE_METER_CONFIG` 56 / `MSP_SET_VOLTAGE_METER_CONFIG` 57, `MSP_CURRENT_METER_CONFIG` 40, `MSP2_INAV_BATTERY_CONFIG` 0x2005, `MSP2_INAV_MISC` 0x2003 | `battery_profile`, `set vbat_min_cell_voltage`, `set vbat_warning_cell_voltage`, `set vbat_max_cell_voltage`, `set battery_capacity`, `set battery_capacity_warning`, `set battery_capacity_critical`, `set battery_capacity_unit` |
| P3 | `MSP2_COMMON_SETTING_INFO` 0x1007 / `MSPV2_SET_SETTING` 0x1003 (name-based) | `set airmode_type`, `set airmode_throttle_threshold` |
| P4 | `MSP_MODE_RANGES` 34 / `MSP_SET_MODE_RANGE` 35 | `aux` for `SERVO AUTOTRIM` (permanentId 37) |
| P5 | `MSP2_PID` 0x2030, `MSP_RC_TUNING` 111 / `MSP_SET_RC_TUNING` 204 | `pid`, `rateprofile`, `set fw_p_pitch`, `set fw_p_level`, `set max_angle_inclination_rll`, `set max_angle_inclination_pit`, `set fw_reference_airspeed`, `set fw_level_pitch_gain` |
| P6 | `MSP_MODE_RANGES` 34 / `MSP_SET_MODE_RANGE` 35 | `aux` for `AUTO LEVEL TRIM` (54), `set fw_level_pitch_trim` |
| P7 | `MSP_MODE_RANGES` 34 / `MSP_SET_MODE_RANGE` 35 | `aux` for `AUTO TUNE` (21), `pid` |
| P8 | `MSP2_COMMON_SETTING_INFO` 0x1007 / `MSPV2_SET_SETTING` 0x1003 | `set nav_fw_cruise_thr`, `set nav_fw_min_thr`, `set nav_fw_max_thr`, `set nav_fw_pitch2thr`, `set nav_fw_pitch2thr_smoothing`, `set nav_fw_pitch2thr_threshold`, `set nav_fw_control_smoothness` |
| P9 | `MSP_WP` 118 (read), `MSP_SET_WP` 209 (write), `MSP_WP_MISSION_LOAD` 18, `MSP_WP_MISSION_SAVE` 19, `MSP_WP_GETINFO` 20 | `wp` |
| P10 | `MSP_MODE_RANGES` 34 / `MSP_SET_MODE_RANGE` 35, `MSP2_COMMON_SETTING_INFO` / `MSPV2_SET_SETTING` | `set nav_fw_land_approach_length`, `set nav_fw_land_final_approach_pitch2throttle_mod`, `set nav_fw_land_glide_alt`, `set nav_fw_land_flare_alt`, `set nav_fw_land_glide_pitch`, `set nav_fw_land_dive_angle`, `set nav_fw_land_flare_pitch`, `set nav_fw_land_max_tailwind`, `set nav_land_detect_sensitivity`, `set nav_land_minalt_vspd`, `set nav_land_maxalt_vspd`, `set nav_land_slowdown_minalt`, `set nav_land_slowdown_maxalt` |
| P11 | `MSP2_COMMON_SETTING_INFO` / `MSPV2_SET_SETTING`, OSD stream | `set` for the estimator settings INAV exposes; `OSD_WIND_SPEED_HORIZONTAL` / `OSD_WIND_SPEED_VERTICAL` layout items |
| P12 | `MSP_MODE_RANGES` 34 / `MSP_SET_MODE_RANGE` 35, `MSP2_COMMON_SETTING_INFO` / `MSPV2_SET_SETTING` | `aux` for `NAV LAUNCH` (36), all 17 `nav_fw_launch_*` settings |

Two consequences follow and are part of the acceptance:

- every new setting must be reachable through `0x1007`/`0x1003` by its INAV name
  (the alias table `main/config/param_inav_index.c` must be extended), and
- every new setting must appear in CLI `set` and in `dump`, otherwise
  `inav-configurator` cannot round-trip it.

## 5. Order and gates

P1 -> P2 -> P3 -> P4 -> P9 -> P5 -> (P6, P7, P11) -> P8 -> P10 -> P12

Gate after P5: the HIL fixed-wing model follows ANGLE/HORIZON commands and
holds attitude while the simulator is paused.

## 6. Unresolved

- `BOXAUTOLEVEL` requires `SENSOR_BARO`. The project barometer exists but is
  not exercised in HIL; confirm before P6.
- INAV fixed-wing navigation assumes `USE_GPS` and an airspeed source. The
  project has a GNSS path (`main/nav/gnss_uart.c`) but no airspeed consumer
  yet; resolve in P5.
- The exact 29-byte `MSP2_INAV_BATTERY_CONFIG` layout must be re-audited
  against `fc_msp.c:883-908` before P2 closes.
- The OSD wind elements need the high-bank glyphs `SYM_WIND_HORIZONTAL` and
  `SYM_DECORATION`; confirm the bank mapping before P11 closes.
- Autoland flight-mode gating (`IS_ENABLED(FLIGHT_MODE(NAV_FW_AUTOLAND))`) has
  no equivalent in the project FSM yet; settle it before P10 starts.
