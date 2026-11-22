> Historical record. Superseded; not a current source.

# Alignment audit — MSP and CLI surface

Recorded: 2026-11-04
Reference: `/home/felix/Downloads/inav` (iNav 8.0.0)
Method: scripted comparison, not hand-picked. MSP commands are matched by
**numeric id** (the project renames `MSP_*` to `MSP_FC_*`, so name matching
produces false positives); CLI commands are matched by the string in the
command table. Local macros are read from `main/protocol/msp/msp_fc.c` and
`main/protocol/msp/*.h`.

**Criterion: implementation logic.** This audit compares data model, state
ownership, call order, defaults and error behaviour against the iNav source.
Wire captures are not required for that comparison; they would only confirm the
resulting bytes. Sizes appear only where a different data model produces them.

This document records facts only. It does not decide whether a missing command
is required; that decision belongs to the feature scope.

## MSP commands

| Metric | Value |
|---|---|
| iNav 8.0 command ids in `fc_msp.c` | 215 |
| Project command ids in the `msp_fc.c` table | 185 |
| iNav ids absent from the project table | **34** |

### Missing ids

| Id | Name | iNav `fc_msp.c` |
|---|---|---|
| 0x0012 | `MSP_WP_MISSION_LOAD` | 3068 |
| 0x0013 | `MSP_WP_MISSION_SAVE` | 3074 |
| 0x0047 | `MSP_DATAFLASH_READ` | 3851 |
| 0x0048 | `MSP_DATAFLASH_ERASE` | 2777 |
| 0x0057 | `MSP_OSD_CHAR_WRITE` | 2668 |
| 0x0079 | `MSP_NAV_STATUS` | 928 |
| 0x0082 | `MSP_BATTERY_STATE` | 1194 |
| 0x00A4 | `MSP_GPSSVINFO` | 939 |
| 0x00C9 | `MSP_SET_RAW_GPS` | 2783 |
| 0x1F01 | `MSP2_SENSOR_RANGEFINDER` | 4170 |
| 0x1F02 | `MSP2_SENSOR_OPTIC_FLOW` | 4176 |
| 0x1F03 | `MSP2_SENSOR_GPS` | 4182 |
| 0x1F04 | `MSP2_SENSOR_COMPASS` | 4188 |
| 0x1F05 | `MSP2_SENSOR_BAROMETER` | 4194 |
| 0x1F06 | `MSP2_SENSOR_AIRSPEED` | 4200 |
| 0x1F07 | `MSP2_SENSOR_HEADTRACKER` | 4206 |
| 0x201B | `MSP2_SET_BLACKBOX_CONFIG` | 2625 |
| 0x201C | `MSP2_INAV_TEMP_SENSOR_CONFIG` | 1648 |
| 0x201D | `MSP2_INAV_SET_TEMP_SENSOR_CONFIG` | 3250 |
| 0x2032 | `MSP2_INAV_OPFLOW_CALIBRATION` | 2606 |
| 0x2033 | `MSP2_INAV_FWUPDT_PREPARE` | 3270 |
| 0x2034 | `MSP2_INAV_FWUPDT_STORE` | 3275 |
| 0x2035 | `MSP2_INAV_FWUPDT_EXEC` | 3280 |
| 0x2036 | `MSP2_INAV_FWUPDT_ROLLBACK_PREPARE` | 3284 |
| 0x2037 | `MSP2_INAV_FWUPDT_ROLLBACK_EXEC` | 3289 |
| 0x2039 | `MSP2_INAV_SET_SAFEHOME` | 3295 |
| 0x2040 | `MSP2_INAV_ESC_RPM` | 1674 |
| 0x2041 | `MSP2_INAV_ESC_TELEM` | 1685 |
| 0x204A | `MSP2_INAV_FW_APPROACH` | 3935 |
| 0x204B | `MSP2_INAV_SET_FW_APPROACH` | 3314 |
| 0x2050 | `MSP2_INAV_GPS_UBLOX_COMMAND` | 3339 |
| 0x2100 | `MSP2_INAV_CUSTOM_OSD_ELEMENTS` | 1732 |
| 0x2101 | `MSP2_INAV_CUSTOM_OSD_ELEMENT` | 3908 |
| 0x2102 | `MSP2_INAV_SET_CUSTOM_OSD_ELEMENTS` | 3399 |

### Groups (descriptive, not a priority order)

| Group | Ids |
|---|---|
| Sensor-push messages | 0x1F01-0x1F07, 0x00C9, 0x00A4 |
| Firmware update / dataflash | 0x2033-0x2037, 0x0047, 0x0048 |
| Mission / waypoints | 0x0012, 0x0013 |
| OSD character and custom elements | 0x0057, 0x2100-0x2102 |
| Telemetry / ESC / approach | 0x2040, 0x2041, 0x204A, 0x204B |
| Misc configuration | 0x0079, 0x0082, 0x201B, 0x201C, 0x201D, 0x2032, 0x2039, 0x2050 |

## Implementation logic comparison (selected areas)

The criterion here is the logic, not the reply bytes: data model, where state
lives, which function owns an update, ordering, defaults and error behaviour.
Sizes are mentioned only where they follow from a different model.

| Area | iNav 8.0 logic | Project logic | Logical consequence |
|---|---|---|---|
| Motor profile model | Rules live in `mixerProfiles[profile].MotorMixers` (`flight/mixer_profile.h:25`); `loadPrimaryMotorMixer()` copies the active profile into `currentMixer` (`mixer.c:712-716`) | Rules live in a standalone `motorProfile` PG (`pg.c:40`); `mmixApply()` reads it directly (`mixer.c:330`) | no per-profile motor table; profile switching cannot change motors |
| Motor count | `computeMotorCount()` scans both profiles and stops at the first index where every profile has `throttle == 0` (`mixer.c:119-140`) | `motorMixerRuleCount()` scans the single table and stops at the first zero (`mixer.c:83-90`) | same stop rule, different source; `MSP2_INAV_MIXER` does not use either (see next row) |
| `MSP2_INAV_MIXER` motor count | writes the constant `MAX_SUPPORTED_MOTORS` (`fc_msp.c:1541`), because 0x1005 always dumps that many rows | writes the physical MOTOR slot count (`msp_fc.c:1117-1124`) | the field means "rows in 0x1005" in iNav and "wired motors" in the project |
| 0x1005 segments | first segment = active profile, second = `nextMixerProfileIndex`; zero encodes as `2000` (`fc_msp.c:599-611`) | first segment = the single `motorProfile`; second segment left zero (`msp_fc.c:1065-1076`) | second profile has no meaning in the project |
| 0x1006 write target | `primaryMotorMixerMutable(index)` of the active profile (`fc_msp.c:2291-2305`) | `motorProfile.mixer[index]` (`msp_fc.c:1317-1334`) | same wire layout, different owner |
| Servo rule loading | `loadCustomServoMixer()` builds `currentServoMixer[]`, sets `servoRuleCount`, resets each `servoSpeedLimitFilter` entry and stops at `rate == 0` (`servos.c:212-226`) | `loadCustomServoMixer()` only clears `s_rateLimit[]` (`mixer.c:90-96`); `mixerLoadTable()` recomputes the count on every apply (`mixer.c:71-81`) | no cached rule array; rate-limit state is cleared globally instead of per rule |
| Servo scaling | `servoComputeScalingFactors()` caches `scaleMin/scaleMax` per servo (`servos.c:147-150`), applied in `servoMixer()` (`:440-461`) | computed per apply from `servoParams` (`mixer.c:266-277`) | same formula, different lifetime |
| Output range | `computeServoCount()` caches `minServoIndex`/`maxServoIndex` once (`firstRun`, `servos.c:152-180`); `writeServos()` writes only that contiguous range (`:267-273`) | no min/max index; every servo slot is written (`rc_output.c:206-216`, `571-573`) | iNav skips leading/trailing unused channels, the project writes them at middle |
| Unarmed throttle | `servoMixer()` sets `motorConfig()->mincommand` on every target that has a throttle input (`servos.c:467-476`) | `rc_output.c` sets `TARGET_THROTTLE_ZERO_US` on the detected throttle slot only (`rc_output.c:559-565`) | different value source and different target set |
| Feature storage and set | `featureConfig` bitmask PG (`config/feature.h:22-26`); `featureSet()` edits the bitmap in place; `MSP_SET_FEATURE` clears, sets, then calls `rxUpdateRSSISource()` (`fc_msp.c:2861-2867`) | `feature_mask` parameter read/written through `paramGet/paramSet` on every call (`feature_map.c:74-88`); `featureApplyMask()` has no RSSI side effect (`msp_fc.c:1097-1098`) | state is a parameter, not a PG struct; missing post-set hook |
| OSD rendering | `osdDrawElement`-style dispatch covers the declared element set | `renderItem()` implements 14 of 159 (`osd.c`) | declared elements are not drawn |

## CLI commands

| Metric | Value |
|---|---|
| iNav 8.0 commands | 69 |
| Project commands | 70 |

### In iNav, absent from the project

`dfu_mode`, `flash_test`, `gpssats`, `qspi_flash_dump`, `qspi_flash_erase`,
`qspi_flash_info`, `qspi_flash_program`, `qspi_flash_test`, `softpwm`.

Several of these are QSPI-flash or target-hardware specific; the list records
their absence, not a requirement.

### In the project, absent from iNav 8.0

`calib`, `i2cread`, `i2cscan`, `mixer`, `mode`, `pitot`, `profile`,
`rateprofile`, `rx`, `sensors`.

These are project extensions. `mixer` is already recorded as an invented
command in `docs/fc/cli-issues.md` (CLI-008). `profile` and `rateprofile` use
iNav 7.1 names; iNav 8.0 exposes `control_profile`, `mixer_profile` and
`battery_profile` instead.

## Related records

| Area | Where |
|---|---|
| dump block coverage | `docs/fc/fix-list.md` OPEN-006..014 |
| Data-model debt and required order | `docs/fc/fix-list.md` "Alignment debt" |
| Existing MSP deviations (D2/D3/D5/D6/D11/D12) | `docs/fc/msp-conformance.md` |
| CLI deviations | `docs/fc/cli-issues.md` |

## Not verified

- Configurator-side behaviour for every missing command.
- Whether a missing command is needed by this bridge target.
- Wire lengths for the 34 missing ids; only their absence is established.
- Actual iNav 8.0 replies: no iNav runtime or SITL capture exists here.
- Actual local replies: no archived `msp_probe.py sweep` output exists here.
- Every size in the implementation table is source-derived, not measured.
