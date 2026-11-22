# GNSS iNav 8.0 conformance matrix

Status: **host-tested; bench partially user-confirmed; S3 build PASS (runtime not validated)**.

- Host: full `ctest` 96/96 PASS; targeted acceptance suite 6/6 PASS.
- C6: build PASS (`build_fc`, `sensor_converter.bin`).
- S3: build **PASS** — `sensor_converter.bin` 0x90dc0 bytes, 0x6f240 (43%)
  free in the 0x100000 app partition; runtime/bench not validated.
- Bench: **用户确认部分通过（2026-11-13）** — GNSS 通讯、MSP、CLI 正常；无原始串口/MSP 捕获。OSD/LED/arming/failsafe/CRSF/IBUS/logic 与 UBX 细节未验证。Host PASS 不等于完整台架验证。
- A2 was withdrawn on 2026-11-13; see `gnss-acceptance-tests.md`.
- Evidence: `docs/fc/evidence/GNSS/rework/2026-11-13-host-tests.txt`.

Reference firmware: iNav 8.0.0 at `/home/felix/Downloads/inav`.

## 1. Observable surfaces

| Surface | Scenario | Expected wire/text | Test / evidence |
|---|---|---|---|
| MSP 106 `MSP_RAW_GPS` | 3D fix | fixType, sats, lat/lon, alt m, speed, **courseCdeg/10**, hdop | `test_msp_fc::test_raw_gps_payload` |
| MSP 106 | no fix | current published values kept, no zero frame | `test_msp_fc::test_raw_gps_without_fix_keeps_published_values` |
| MSP 107 `MSP_COMP_GPS` | home vector | 5 B: metres, whole degrees, heartbeat | `test_msp_fc::test_comp_gps_payload` |
| MSP 164 `MSP_GPSSVINFO` | hdop 250 | 5 B `{1,0,0,2,2}` | `test_msp_fc::test_gps_svinfo_payload` |
| MSP 166 `MSP_GPSSTATISTICS` | 3 packets, 1 error, dt 100 | 20 B counters + hdop/eph/epv | `test_msp_fc::test_gps_statistics_payload` |
| MSP 201 `MSP_SET_RAW_GPS` | 14 B | alt mm = 1000×m, eph/epv 100, flags false | `test_msp_fc::test_set_raw_gps_payload` |
| MSP 201 | 13/15 B | ERROR | `test_msp_fc::test_set_raw_gps_payload` |
| MSP 0x2003 `MSP2_INAV_MISC` | defaults | `[10]=provider`, `[11]=0`, `[12]=sbasMode(6)` | `test_msp_fc::test_inav_misc_payload` |
| MSP 0x2050 GPS UBX command | 8 B, UBLOX, port ready | payload forwarded verbatim | `test_msp_fc::test_gps_ublox_command_gates` |
| MSP 0x2050 | short / NMEA / port down | ERROR | `test_msp_fc::test_gps_ublox_command_gates` |
| MSP 0x1F03 sensor GPS | 52 B fix 3/2/0 | 3→2D internals, course 9000, speed 500, eph 180/epv 200 | `test_gps_msp` |
| CLI `get gps_*` | 11 params | `name = value` + `Allowed values/range` | `test_console::test_gps_get_text_matches_inav` |
| CLI `set` | SEA / 921600 / provider 4 | 5 / 7 / `### ERROR` | `test_console::test_gps_set_names_and_bounds` |
| NMEA GGA | GP/GN only, quality 2 | fixType 2, hdop×100, eph=epv=hdop×2, validEPE false | `test_nmea` |
| NMEA GGA | quality 0 | fixType 0, precision/llh kept, satellites updated | `test_nmea` |
| NMEA RMC | date/time `.50` | millis 680, `(time&100)*10`, validTime | `test_nmea::test_rmc_millis_and_date_time` |
| NMEA RMC | status V | fixType unchanged, speed/course/date updated | `test_nmea::test_rmc_status_v_keeps_fix` |
| NMEA VTG | any | ignored as a state source, but still counted | `test_nmea::test_vtg_is_ignored`, `test_nmea::test_acceptance_vtg_still_counts_as_packet` |
| NMEA timeout | 1000 ms | invalid after 1000 ms | `test_nmea::test_timeout_invalidates_after_one_second` |
| NMEA autobaud | 8 steps | 115200,57600,38400,19200,9600,230400,460800,921600; 100 ms settle | `test_gnss_uart` |
| NMEA provider | port traffic | TX = 0 bytes | `test_gnss_uart::test_nmea_restart_sends_no_bytes` |
| Provider dispatch | UBLOX/NMEA/MSP/FAKE | parser gating, no double feed | `test_gnss_uart::test_dispatch_provider_gating` |
| UBX frame core | MON-VER/unknown/bad CRC/1033 B | packet/error counters, resync | `test_ubx_parse` |
| UBX NAV | PVT/POSLLH/SOL/VELNED/TIMEUTC | cm/s, cdeg, hdop raw, valid flags | `test_ubx_parse` |
| UBX MON-VER | M9 + extensions | hw 900, GAL/BDS/GLO, PROTVER 27.11 | `test_ubx_parse::test_mon_ver_identifies_m9_and_capabilities` |
| UBX config | >23.1 VALSET | 2/5/7-key groups, VALSET rate, SBAS 0x16 | `test_ubx_cfg::test_valset_sequence_has_five_groups` |
| UBX config | M8 | 6 NMEA (last VGS 0x05) + 8 UBX CFG-MSG | `test_ubx_cfg::test_m8_sequence_uses_six_nmea_and_eight_ubx_frames` |
| UBX config | old | 6+6 CFG-MSG, 5 Hz, nav_hz→10 | `test_ubx_cfg::test_old_sequence_omits_m9_and_gnss_steps` |
| UBX config | RATE NAK | 5 Hz fallback frame | `test_ubx_cfg::test_rate_nak_falls_back_to_five_hz` |
| UBX config | GNSS NAK | 3 bool params reset | `test_ubx_cfg::test_gnss_nak_resets_constellation_params` |
| UBX autobaud | max 5/4/7, off | target-baud PUBX, bounded rates | `test_gnss_uart` UBX autobaud cases |
| FAKE provider | injection | hdop 100/9999, eph/epv 100, last wins | `test_gps_fake` |
| FAKE provider | published fixType drives hdop; `validTime >= 3` dead branch | published-state semantics | `test_gps_fake::test_published_fix_selects_hdop`, `test_gps_fake::test_time_copies_every_field`, `test_gps_fake::test_time_null_inherits_published_valid_time` |
| HITL GPS | fix 2 / fix 0 | pipeline publish, fix0 keeps llh | `test_msp_fc::test_simulator_injects_gps_fix`, `test_msp_fc::test_simulator_gps_course_normalizes_and_invalid_injects` |
| Storage | GPS block version | v2 kept, mismatch reset+count | `test_storage`, `test_pg` |

## 1.1 Acceptance rows (A1, A3–A8)

| ID | Requirement | iNav evidence | Test | Status |
|---|---|---|---|---|
| A1 | GPS boot delay hides communication for 3000 ms | `io/gps.c:528-536`, `gps_private.h:31` | `test_gnss_solution::test_acceptance_boot_delay_hides_communication` | PASS (host) |
| A3 | GGA does not set time; RMC owns date/time | `io/gps_nmea.c:134-135` | `test_nmea::test_acceptance_gga_does_not_set_time` | PASS (host) |
| A4 | Any checksum-valid NMEA frame increments packetCount | `io/gps_nmea.c:199` | `test_nmea::test_acceptance_vtg_still_counts_as_packet` | PASS (host) |
| A5 | CRSF GPS frame is sent when GPS feature is on, even without fix | `telemetry/crsf.c:471-476,508-511` | `test_crsf_telem::test_acceptance_gps_frame_without_fix_is_still_sent` | PASS (host) |
| A6 | `MSP_SET_RAW_GPS` does not write hdop | `fc/fc_msp.c:2783-2810` | `test_msp_fc::test_acceptance_set_raw_gps_preserves_hdop` | PASS (host) |
| A7 | HITL fix=0 preserves validVelNE/D/EPE | `fc/fc_msp.c:4021-4023` | `test_msp_fc::test_acceptance_hitl_no_fix_keeps_valid_flags` | PASS (host) |
| A8 | `gpssats` is a real iNav CLI command | `fc/cli.c:4825` | `test_console::test_acceptance_gpssats_is_registered` | PASS (host) |
| A2 | autobaud per protocol restart (withdrawn) | `io/gps_nmea.c:294-303` | `test_nmea::test_nmea_autobaud_cycles_all_rates` et al. | 撤回；不是失败项 |

## 1.2 T24 — UBX capability and satellite table

| Requirement | Evidence | Test | Status |
|---|---|---|---|
| `ubxCfgBuildGnss` capability mask gates constellation blocks | `io/gps_ublox.c:323-405`; `main/nav/ubx_cfg.c` | `test_ubx_cfg::test_gnss_payload_gates_on_capability_and_parameter` | PASS (host) |
| VALSET block count (`out[3]`) and 2/5/7-key groups | `main/nav/ubx_cfg.c:360` | `test_ubx_cfg::test_valset_sequence_has_five_groups` | PASS (host) |
| M10 12-key GNSS payload | `main/nav/ubx_cfg.c` | `test_ubx_cfg::test_gnss10_payload_is_twelve_keys` | PASS (host) |
| Runtime MON-GNSS poll when hw version is known | `io/gps_ublox.c`; `main/nav/ubx_cfg.c` | `test_ubx_cfg::test_runtime_poll_known_version_uses_mon_gnss` | PASS (host) |
| Runtime MON-VER then MON-GNSS when version is unknown; timeout path | `io/gps_ublox.c:1220-1240` | `test_ubx_cfg::test_runtime_poll_unknown_version_polls_ver_then_gnss`, `test_ubx_cfg::test_runtime_poll_unknown_version_times_out_mon_ver` | PASS (host) |
| 64-slot NAV-SIG priority and truncation | `io/gps_ublox.c` | `test_ubx_parse::test_nav_sig_table_fields`, `test_ubx_parse::test_nav_sig_is_priority_over_nav_sat`, `test_ubx_parse::test_nav_sig_truncates_at_capacity` | PASS (host) |
| 64-slot NAV-SAT fallback and truncation | `io/gps_ublox.c` | `test_ubx_parse::test_nav_sat_fallback_mapping`, `test_ubx_parse::test_nav_sat_truncates_at_capacity` | PASS (host) |
| Satellite table reset/replacement and safety | `io/gps_ublox.c` | `test_ubx_parse::test_new_satellite_table_clears_old_entries`, `test_ubx_parse::test_satellite_clear_and_parser_reset`, `test_ubx_parse::test_satellite_short_payloads_are_safe`, `test_ubx_parse::test_satellite_frames_do_not_change_fix` | PASS (host) |

## 1.3 T25 — CLI command surface

| Requirement | Evidence | Test | Status |
|---|---|---|---|
| `gpspassthrough` is an independent FreeRTOS task with `while(1)`, no exit, no `\r`/prompt | `fc/cli.c:3433-3438`, `io/gps.c:605-640` | `test_console::test_gpspassthrough_starts_task_and_stops_console`, `test_console::test_gps_passthrough_step_forwards_one_byte_each_way` | PASS (host); task-model deviation |
| `gpspassthrough` unavailable when port closed or task start fails | same | `test_console::test_gpspassthrough_unavailable_when_port_closed`, `test_console::test_gpspassthrough_unavailable_when_task_start_fails` | PASS (host) |
| `gpssats` is a real command, UBX-only, prints iNav table | `fc/cli.c:4825` | `test_console::test_acceptance_gpssats_is_registered`, `test_console::test_gpssats_rejects_non_ublox`, `test_console::test_gpssats_rejects_closed_port`, `test_console::test_gpssats_empty_table_prints_header_only`, `test_console::test_gpssats_prints_two_entries_in_inav_format` | PASS (host) |

## 1.4 T26 — Consumer surfaces

| Consumer | Scenario | iNav evidence | Test | Status |
|---|---|---|---|---|
| Position estimator | fix update, loss/timeout, recovery | `navigation/navigation_pos_estimator.c:183-192` | `test_position::test_no_fix_keeps_position`, `test_position::test_stale_fix_keeps_position`, `test_nav::test_gnss_loss_timeout_and_recovery` | PASS (host) |
| Navigation / RTH | `GPS_FIX_HOME`, invalid-fix hold, landing | `navigation/navigation.c:1431,1495` | `test_nav::test_rth_entry_and_arrival`, `test_nav::test_invalid_fix_holds_state_and_invalidates_output`, `test_nav::test_rth_landing_always_enters_landing_phase` | PASS (host) |
| Failsafe | fix+home+min-distance; context reset | `flight/failsafe.c:363-367` | `test_failsafe::test_min_distance_requires_gps_fix_and_home`, `test_failsafe::test_gps_context_is_cleared_by_init` | PASS (host) |
| Arming / CLI | GPS fix beeper, nav blocker, waiting-for-fix text | `fc/fc_core.c:597-601`, `navigation/navigation.c:4459,4480`, `fc/cli.c:4049-4056` | `test_nav::test_arming_blocker_mask_nav_mode_without_fix`, `test_nav::test_arming_blocker_mask_clears_after_recovery`, `test_console::test_status_reports_waiting_for_gps_fix` | PASS (host) |
| CRSF | frame without fix, estimated Z, feature off | `telemetry/crsf.c:208-219,471-476` | `test_crsf_telem::test_acceptance_gps_frame_without_fix_is_still_sent`, `test_crsf_telem::test_service_uses_estimated_position_altitude`, `test_crsf_telem::test_feature_gps_off_suppresses_gps_slot` | PASS (host) |
| IBUS | fix 0/2D/3D, sats/home/HDOP, no communication | `telemetry/ibus_shared.c:141-149,234-242` | `test_ibus_telemetry::test_status_packs_mode_sats_fix_home_hdop`, `test_ibus_telemetry::test_no_communication_zeroes_fix_and_gnss_fields`, `test_ibus_telemetry::test_communication_with_2d_fix_reports_fix_two`, `test_ibus_telemetry::test_communication_with_3d_fix_reports_fix_three` | PASS (host) |
| MSP | raw/comp/svinfo/statistics/set-raw/0x2050/status | `fc/fc_msp.c:912-930,2783-2810,4021-4023` | `test_msp_fc::test_acceptance_set_raw_gps_preserves_hdop`, `test_msp_fc::test_gps_ublox_command_gates`, `test_msp_fc::test_sensor_status_gps_unavailable_after_timeouts` | PASS (host) |
| OSD | sats/speed/lat/lon/hdop elements | `io/osd.c:1856,1876,1913,1917,2111` | `test_osd::test_gps_sats_seven_rendered`, `test_osd::test_gps_sats_hw_unavailable_no_fix_shows_alert`, `test_osd::test_gps_lat_coordinate_bytes`, `test_osd::test_gps_hdop_centi_bytes` | PASS (host) |
| LED | GPS layer: no comm/no sats/no lock/locked | `io/ledstrip.c:640-660` | `test_led_strip::test_effect_gps_layer_active_without_communication`, `test_led_strip::test_effect_gps_layer_no_satellites`, `test_led_strip::test_effect_gps_layer_no_lock`, `test_led_strip::test_effect_gps_layer_locked` | PASS (host) |
| Wind estimator | needs GPS heading/valid velocity; timeout and recovery | `flight/wind_estimator.c:90-100` | `test_wind_estimator::test_estimator_ignores_missing_fix`, `test_wind_estimator::test_estimator_rejects_timeout_fix_and_recovers` | PASS (host) |
| Servo autotrim | continuous mode requires valid GPS heading | `flight/servos.c:612` | `test_servo_autotrim::test_continuous_requires_gps_fix_and_recovers` | PASS (host) |
| Logic conditions | GPS sats, home distance, trip distance unsupported | `programming/logic_condition.c:658,662,690` | `test_logic_conditions::test_flight_gps_sats_operand`, `test_logic_conditions::test_flight_home_distance_operand`, `test_logic_conditions::test_flight_trip_distance_is_unsupported` | PASS (host) / N/A for trip |
| Fixed-wing launch | GPS heading/ground speed launch input | `navigation/navigation_fw_launch.c:428` | — | N/A (no GPS consumer) |
| `TRIP_DISTANCE` | odometer trip distance | `programming/logic_condition.c:662` | `test_logic_conditions::test_flight_trip_distance_is_unsupported` | N/A (odometer out of scope) |

Full consumer mapping: `docs/fc/gnss-consumer-acceptance.md`.

## 2. Final gates

| Gate | Result |
|---|---|
| host `ctest` | **PASS** — `100% tests passed, 0 tests failed out of 96` (`docs/fc/evidence/GNSS/rework/2026-11-13-host-tests.txt`) |
| targeted acceptance suite (6 tests: gnss_solution, gnss_uart, nmea, crsf_telem, msp_fc, console) | **PASS** — 6/6 |
| C6 build `build_fc` | **PASS** — `Project build complete.`; `sensor_converter.bin` built |
| S3 build `build_s3` | **PASS** — `sensor_converter.bin` 0x90dc0 bytes, 0x6f240 (43%) free; runtime not validated |
| `tools/param_inav_index_check.py` | **PASS** — 282 rows, unique, names known to settings.yaml, round-trip clean |
| `tools/verify.sh` | **FAIL (exit 1)** — only non-GNSS `check_fixed` float/double in `main/sensors` and pi outside units (`msp_sensor.c` pitot/MSP sensor); host ctest PASS |
| Bench | **用户确认部分通过（2026-11-13）** — GNSS 通讯、MSP、CLI 正常；无原始 capture；其余消费面未验证 |
| `grep -rn UBLOX7 main/ test/` | remaining hits are `UBX_HW_VERSION_M7` (u-blox hardware version), not the removed `GPS_PROVIDER_UBLOX7` |

## 3. "iNav 8.0.0" audit (GPS scope)

GPS-related hits: `main/nav/nmea.c` was updated in T6 to cite
`iNav 8.0 src/main/io/gps_nmea.c`. No GPS file cites the legacy tree.
`docs/archive/fc/inav-provenance-audit.md` GPS rows were re-checked against iNav 8.0.0
on 2026-11-13; non-GPS legacy history is retained unchanged.

Non-GPS hits retained verbatim (outside this plan's scope):

| File:line | Context |
|---|---|
| `main/config/pg.h:9` | generic PG_DECLARE provenance |
| `main/config/pg.h:175` | storage block id 57 note |
| `main/protocol/msp/msp_fc.c:273` | rate wire limits |
| `main/protocol/msp/msp_fc.c:2220` | generic MSP writer provenance |
| `main/protocol/msp/msp_fc.c:2274` | airspeed field note |
| `main/protocol/msp/msp_fc.c:5124` | PID/ez_tune payload |
| `main/protocol/msp/msp_fc.c:5574` | rcRate8 legacy note |

## 4. Four-dimensional audit / overdesign audit

Scope: symbols and branches added by the T19–T29 rework. Classification uses
the `engineering-rules.md` definitions: 实现 / 偏差 / 发明 / 过度设计.
All entries map to a plan task or acceptance ID; there is no unowned symbol.

| Symbol / branch | Requirement | Class | Note |
|---|---|---|---|
| `GNSS_BOOT_DELAY_MS` | A1 / T20 | 偏差 | 3000 ms value matches iNav `GPS_BOOT_DELAY`; applies on every boot because this project has no `isMPUSoftReset()` equivalent. |
| `gnssSolutionHwStatus` | T20 | 实现 | iNav `diagnostics.c:178-196`; feature-off→0, communication→1, timeouts>4→2; UNHEALTHY(3) unreachable as in iNav `gps.c:642-645`. |
| `navArmingBlockerMask` | T26 | 实现 | iNav `navigation.c:4462-4481`; yaw-high bypass is the iNav default `ALLOW_BYPASS`. |
| `NAV_ARMING_BLOCKER_MISSING_GPS_FIX` | T26 | 实现 | Bit for the existing nav arming blocker; same token as iNav. |
| `failsafeGpsContext_t` / `failsafeSetGpsContext` | T26 | 实现 | Internal injection seam required by T26; iNav reads the same inputs from globals. No new behavior. |
| `halTaskStart` | T25 | 实现 | Platform seam mandated by T25; `main/` stays free of FreeRTOS headers. |
| `halTaskFn_t` | T25 | 实现 | Type for the same platform seam. |
| `cliPassthroughIo_t` | T25 | 实现 | Plan-mandated read/write callback pair for the passthrough task and its single-step test seam. |
| `gnssUartReadRaw` | T25 | 实现 | Direct ring read for the passthrough owner; normal reads return 0 while active. |
| `gnssUartSetPassthrough` | T25 | 偏差 | Only sets the flag; no clear/restore path, matching the "reboot only" task model. |
| `gnssUartPassthroughActive` | T25 | 实现 | Query used by `uartReadGNSS()` to stop stealing ring bytes. |
| `gnssPassthroughStart` | T25 | 偏差 | Independent FreeRTOS task with `while(1)`; iNav blocks the CLI task. No exit path; reboot only. |
| `GNSS_UBX_MAX_SATELLITES` | T24 | 实现 | 64 = iNav `UBLOX_MAX_SIGNALS`. |
| `gnssUbxSatellite_t` | T24 | 实现 | Field set matches iNav 16-byte NAV-SIG entry. |
| `gnssUbxSatelliteCount` / `gnssUbxGetSatellite` / `gnssUbxSatellitesClear` | T24 | 实现 | Fixed 64 slots; empty slot Get=false; NAV-SIG priority, NAV-SAT fallback, clear on new table. |
| `ubxCfgBuildGnss` `supportedMask` argument | T24 | 实现 | iNav `gps_ublox.c:323-407`; SBAS always generated, GAL/BEO/GLO only when capability bit and parameter are set. |
| `ubxCfgBuildGnss10` | T24 | 实现 | M10 12-key VALSET, iNav `gps_ublox.c:413-441`; no capability gate on this path. |
| OSD GPS helpers/symbols (`SYM_LAT/LON/SAT_L/R/HDP_L/R/ALERT/ZERO_HALF_LEADING_DOT`, coordinate/HDOP formatters) | T26 | 偏差 | `coordinate_digits` fixed at 9; SATS alert has no `TEXT_ATTRIBUTES_ADD_BLINK` attribute. Other glyphs/formatting follow iNav `osd.c`. |
| Logic `FLIGHT_HOME_DISTANCE` / `FLIGHT_GPS_SATS` | T26 | 实现 | iNav `logic_condition.c:658,690`; trip distance stays N/A. |
| IBUS `hasCommunication` gate | T26 | 实现 | iNav `ibus_shared.c:141-149,234-242`; no communication zeroes GNSS fields, communication without fix keeps sats/home/HDOP. |

Result: **no 发明 and no 过度设计 rows remain** in this symbol set. The five
deviations in §4.1 are the complete deviation set; affected symbol rows above
are marked 偏差.

### 4.1 Recorded deviations

| Deviation | Requirement | iNav evidence | Why retained |
|---|---|---|---|
| Dedicated passthrough task, no exit path | T25 | `fc/cli.c:3433-3438`, `io/gps.c:605-640` | The control slot cannot block; the task runs `while(1)` and only reboot ends it. |
| Boot delay applies on all boots (no `isMPUSoftReset`) | A1 / T20 | `io/gps.c:528-536`, `gps_private.h:31` | This project has no soft-reset concept; the 3000 ms window starts at `platformMillis()==0`. |
| Boot-delay gate is inside `gnssSolutionPublish()` | A1 / T20 | `io/gps.c:528-536`; `fc/fc_msp.c:2783-2810,4015-4026` | iNav gates only `gpsUpdate()`; this project also suppresses `MSP_SET_RAW_GPS`/HITL publishes until 3000 ms because the gate is at the single publish entry. Accepted to keep one writer; host tests run at 3000 ms. |
| OSD `coordinate_digits` fixed 9 | T26 | `fc/settings.yaml:3758-3763` | iNav default is 9 but configurable; this project does not expose the setting. |
| FAKE `validTime >= 3` dead branch | T29 | `io/gps_fake.c:94` | Published fixType encoding is 0/1/2, so the iNav literal condition is never true; kept verbatim instead of changing it to `>=2`. |
| OSD `OSD_GPS_SATS` alert has no blink attribute | T26 | `io/osd.c:1856-1867` | The alert glyph path does not set `TEXT_ATTRIBUTES_ADD_BLINK`. |

These are host-level audit results; the user separately confirmed (2026-11-13)
that GNSS communication, MSP and CLI work on the board. No raw capture was
attached, and the remaining consumer surfaces plus S3 runtime are not validated.
The S3 build is **PASS** (0x90dc0 bytes, 43% free). This section does not claim
full bench validation.
