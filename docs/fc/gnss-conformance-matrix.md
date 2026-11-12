# GNSS iNav 8.0 conformance matrix

Status: implemented, host-tested. Bench validation is **not executed** (no
receiver attached during this run); see `docs/fc/evidence/GNSS/`.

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
| NMEA VTG | any | ignored | `test_nmea::test_vtg_is_ignored` |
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
| HITL GPS | fix 2 / fix 0 | pipeline publish, fix0 keeps llh | `test_msp_fc::test_simulator_injects_gps_fix`, `..._invalid_injects` |
| Storage | GPS block version | v2 kept, mismatch reset+count | `test_storage`, `test_pg` |

## 2. Final gates

| Gate | Result |
|---|---|
| host `ctest` | 96/96 pass (`docs/fc/evidence/GNSS/verification-2026-11-13.txt`) |
| C6 build `build_fc` | pass |
| S3 build `build_s3` | pass |
| `tools/param_inav_index_check.py` | 282 rows, clean |
| `tools/verify.sh` | FAIL: only `check_fixed` float/double and pi-outside-units (pitot/MSP sensor, non-GNSS); host ctest PASS |
| `grep -rn UBLOX7 main/ test/` | remaining hits are `UBX_HW_VERSION_M7` (u-blox hardware version), not the removed `GPS_PROVIDER_UBLOX7` |

## 3. "iNav 6.0" audit (GPS scope)

GPS-related hits: `main/nav/nmea.c` was updated in T6 to cite
`iNav 8.0 src/main/io/gps_nmea.c`. No GPS file cites 6.0.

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
