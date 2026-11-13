# GNSS acceptance tests

Purpose: turn `gnss-requirements-inventory.md` rows into executable checks.
Production code is not modified to make these pass; a test may only be changed
with new iNav evidence.

## Run

```bash
cmake --build test/build -j
(cd test/build && ctest --output-on-failure)
(cd test/build && ctest -R 'test_gnss_solution|test_gnss_uart|test_nmea|test_crsf_telem|test_msp_fc|test_console' --output-on-failure)
```

Result on 2026-11-13: full suite `100% tests passed, 0 tests failed out of 96`;
targeted suite `6/6` passed. Evidence:
`docs/fc/evidence/GNSS/rework/2026-11-13-host-tests.txt`.

Bench is **用户确认部分通过（2026-11-13）**: GNSS communication, MSP and CLI
work on the board; no raw capture was attached. Host PASS is not full bench
validation; the remaining consumer surfaces were not individually bench-tested.

## Rework result (2026-11-13)

A2 was withdrawn on 2026-11-13: `gps_nmea.c:294-303` sets one rate per protocol
restart, not eight. The per-restart behavior is already covered by
`test_nmea_autobaud_cycles_all_rates`,
`test_nmea_autobaud_settles_before_reading`, and
`test_nmea_autobaud_ignores_auto_baud_max`. The false one-restart test was
removed; no production behavior is being changed for it.

| # | Requirement | iNav evidence | Test | Result (2026-11-13) |
|---|---|---|---|---|
| A1 | GPS boot delay hides communication for 3000 ms | `io/gps.c:528-536`, `gps_private.h:31` | `test_gnss_solution::test_acceptance_boot_delay_hides_communication` | PASS |
| A3 | GGA does not set time; RMC owns date/time | `io/gps_nmea.c:134-135` | `test_nmea::test_acceptance_gga_does_not_set_time` | PASS |
| A4 | Any checksum-valid NMEA frame increments packetCount | `io/gps_nmea.c:199` | `test_nmea::test_acceptance_vtg_still_counts_as_packet` | PASS |
| A5 | CRSF GPS frame is sent when GPS feature is on, even without fix | `telemetry/crsf.c:471-476,508-511` | `test_crsf_telem::test_acceptance_gps_frame_without_fix_is_still_sent` | PASS |
| A6 | `MSP_SET_RAW_GPS` does not write hdop | `fc/fc_msp.c:2783-2810` | `test_msp_fc::test_acceptance_set_raw_gps_preserves_hdop` | PASS |
| A7 | HITL fix=0 preserves validVelNE/D/EPE | `fc/fc_msp.c:4021-4023` | `test_msp_fc::test_acceptance_hitl_no_fix_keeps_valid_flags` | PASS |
| A8 | `gpssats` is a real iNav CLI command | `fc/cli.c:4825` | `test_console::test_acceptance_gpssats_is_registered` | PASS |

Targeted command:
`ctest -R 'test_gnss_solution|test_gnss_uart|test_nmea|test_crsf_telem|test_msp_fc|test_console'`
→ `100% tests passed, 0 tests failed out of 6`.

## Resolved pending acceptance (host)

All rows below are host PASS; the bench column stays **未执行** because no
receiver was attached.

| Requirement | iNav evidence | Test | Status |
|---|---|---|---|
| `gpspassthrough` hands the CLI port to the GPS stream for the rest of the boot (no exit path; reboot only) | `fc/cli.c:3433-3438`, `io/gps.c:605-640` | `test_console::test_gpspassthrough_starts_task_and_stops_console`, `test_console::test_gpspassthrough_unavailable_when_port_closed`, `test_console::test_gpspassthrough_unavailable_when_task_start_fails`, `test_console::test_gps_passthrough_step_forwards_one_byte_each_way` | host PASS. Architecture difference: independent FreeRTOS task with `while(1)`, no exit path and no `\r`/prompt (iNav blocks the CLI task; the control slot cannot block). Task model is documented as a deviation. |
| `gpssats` prints the UBX satellite table | `fc/cli.c:4825` | `test_console::test_acceptance_gpssats_is_registered`, `test_console::test_gpssats_rejects_non_ublox`, `test_console::test_gpssats_rejects_closed_port`, `test_console::test_gpssats_empty_table_prints_header_only`, `test_console::test_gpssats_prints_two_entries_in_inav_format` | host PASS |
| UBX `configureGNSS` omits unsupported constellation blocks | `io/gps_ublox.c:323-405` | `test_ubx_cfg::test_gnss_payload_gates_on_capability_and_parameter`, `test_ubx_cfg::test_gnss10_payload_is_twelve_keys`, `test_ubx_parse::test_mon_ver_identifies_m9_and_capabilities` | host PASS |
| CRSF GPS altitude uses estimated position Z | `telemetry/crsf.c:217` | `test_crsf_telem::test_service_uses_estimated_position_altitude` | host PASS |
| OSD GPS elements | `io/osd.c:1856,1876,1913,1917,2111` | `test_osd::test_gps_sats_zero_no_alert`, `test_osd::test_gps_sats_seven_rendered`, `test_osd::test_gps_sats_hw_unavailable_no_fix_shows_alert`, `test_osd::test_gps_speed_metric_kmh`, `test_osd::test_gps_lat_coordinate_bytes`, `test_osd::test_gps_lon_coordinate_bytes`, `test_osd::test_gps_hdop_centi_bytes` | host PASS |
| LED GPS layer follows sats/fix | `io/ledstrip.c:640-660` | `test_led_strip::test_effect_gps_layer_active_without_communication`, `test_led_strip::test_effect_gps_layer_no_satellites`, `test_led_strip::test_effect_gps_layer_no_lock`, `test_led_strip::test_effect_gps_layer_locked` | host PASS |
| Arming prompt/blockers for GPS fix | `fc/fc_core.c:597-601`, `navigation/navigation.c:4480`, `fc/cli.c:4049-4056` | `test_nav::test_arming_blocked_by_configured_nav_mode`, `test_nav::test_arming_blocker_mask_nav_mode_without_fix`, `test_nav::test_arming_blocker_mask_clears_after_recovery`, `test_console::test_status_reports_waiting_for_gps_fix` | host PASS |
| Failsafe GPS context (fix + home + min distance) | `flight/failsafe.c:363-367` | `test_failsafe::test_min_distance_requires_gps_fix_and_home`, `test_failsafe::test_gps_context_is_cleared_by_init` | host PASS |

Consumer-level detail is in `docs/fc/gnss-consumer-acceptance.md`.

## Rules

1. A failing acceptance test is evidence, not a defect in the test.
2. Tests encode iNav behavior, not the current plan text.
3. No production change is accepted unless it makes an existing acceptance
   test pass without weakening the assertion.
4. New inventory rows must arrive with either a test ID or a pending reason.
5. Host PASS does not imply bench validation; bench rows stay "未执行" until a
   receiver is attached and a capture exists.
