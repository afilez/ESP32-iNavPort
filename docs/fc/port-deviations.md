# Port deviation register

This register is the plan gate for `docs/fc/inav-port-scheme.md` §1: every
hardware-forced substitution of an INAV source must carry its reason and the
test that demonstrates equivalence, and the gate refuses to close while a
recorded deviation has no test. A row with `none` is an alignment, not a
deviation, and must not invent a reason. Status is `pending` until the item is
ported and its tests pass, then `implemented`.

| Item | Deviation | Hardware reason | Equivalence test | Settings groups | Status |
|---|---|---|---|---|---|
| P1 | none | - | - | - | pending |
| P2 | voltage sample comes from the `vbat_meter_type` source switch (ESC telemetry via `ibusEscGetVoltage`, otherwise 0) and the HIL vbat instead of `getVBatSample()` under `USE_ADC`; the 40 ms `VBATT_STABLE_DELAY` is non-blocking (detection instant recorded, filter reset to the fresh sample on the first 50 Hz tick at or after 40 ms) instead of `delay(VBATT_STABLE_DELAY)`; the `beeper(BEEPER_BAT_LOW/BEEPER_BAT_CRIT_LOW)` calls at `battery.c:433-443` are omitted; the cell count and four cell thresholds are owned by the ordinary parameters `bat_cells`, `vbat_cell_detect_voltage`, `vbat_max_cell_voltage`, `vbat_min_cell_voltage`, `vbat_warning_cell_voltage` and the capacity triple by `batteryProfiles[].capacity.*`, with `capacity.unit` as the single unit owner (iNav keeps them in `batteryProfile_t` behind `USE_ADC` / `batteryMetersConfig`) | no ADC driver/HAL and no beeper subsystem in this firmware; the `batteryProfile_t` voltage section is ADC-gated; the battery task must not block the 50 Hz scheduler slot | `test_battery`: `test_pt1_filter_matches_inav_formula`, `test_hil_vbat_overrides_source_unfiltered`, `test_hil_vbat_ignored_without_simulate_flag`, `test_esc_source_fresh_and_stale`, `test_cell_count_from_injected_voltage`, `test_configured_cell_count_overrides_detection`, `test_thresholds_follow_parameters`, `test_voltage_state_hysteresis`, `test_no_pack_reports_zero_cells`, `test_capacity_thresholds_require_all_conditions`; `test_msp_fc`: `test_set_inav_battery_config_persists`, `test_set_inav_misc_persists_throttle_range` | - | implemented |
| P3 | none | - | - | - | pending |
| P4 | integrator unit conversion: `pidState_t.integ` is Q16.16 in the control-law units whose full authority is `pidState_t.limit`, while iNav `getAxisIterm()`/`errorGyroIf` already lives in the +-500 mixer domain; `pidItermToMixerUnits()`/`pidMixerUnitsToIterm()` are the single conversion, so the 5-unit autotrim step is 1 % of authority in both. The two 1 Hz PT1 filters also run in Q16.16 because `main/control` forbids float | fixed-point control contract (`docs/fc/components/o1-pid.md`) | `test_pid`: `test_iterm_mixer_unit_conversion_is_the_full_scale` (full authority reads 500 in both domains, so the same error trace yields the same 5-unit step); the filter is exercised by `test_servo_autotrim`: `test_rotation_limit_parameter_owns_the_gate` | - | implemented |
| P5 | PIFF rate controller and angle outer loop evaluated in fixed point instead of float; the level PT1 (fw_i_level) uses integer alpha = x / (1 + x) with x = 2*pi*f*dt; fw_level_pitch_gain is registered for the AUTO LEVEL TRIM port (task 6.2) and is not read by this task; storage v26 keeps v19..v25 blobs loadable: the v25 parameter payload is re-indexed around the twelve removed pid_* rows and a 168-byte PG 14 record migrates its multicopter gains into bank_mc | fixed-point control contract (`docs/fc/components/o1-pid.md`) | `test_pid`: `test_level_target_maps_full_stick_to_the_inclination`, `test_level_rate_target_matches_the_float_reference`, `test_level_rate_target_clamps_at_the_rate_profile_authority`, `test_level_pt1_matches_the_alpha_and_converges`, `test_horizon_magnitude_follows_the_transition_point`, `test_horizon_blend_endpoints_and_midpoint`; `test_control`: `test_piff_angle_mode_uses_the_level_controller`, `test_pid_store_and_snapshot_follow_the_selected_bank`; `test_storage`: `test_v20_blob_without_osd_block_loads`, `test_v21_blob_loads_unchanged`, `test_v22_blob_loads_with_rc_controls_defaults`, `test_v23_blob_loads_with_an_empty_mission`, `test_v24_blob_defaults_pid_controller_type_to_auto`, `test_v25_blob_migrates_gains_and_keeps_the_controller_type`; `test_msp_fc`: `test_fixed_wing_pid_surface_resolves_by_name`; SIL `angle_step` closed-loop follow | fw | implemented |
| P6 | deferred to 6.1 | - | task 6.1 equivalence test | - | pending |
| P7 | none | - | - | - | pending |
| P8 | none | - | - | nav_fw | pending |
| P9 | none | - | - | - | pending |
| P10 | none | - | - | nav_fw, nav_fw_land, nav_land | pending |
| P11 | NE velocity projected from `speedCms`/`courseCdeg`; vertical velocity gated by validity; heading from `attitudeSnapshot_t` yaw instead of `HeadVecEFFiltered` | no GNSS `velNED`/fused heading | task 11.1 projection tests | - | pending |
| P12 | none | - | - | nav_fw, nav_fw_launch | pending |

## Removed features

| Feature | Reason | Status |
|---|---|---|
| `KILLSWITCH` | Removed in INAV 8.0 (commit `46ae6ff7`); the project's box, permanent id 38, arming flag and kill branch were deleted in task 0.2. This is a removed safety action, not a kept deviation. | removed |
