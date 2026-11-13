# GNSS consumer acceptance (iNav 8.0)

Scope: GNSS 消费者按 iNav 8.0 的同一数据、同一失效语义工作。每一行必须落到
一个具体测试或明确的 N/A 依据；没有 consumer-level 测试的项不算通过。

状态口径（2026-11-13）：

- `host PASS`：对应 host 测试在 `ctest` 中通过（96/96；定向 6/6）。
- `N/A`：本仓库没有该消费者或该功能未实现；不等于已核对。
- 台架：**用户确认部分通过（2026-11-13）** — GNSS 通讯、MSP、CLI 正常；无原始捕获。OSD/LED/arming/failsafe/CRSF/IBUS/logic 等消费面未逐项台架验证。`host PASS` 不等于完整台架验证。
- S3 target 构建 PASS（`sensor_converter.bin` 0x90dc0 bytes，43% free）；runtime 未验证，不影响 host consumer 测试。

证据路径：`docs/fc/evidence/GNSS/rework/2026-11-13-host-tests.txt`。

| 消费者 | 场景 | iNav 证据 | 测试 / 状态 |
|---|---|---|---|
| 位置估计 | 有 fix 时更新位置；丢 fix/超时保留最后位置；恢复后继续 | `navigation/navigation_pos_estimator.c:183-192` | `test_position::test_no_fix_keeps_position`, `test_position::test_stale_fix_keeps_position`, `test_position::test_glitch_rejected`, `test_position::test_gnss_fallback_velocity_and_heading`, `test_nav::test_gnss_loss_timeout_and_recovery` — host PASS |
| 导航 / RTH | RTH 需要 `GPS_FIX_HOME`；丢 fix 时保持状态并失效输出；降落阶段 | `navigation/navigation.c:1431,1495` | `test_nav::test_rth_entry_and_arrival`, `test_nav::test_rth_landing_always_enters_landing_phase`, `test_nav::test_invalid_fix_holds_state_and_invalidates_output` — host PASS |
| 应急路径 | 无 fix 时应急回退仍可执行 | `navigation/navigation.c:4243-4253` | `test_nav::test_emergency_fallback_runs_without_a_fix` — host PASS |
| Failsafe | min-distance 过程要求 GPS fix + home；初始化清理 GPS 上下文 | `flight/failsafe.c:363-367` | `test_failsafe::test_min_distance_requires_gps_fix_and_home`, `test_failsafe::test_gps_context_is_cleared_by_init` — host PASS |
| 解锁 / CLI | GPS fix 决定解锁提示与 nav 解锁 blocker；CLI 打印 waiting-for-GPS-fix | `fc/fc_core.c:597-601`, `navigation/navigation.c:4459,4480`, `fc/cli.c:4049-4056` | `test_nav::test_arming_blocked_by_configured_nav_mode`, `test_nav::test_arming_blocker_mask_nav_mode_without_fix`, `test_nav::test_arming_blocker_mask_clears_after_recovery`, `test_console::test_status_reports_waiting_for_gps_fix`, `test_console::test_gps_get_text_matches_inav` — host PASS |
| CRSF | 有 GPS feature 就发 GPS 帧（无 fix 也发）；高度取估计位置 Z；GPS off 时抑制 | `telemetry/crsf.c:208-219,471-476` | `test_crsf_telem::test_acceptance_gps_frame_without_fix_is_still_sent`, `test_crsf_telem::test_null_fix_with_feature_on_sends_zeroed_gps_frame`, `test_crsf_telem::test_service_uses_estimated_position_altitude`, `test_crsf_telem::test_feature_gps_off_suppresses_gps_slot` — host PASS |
| IBUS | fix 0/2D/3D 映射、sats/home/HDOP 打包；无通讯清零 GNSS 字段 | `telemetry/ibus_shared.c:141-149,234-242` | `test_ibus_telemetry::test_status_packs_mode_sats_fix_home_hdop`, `test_ibus_telemetry::test_no_fix_reports_fix_one_and_no_home_flag`, `test_ibus_telemetry::test_no_communication_zeroes_fix_and_gnss_fields`, `test_ibus_telemetry::test_communication_without_fix_reports_fix_one_and_sends_fields`, `test_ibus_telemetry::test_communication_with_2d_fix_reports_fix_two`, `test_ibus_telemetry::test_communication_with_3d_fix_reports_fix_three` — host PASS |
| MSP | `MSP_RAW_GPS`/`MSP_COMP_GPS`/`MSP_GPSSVINFO`/`MSP_GPSSTATISTICS`/`MSP_SET_RAW_GPS`/0x2050；状态字节与 packed bit | `fc/fc_msp.c:912-930,2783-2810,4021-4023` | `test_msp_fc::test_raw_gps_payload`, `test_msp_fc::test_raw_gps_without_fix_keeps_published_values`, `test_msp_fc::test_comp_gps_payload`, `test_msp_fc::test_comp_gps_without_position_is_zero`, `test_msp_fc::test_gps_svinfo_payload`, `test_msp_fc::test_gps_statistics_payload`, `test_msp_fc::test_set_raw_gps_payload`, `test_msp_fc::test_acceptance_set_raw_gps_preserves_hdop`, `test_msp_fc::test_gps_ublox_command_gates`, `test_msp_fc::test_sensor_status_gps_no_communication_without_timeouts`, `test_msp_fc::test_sensor_status_gps_unavailable_after_timeouts`, `test_msp_fc::test_sensor_status_gps_feature_off_reports_none` — host PASS |
| OSD | GPS satellites/speed/lat/lon/hdop 元素与无 fix alert | `io/osd.c:1856,1876,1913,1917,2111` | `test_osd::test_gps_sats_zero_no_alert`, `test_osd::test_gps_sats_seven_rendered`, `test_osd::test_gps_sats_hw_unavailable_no_fix_shows_alert`, `test_osd::test_gps_speed_metric_kmh`, `test_osd::test_gps_lat_coordinate_bytes`, `test_osd::test_gps_lon_coordinate_bytes`, `test_osd::test_gps_hdop_centi_bytes` — host PASS |
| LED | GPS 层按无通讯/无卫星/无锁/已锁切换 | `io/ledstrip.c:640-660` | `test_led_strip::test_effect_gps_layer_active_without_communication`, `test_led_strip::test_effect_gps_layer_no_satellites`, `test_led_strip::test_effect_gps_layer_no_lock`, `test_led_strip::test_effect_gps_layer_locked` — host PASS |
| 风估计 | 需要 GPS 航向、南北/垂直速度有效；无 fix/超时失效并可恢复 | `flight/wind_estimator.c:90-100` | `test_wind_estimator::test_projects_speed_course_into_north_east`, `test_wind_estimator::test_null_fix_is_all_invalid`, `test_wind_estimator::test_estimator_ignores_missing_fix`, `test_wind_estimator::test_estimator_rejects_timeout_fix_and_recovers` — host PASS |
| 自动配平 | 连续模式要求 GPS 航向有效，丢 fix 后停止并可恢复 | `flight/servos.c:612` | `test_servo_autotrim::test_continuous_requires_gps_fix_and_recovers` — host PASS |
| Logic conditions | GPS 卫星数、home distance 操作数；trip distance 不支持 | `programming/logic_condition.c:658,662,690` | `test_logic_conditions::test_flight_gps_sats_operand`, `test_logic_conditions::test_flight_home_distance_operand`, `test_logic_conditions::test_flight_trip_distance_is_unsupported` — host PASS |
| 固定翼发射 `fw_launch` | iNav 用 GPS 航向/地速参与发射判定 | `navigation/navigation_fw_launch.c:428` | N/A：本仓库发射判定不消费 GPS 航向/地速；无对应 consumer 测试。 |
| `TRIP_DISTANCE` 操作数 | iNav 由 odometer 提供 trip distance | `programming/logic_condition.c:662` | N/A（odometer 超出本次范围）；`test_logic_conditions::test_flight_trip_distance_is_unsupported` 明确返回 unsupported。 |

## 备注

- `gpspassthrough` / `gpssats` 属于 CLI 命令面，见
  `docs/fc/gnss-acceptance-tests.md` 的 resolved pending 表。
- `fw_launch` 与 `TRIP_DISTANCE` 的 N/A 是范围边界，不是“已验证”；未来若实现
  对应消费逻辑，必须补 consumer 测试后再改状态。
