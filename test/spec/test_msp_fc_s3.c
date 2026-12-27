/*
 * FC_S3_GY87 model-aware MSP output mapping tests (0x200A/0x200D/0x210D).
 *
 * Reuses the shared MSP fixture doubles in test_msp_fc.c and runs the common
 * 7-entry golden contract, including the no-LED-candidate S3 behavior.
 */
#include "unity.h"

#if defined(CONFIG_TARGET_FC_C6_GY87)
#error "S3 MSP test must not inherit FC_C6_GY87"
#endif
#if defined(CONFIG_TARGET_FC_C6_NOGYRO)
#error "S3 MSP test must not inherit FC_C6_NOGYRO"
#endif
#if !defined(CONFIG_TARGET_FC_S3_GY87) || !CONFIG_TARGET_FC_S3_GY87
#error "S3 MSP test requires CONFIG_TARGET_FC_S3_GY87=1"
#endif

#define main legacy_test_msp_fc_main
#include "test_msp_fc.c"
#undef main

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_output_mapping_golden_default_claims_zero_demand);
    RUN_TEST(test_output_mapping_golden_no_claims_zero_demand);
    RUN_TEST(test_output_mapping_golden_motor_servo_only);
    RUN_TEST(test_output_mapping_golden_duplicate_gap_and_min_offset);
    RUN_TEST(test_output_mapping_golden_shortage_missing_no_entry);
    RUN_TEST(test_output_mapping_golden_led_enabled_disabled);
    RUN_TEST(test_output_mapping_golden_occupied_zero_tail);
    RUN_TEST(test_mixer_page_timer_output_mode_virtual_timers);
    RUN_TEST(test_mixer_page_timer_output_mode_set_round_trip);
    RUN_TEST(test_msp_mixer_guard_snapshot_common);
    RUN_TEST(test_param_runtime_guard_dual_view_and_storage_bypass);
    RUN_TEST(test_msp_mixer_guards_dual_view_and_adv_config_atomic);
    return UNITY_END();
}
