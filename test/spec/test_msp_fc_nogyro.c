/*
 * FC_C6_NOGYRO model-aware MSP output mapping tests (0x200A/0x200D/0x210D).
 *
 * Reuses the shared MSP fixture doubles in test_msp_fc.c and runs the common
 * 14-entry golden contract plus the NOGYRO S13/S14 fallback case.
 */
#include "unity.h"

#if defined(CONFIG_TARGET_FC_C6_GY87)
#error "NOGYRO MSP test must not inherit FC_C6_GY87"
#endif
#if defined(CONFIG_TARGET_FC_S3_GY87)
#error "NOGYRO MSP test must not inherit FC_S3_GY87"
#endif
#if !defined(CONFIG_TARGET_FC_C6_NOGYRO) || !CONFIG_TARGET_FC_C6_NOGYRO
#error "NOGYRO MSP test requires CONFIG_TARGET_FC_C6_NOGYRO=1"
#endif

#define main legacy_test_msp_fc_main
#include "test_msp_fc.c"
#undef main

static void test_output_mapping_golden_s13_s14_fallback(void)
{
    static const mappingEntry_t expected[] = {
        {0, MAP_MOTOR, 0}, {1, MAP_SERVO, 0}, {1, MAP_SERVO, 0},
        {1, MAP_SERVO, 0}, {1, MAP_SERVO, 0}, {2, MAP_SERVO, 0},
        {3, MAP_SERVO, 0}, {4, MAP_SERVO, 0}, {5, MAP_SERVO, 0},
        {6, MAP_SERVO, 0}, {3, MAP_LED, 1}, {2, MAP_ZERO, 0},
        {4, MAP_ZERO, 0}, {5, MAP_ZERO, 0},
    };
    const outputCandidatePlan_t *plan;
    static const uint8_t expectedSourceS[] = {
        0, 1, 2, 3, 4, 6, 8, 9, 12, 13,
    };

    mappingBaseFixture();
    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", 1, NULL));
    TEST_ASSERT_TRUE(paramSetU32Bits(
        "feature_mask", (uint32_t)(featureMask() | FEATURE_VBAT)));
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 1, NULL));
    mappingSetPort(1u, PORT_FUNCTION_GNSS);
    mappingSetMotors(1u);
    mappingSetServoSequential(0u, 11u);

    TEST_ASSERT_FALSE(outputModelBootResolve());
    plan = outputModelPlan();
    TEST_ASSERT_NOT_NULL(plan);
    TEST_ASSERT_EQUAL_UINT8(10u, plan->activeCount);
    TEST_ASSERT_EQUAL_UINT8(1u, plan->motorAssigned);
    TEST_ASSERT_EQUAL_UINT8(11u, plan->servoRequested);
    TEST_ASSERT_EQUAL_UINT8(9u, plan->servoAssigned);
    TEST_ASSERT_EQUAL_UINT8(2u, plan->unassignedServoCount);
    TEST_ASSERT_FALSE(plan->motorMissing);
    TEST_ASSERT_TRUE(plan->frequencyValid);
    for (uint8_t i = 0; i < 10u; ++i) {
        TEST_ASSERT_EQUAL_UINT8(expectedSourceS[i], plan->outputs[i].sourceS);
    }
    TEST_ASSERT_EQUAL_UINT8(12u, plan->outputs[8].sourceS);
    TEST_ASSERT_EQUAL_INT8(2, plan->outputs[8].pin);
    TEST_ASSERT_EQUAL_UINT8(13u, plan->outputs[9].sourceS);
    TEST_ASSERT_EQUAL_INT8(3, plan->outputs[9].pin);

    expectOutputMappingEntries(expected,
                               (uint8_t)TARGET_OUTPUT_CANDIDATE_COUNT);
}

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
    RUN_TEST(test_output_mapping_golden_s13_s14_fallback);
    RUN_TEST(test_mixer_page_timer_output_mode_virtual_timers);
    RUN_TEST(test_msp_mixer_guard_snapshot_common);
    RUN_TEST(test_param_runtime_guard_dual_view_and_storage_bypass);
    RUN_TEST(test_msp_mixer_guards_dual_view_and_adv_config_atomic);
    return UNITY_END();
}
