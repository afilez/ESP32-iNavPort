/*
 * FC_C6_NOGYRO model-aware MSP output mapping tests (0x200A/0x200D/0x210D).
 *
 * Reuses the shared MSP fixture doubles in test_msp_fc.c and runs the common
 * 14-entry golden contract plus the NOGYRO S13/S14 fallback case.
 */
#include "unity.h"
#include <stdio.h>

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
        {1, MAP_SERVO, 0}, {1, MAP_SERVO, 0}, {2, MAP_ZERO, 0},
        {2, MAP_SERVO, 0}, {3, MAP_LED, 1}, {4, MAP_SERVO, 0},
        {4, MAP_SERVO, 0}, {5, MAP_ZERO, 0}, {5, MAP_ZERO, 0},
        {6, MAP_SERVO, 0}, {6, MAP_SERVO, 0},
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

static void run_nogyro_configurator_mapping_case(
    uint8_t escPort, const char *const expectedFunctions[])
{
    static const char *const headers[] = {
        "S1 (Timer 1)", "S2 (Timer 2)", "S3 (Timer 2)", "S4 (Timer 2)",
        "S5 (Timer 2)", "S6 (Timer 3)", "S7 (Timer 3)",
        "S8/LED (Timer 4)", "S9 (Timer 5)", "S10 (Timer 5)",
        "S11 (Timer 6)", "S12 (Timer 6)", "S13 (Timer 7)",
        "S14 (Timer 7)",
    };
    struct {
        uint8_t timerId;
        uint32_t flags;
        uint8_t label;
    } entries[32];
    int8_t timerMap[32];
    char actualHeaders[14][32];
    char actualFunctions[14][32];
    char err[96] = "";
    uint8_t reply[256];
    int replyLen = -1;
    uint8_t count = 0u;
    uint8_t offset = 0u;
    int motorsToGo = 1;
    int servosToGo = 11;
    uint8_t entryCount;

    mappingBaseFixture();
    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 1, NULL));
    TEST_ASSERT_TRUE(portConfigApplyPort(escPort, SERIAL_FUNCTION_ESCSERIAL,
                                         NULL, err, sizeof(err)));
    mappingSetMotors(1u);
    mappingSetServoSequential(1u, 11u);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_TRUE(runCommand(0x210D, NULL, 0, reply, (int)sizeof(reply),
                                &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen % 6);
    entryCount = (uint8_t)(replyLen / 6);
    for (uint8_t i = 0u; i < entryCount; ++i) {
        const uint8_t *raw = &reply[(size_t)i * 6u];

        entries[i].timerId = raw[0];
        entries[i].flags = (uint32_t)raw[1] |
                           ((uint32_t)raw[2] << 8) |
                           ((uint32_t)raw[3] << 16) |
                           ((uint32_t)raw[4] << 24);
        entries[i].label = raw[5];
        if ((entries[i].flags & 0x0100000Cu) != 0u) {
            if (count == 0u) {
                offset = i;
            }
            ++count;
        }
    }
    TEST_ASSERT_EQUAL_UINT8(TARGET_OUTPUT_CANDIDATE_COUNT, count);
    TEST_ASSERT_EQUAL_UINT8(0u, offset);

    for (uint8_t i = 0u; i < entryCount; ++i) {
        timerMap[i] = -1;
        if (servosToGo > 0 && (entries[i].flags & 0x01000000u) != 0u) {
            timerMap[i] = 2;
        } else if (servosToGo > 0 &&
                   (entries[i].flags & 0x00000008u) != 0u) {
            timerMap[i] = 1;
            --servosToGo;
        } else if (motorsToGo > 0 &&
                   (entries[i].flags & 0x00000004u) != 0u) {
            timerMap[i] = 0;
            --motorsToGo;
        }
    }

    {
        int motorIndex = 1;
        int servoIndex = 0;

        for (uint8_t i = 0u; i < count; ++i) {
            const char *suffix = entries[i].label == 1u ? "/LED" : "";

            snprintf(actualHeaders[i], sizeof(actualHeaders[i]),
                     "S%u%s (Timer %u)", (unsigned)(i + 1u), suffix,
                     (unsigned)(entries[i].timerId + 1u));
            switch (timerMap[i + offset]) {
            case 0:
                snprintf(actualFunctions[i], sizeof(actualFunctions[i]),
                         "Motor %d", motorIndex++);
                break;
            case 1:
                snprintf(actualFunctions[i], sizeof(actualFunctions[i]),
                         "Servo %d", ++servoIndex);
                break;
            case 2:
                snprintf(actualFunctions[i], sizeof(actualFunctions[i]),
                         "Led");
                break;
            default:
                snprintf(actualFunctions[i], sizeof(actualFunctions[i]),
                         "-");
                break;
            }
            TEST_ASSERT_EQUAL_STRING(headers[i], actualHeaders[i]);
            TEST_ASSERT_EQUAL_STRING(expectedFunctions[i],
                                     actualFunctions[i]);
        }
    }
}

static void test_configurator_sparse_slots_uart1_esc_sensor(void)
{
    static const char *const functions[] = {
        "Motor 1", "Servo 1", "Servo 2", "Servo 3", "Servo 4",
        "Servo 5", "Servo 6", "Led", "Servo 7", "Servo 8", "Servo 9",
        "-", "Servo 10", "Servo 11",
    };

    run_nogyro_configurator_mapping_case(1u, functions);
}

static void test_configurator_sparse_slots_lp_uart_esc_sensor(void)
{
    static const char *const functions[] = {
        "Motor 1", "Servo 1", "Servo 2", "Servo 3", "Servo 4",
        "Servo 5", "Servo 6", "Led", "-", "Servo 7", "Servo 8",
        "Servo 9", "Servo 10", "Servo 11",
    };

    run_nogyro_configurator_mapping_case(2u, functions);
}

static void test_output_mapping_led_timer_without_feature_keeps_slot(void)
{
    uint8_t reply[256];
    int replyLen = -1;

    mappingBaseFixture();
    TEST_ASSERT_TRUE(outputTimerModeSetConfig(0u, TIMER_OUTPUT_MODE_LED));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_TRUE(runCommand(0x210D, NULL, 0, reply, (int)sizeof(reply),
                                &replyLen));
    TEST_ASSERT_EQUAL_INT((int)TARGET_OUTPUT_CANDIDATE_COUNT * 6, replyLen);
    TEST_ASSERT_EQUAL_UINT8(0u, reply[0]);
    TEST_ASSERT_EQUAL_HEX8(0x00u, reply[1]);
    TEST_ASSERT_EQUAL_HEX8(0x00u, reply[2]);
    TEST_ASSERT_EQUAL_HEX8(0x00u, reply[3]);
    TEST_ASSERT_EQUAL_HEX8(0x01u, reply[4]);
    TEST_ASSERT_EQUAL_UINT8(1u, reply[5]);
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
    RUN_TEST(test_mixer_page_timer_output_mode_set_round_trip);
    RUN_TEST(test_msp_mixer_guard_snapshot_common);
    RUN_TEST(test_param_runtime_guard_dual_view_and_storage_bypass);
    RUN_TEST(test_msp_mixer_guards_dual_view_and_adv_config_atomic);
    RUN_TEST(test_configurator_sparse_slots_uart1_esc_sensor);
    RUN_TEST(test_configurator_sparse_slots_lp_uart_esc_sensor);
    RUN_TEST(test_output_mapping_led_timer_without_feature_keeps_slot);
    return UNITY_END();
}
