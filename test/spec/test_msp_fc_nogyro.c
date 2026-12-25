/*
 * FC_C6_NOGYRO model-aware MSP output mapping (0x200A/0x200D/0x210D) test.
 *
 * Reuses the legacy MSP fixture doubles and asserts the candidate plan drives
 * entry count/timer id/domain flags without exposing unallocated candidates.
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

#include "config/feature_map.h"
#include "config/param.h"
#include "config/port_config.h"
#include "control/mixer.h"
#include "pwm/output_candidate.h"
#include "pwm/output_model.h"

#include <stdint.h>
#include <string.h>

#define EXPECTED_USE_MOTOR 0x04u
#define EXPECTED_USE_SERVO 0x08u

uint8_t motorMixerRuleCount(void)
{
    uint8_t count = 0;

    while (count < MAX_SUPPORTED_MOTORS &&
           motorProfile.mixer[count].throttle != 0) {
        ++count;
    }
    return count;
}

static void configureN5Scene(void)
{
    char err[96] = "";
    const motorMixer_t motor = {65536, 0, 0, 0};
    const servoMixer_t terminator = {0, INPUT_RC_ROLL, 0, 0, -1};

    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("feature_status_led", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 0, NULL));
    portConfigInit();
    TEST_ASSERT_TRUE(portConfigApplyPort(1u, SERIAL_FUNCTION_GPS, NULL, err,
                                         sizeof(err)));

    memset(&motorProfile, 0, sizeof(motorProfile));
    motorProfile.mixer[0] = motor;
    for (uint8_t i = 0; i < MAX_SERVO_RULES; ++i) {
        servoMixer_t rule = terminator;

        if (i < 11u) {
            rule.targetChannel = (uint8_t)i;
            rule.inputSource = INPUT_RC_ROLL;
            rule.rate = 100;
        }
        TEST_ASSERT_TRUE(servoMixerSet(i, &rule));
    }
}

static void test_no_active_outputs_mapping_is_empty(void)
{
    portConfigInit();
    TEST_ASSERT_TRUE(outputModelRefresh());
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelPlan()->activeCount);
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelPlan()->unassignedServoCount);

    expectReply(0x200A, NULL, 0);
    expectReply(0x200D, NULL, 0);
    expectReply(0x210D, NULL, 0);
}

static void test_n5_active_plan_mapping_matches_plan(void)
{
    static const uint8_t expectedSourceS[] = {
        0, 1, 2, 3, 4, 6, 9, 10, 12, 13, 14,
    };
    const outputCandidatePlan_t *plan;
    uint8_t expectedA[11];
    uint8_t expectedExt[22];
    uint8_t expectedExt2[66];

    configureN5Scene();
    TEST_ASSERT_TRUE(outputModelRefresh());
    plan = outputModelPlan();
    TEST_ASSERT_NOT_NULL(plan);
    TEST_ASSERT_EQUAL_UINT8(11u, plan->activeCount);
    TEST_ASSERT_EQUAL_UINT8(1u, plan->unassignedServoCount);
    TEST_ASSERT_TRUE(plan->frequencyValid);
    TEST_ASSERT_FALSE(plan->motorMissing);
    TEST_ASSERT_EQUAL_STRING("", plan->error);

    memset(expectedA, 0, sizeof(expectedA));
    memset(expectedExt, 0, sizeof(expectedExt));
    memset(expectedExt2, 0, sizeof(expectedExt2));
    for (uint8_t i = 0; i < 11u; ++i) {
        uint8_t flags = i == 0 ? EXPECTED_USE_MOTOR : EXPECTED_USE_SERVO;

        TEST_ASSERT_EQUAL_UINT8(expectedSourceS[i], plan->outputs[i].sourceS);
        TEST_ASSERT_EQUAL_UINT8(i, plan->outputs[i].hardwareChannel);
        TEST_ASSERT_EQUAL_UINT8(i == 0 ? OUTPUT_CANDIDATE_DOMAIN_MOTOR
                                       : OUTPUT_CANDIDATE_DOMAIN_SERVO,
                                plan->outputs[i].domain);
        if (i == 0) {
            TEST_ASSERT_EQUAL_UINT32(333u, plan->outputs[i].frequencyHz);
        } else {
            TEST_ASSERT_EQUAL_UINT32(50u, plan->outputs[i].frequencyHz);
        }
        expectedA[i] = flags;
        expectedExt[i * 2u] = i;
        expectedExt[i * 2u + 1u] = flags;
        expectedExt2[i * 6u] = i;
        expectedExt2[i * 6u + 1u] = flags;
        expectedExt2[i * 6u + 2u] = 0;
        expectedExt2[i * 6u + 3u] = 0;
        expectedExt2[i * 6u + 4u] = 0;
        expectedExt2[i * 6u + 5u] = 0;
    }

    expectReply(0x200A, expectedA, (int)sizeof(expectedA));
    expectReply(0x200D, expectedExt, (int)sizeof(expectedExt));
    expectReply(0x210D, expectedExt2, (int)sizeof(expectedExt2));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_no_active_outputs_mapping_is_empty);
    RUN_TEST(test_n5_active_plan_mapping_matches_plan);
    return UNITY_END();
}
