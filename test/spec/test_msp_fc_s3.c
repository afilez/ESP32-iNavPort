/*
 * FC_S3_GY87 model-aware MSP output mapping test.
 *
 * Reuses the legacy MSP fixture doubles and asserts the candidate plan drives
 * entry count/flags without exposing unallocated candidates.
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

static void test_no_active_outputs_mapping_is_empty(void)
{
    portConfigInit();
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelPlan()->activeCount);
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelPlan()->unassignedServoCount);

    expectReply(0x200A, NULL, 0);
    expectReply(0x200D, NULL, 0);
    expectReply(0x210D, NULL, 0);
}

static void test_s3_active_plan_mapping_matches_plan(void)
{
    static const uint8_t expectedSourceS[] = {0, 1, 2, 3, 4, 5, 6};
    static const int8_t expectedPins[] = {9, 10, 11, 12, 13, 8, 7};
    const outputCandidatePlan_t *plan;
    uint8_t expectedA[7];
    uint8_t expectedExt[14];
    uint8_t expectedExt2[42];

    configureOutputMappingPlan(1u, 8u);
    plan = outputModelPlan();
    TEST_ASSERT_NOT_NULL(plan);
    TEST_ASSERT_EQUAL_UINT8(7u, plan->activeCount);
    TEST_ASSERT_EQUAL_UINT8(1u, plan->motorAssigned);
    TEST_ASSERT_EQUAL_UINT8(8u, plan->servoRequested);
    TEST_ASSERT_EQUAL_UINT8(6u, plan->servoAssigned);
    TEST_ASSERT_EQUAL_UINT8(2u, plan->unassignedServoCount);
    TEST_ASSERT_FALSE(plan->motorMissing);
    TEST_ASSERT_TRUE(plan->frequencyValid);

    memset(expectedA, 0, sizeof(expectedA));
    memset(expectedExt, 0, sizeof(expectedExt));
    memset(expectedExt2, 0, sizeof(expectedExt2));
    for (uint8_t i = 0; i < 7u; ++i) {
        uint8_t flags = i == 0 ? EXPECTED_USE_MOTOR : EXPECTED_USE_SERVO;

        TEST_ASSERT_EQUAL_UINT8(expectedSourceS[i], plan->outputs[i].sourceS);
        TEST_ASSERT_EQUAL_INT8(expectedPins[i], plan->outputs[i].pin);
        TEST_ASSERT_EQUAL_UINT8(i, plan->outputs[i].hardwareChannel);
        TEST_ASSERT_EQUAL_UINT8(i == 0 ? OUTPUT_CANDIDATE_DOMAIN_MOTOR
                                       : OUTPUT_CANDIDATE_DOMAIN_SERVO,
                                plan->outputs[i].domain);
        if (i == 0) {
            TEST_ASSERT_EQUAL_UINT32(400u, plan->outputs[i].frequencyHz);
        } else {
            TEST_ASSERT_EQUAL_UINT32(50u, plan->outputs[i].frequencyHz);
        }
        expectedA[i] = flags;
        expectedExt[i * 2u] = i;
        expectedExt[i * 2u + 1u] = flags;
        expectedExt2[i * 6u] = i;
        expectedExt2[i * 6u + 1u] = flags;
    }

    expectReply(0x200A, expectedA, (int)sizeof(expectedA));
    expectReply(0x200D, expectedExt, (int)sizeof(expectedExt));
    expectReply(0x210D, expectedExt2, (int)sizeof(expectedExt2));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_no_active_outputs_mapping_is_empty);
    RUN_TEST(test_s3_active_plan_mapping_matches_plan);
    RUN_TEST(test_msp_mixer_guard_snapshot_common);
    return UNITY_END();
}
