/*
 * FC_S3_GY87 read-only CLI resource report test.
 *
 * Reuses the console fixture to assert that candidate-model `resource`
 * output reports only static TARGET functions (including I2C GPIO3/4),
 * runtime declarations and active plan outputs, without candidates or
 * UNASSIGNED counts, and changes no state.
 */
#include "unity.h"

#if defined(CONFIG_TARGET_FC_C6_GY87)
#error "S3 resource test must not inherit FC_C6_GY87"
#endif
#if defined(CONFIG_TARGET_FC_C6_NOGYRO)
#error "S3 resource test must not inherit FC_C6_NOGYRO"
#endif
#if !defined(CONFIG_TARGET_FC_S3_GY87) || !CONFIG_TARGET_FC_S3_GY87
#error "S3 resource test requires CONFIG_TARGET_FC_S3_GY87=1"
#endif

#define main legacy_test_console_main
#include "test_console.c"
#undef main

#include "pwm/output_candidate.h"
#include "pwm/output_model.h"

#include <stddef.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    outputCandidatePlan_t plan;
    uint8_t claims[TARGET_OUTPUT_CANDIDATE_COUNT];
    int32_t params[6];
    serialConfig_t serial;
    uint32_t featureMaskValue;
    int storageWrites;
    size_t storageLength;
} s3ReportState_t;

static void snapshotS3ReportState(s3ReportState_t *state)
{
    static const char *const paramNames[] = {
        "feature_led_strip", "feature_status_led", "vbat_adc_channel",
        "current_adc_channel", "servo_pwm_rate", "feature_mask",
    };
    const outputCandidateTable_t *table = outputModelCandidateTable();

    memset(state, 0, sizeof(*state));
    state->plan = *outputModelPlan();
    for (uint8_t i = 0; i < TARGET_OUTPUT_CANDIDATE_COUNT; ++i) {
        int8_t pin = table != NULL && table->descriptors != NULL
                         ? table->descriptors[i].pin
                         : -1;

        state->claims[i] = outputModelCandidatePinClaim(pin);
    }
    for (size_t i = 0; i < sizeof(paramNames) / sizeof(paramNames[0]); ++i) {
        TEST_ASSERT_TRUE(paramGet(paramNames[i], &state->params[i]));
    }
    state->serial = serialConfig;
    state->featureMaskValue = featureMask();
    state->storageWrites = fakeStorageWriteCount();
    state->storageLength = fakeStorageLength();
}

static void assertS3ReportStateUnchanged(const s3ReportState_t *before)
{
    s3ReportState_t after;

    snapshotS3ReportState(&after);
    TEST_ASSERT_EQUAL_MEMORY(&before->plan, &after.plan, sizeof(before->plan));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(before->claims, after.claims,
                                 TARGET_OUTPUT_CANDIDATE_COUNT);
    TEST_ASSERT_EQUAL_INT32_ARRAY(before->params, after.params,
                                  (int)(sizeof(before->params) /
                                        sizeof(before->params[0])));
    TEST_ASSERT_EQUAL_MEMORY(&before->serial, &after.serial,
                             sizeof(before->serial));
    TEST_ASSERT_EQUAL_HEX32(before->featureMaskValue, after.featureMaskValue);
    TEST_ASSERT_EQUAL_INT(before->storageWrites, after.storageWrites);
    TEST_ASSERT_EQUAL_size_t(before->storageLength, after.storageLength);
}

static void runResourceCommand(const char *command, const char *expectedBody)
{
    fcConsoleStubClearCapture();
    feedText(command);
    processAll();

    expectedReset();
    expectedAppend(command);
    if (expectedBody != NULL) {
        expectedAppend(expectedBody);
    }
    expectedAppend(s_prompt);
    assertExpected();
}

static void runResourcePinCommand(int pin, const char *expectedLine)
{
    char command[32];
    char body[96];

    (void)snprintf(command, sizeof(command), "resource %d\r\n", pin);
    (void)snprintf(body, sizeof(body), "%s", expectedLine);
    runResourceCommand(command, body);
}

static void test_default_resource_static_runtime_and_state(void)
{
    s3ReportState_t before;

    TEST_ASSERT_TRUE(outputModelBootResolve());
    enterCli();
    fcConsoleStubClearCapture();
    snapshotS3ReportState(&before);

    fcConsoleStubClearCapture();
    feedText("resource candidates\r\n");
    processAll();
    expectedReset();
    expectedAppend("resource candidates\r\n");
    expectedAppend("### ERROR: resource expects a pin number\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(), "S01:"));
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(),
                            "UNASSIGNED"));

    runResourcePinCommand(3, "A03: I2C1 SCL\r\n");
    runResourcePinCommand(4, "A04: I2C1 SDA\r\n");
    runResourcePinCommand(9, "A09: FREE \r\n");
    runResourceCommand("resource output\r\n", "OUT:\r\n");

    fcConsoleStubClearCapture();
    feedText("resource\r\n");
    processAll();
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                "IO:\r\n----------------------\r\n"));
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                "A03: I2C1 SCL\r\n"));
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                "A04: I2C1 SDA\r\n"));
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                "A09: FREE \r\n"));
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(),
                            "STATUS LED"));
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(),
                            "UNASSIGNED"));
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(),
                            "S01:"));
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(),
                            "MOTOR1 OUT"));

    assertS3ReportStateUnchanged(&before);
}

static void test_active_plan_report_and_state(void)
{
    const outputCandidatePlan_t *plan;
    s3ReportState_t before;

    TEST_ASSERT_TRUE(installResourceMixer(1u, 6u));
    plan = outputModelPlan();
    TEST_ASSERT_NOT_NULL(plan);
    TEST_ASSERT_EQUAL_UINT8(7u, plan->activeCount);
    TEST_ASSERT_EQUAL_UINT8(1u, plan->motorAssigned);
    TEST_ASSERT_EQUAL_UINT8(6u, plan->servoAssigned);

    enterCli();
    fcConsoleStubClearCapture();
    snapshotS3ReportState(&before);

    runResourceCommand(
        "resource output\r\n",
        "OUT:\r\n"
        "S1=GPIO9 MOTOR CH0 400Hz\r\n"
        "S2=GPIO10 SERVO CH1 50Hz\r\n"
        "S3=GPIO11 SERVO CH2 50Hz\r\n"
        "S4=GPIO12 SERVO CH3 50Hz\r\n"
        "S5=GPIO13 SERVO CH4 50Hz\r\n"
        "S6=GPIO8 SERVO CH5 50Hz\r\n"
        "S7=GPIO7 SERVO CH6 50Hz\r\n");
    runResourcePinCommand(9, "A09: MOTOR1 OUT\r\n");
    runResourcePinCommand(7, "A07: SERVO7 OUT\r\n");

    assertS3ReportStateUnchanged(&before);
}

static void test_pending_mixer_config_not_shown_until_reboot(void)
{
    const servoMixer_t rule = { 5, INPUT_RC_ROLL, 100, 0, -1 };

    TEST_ASSERT_TRUE(installResourceMixer(1u, 5u));
    outputConfigMarkBootFrozen();
    TEST_ASSERT_TRUE(servoMixerSet(5u, &rule));
    TEST_ASSERT_EQUAL_UINT8(6u, servoMixerConfigRuleCount());
    TEST_ASSERT_EQUAL_UINT8(5u, mixerLoadTable());

    enterCli();
    fcConsoleStubClearCapture();
    runResourceCommand(
        "resource output\r\n",
        "OUT:\r\n"
        "S1=GPIO9 MOTOR CH0 400Hz\r\n"
        "S2=GPIO10 SERVO CH1 50Hz\r\n"
        "S3=GPIO11 SERVO CH2 50Hz\r\n"
        "S4=GPIO12 SERVO CH3 50Hz\r\n"
        "S5=GPIO13 SERVO CH4 50Hz\r\n"
        "S6=GPIO8 SERVO CH5 50Hz\r\n");

    outputConfigTestSetBootFrozen(false);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(6u, mixerLoadTable());
    fcConsoleStubClearCapture();
    runResourceCommand(
        "resource output\r\n",
        "OUT:\r\n"
        "S1=GPIO9 MOTOR CH0 400Hz\r\n"
        "S2=GPIO10 SERVO CH1 50Hz\r\n"
        "S3=GPIO11 SERVO CH2 50Hz\r\n"
        "S4=GPIO12 SERVO CH3 50Hz\r\n"
        "S5=GPIO13 SERVO CH4 50Hz\r\n"
        "S6=GPIO8 SERVO CH5 50Hz\r\n"
        "S7=GPIO7 SERVO CH6 50Hz\r\n");
    outputConfigTestSetBootFrozen(false);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_default_resource_static_runtime_and_state);
    RUN_TEST(test_active_plan_report_and_state);
    RUN_TEST(test_pending_mixer_config_not_shown_until_reboot);
    return UNITY_END();
}
