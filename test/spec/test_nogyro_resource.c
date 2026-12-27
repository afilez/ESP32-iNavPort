/*
 * FC_C6_NOGYRO read-only CLI resource report test.
 *
 * Reuses the legacy console fixture to assert that candidate-model `resource`
 * output only reports static TARGET functions, runtime-declared functions and
 * active plan outputs, without exposing candidate tables or UNASSIGNED counts,
 * and changes no state.
 */
#include "unity.h"

#if defined(CONFIG_TARGET_FC_C6_GY87)
#error "NOGYRO resource test must not inherit FC_C6_GY87"
#endif
#if defined(CONFIG_TARGET_FC_S3_GY87)
#error "NOGYRO resource test must not inherit FC_S3_GY87"
#endif
#if !defined(CONFIG_TARGET_FC_C6_NOGYRO) || !CONFIG_TARGET_FC_C6_NOGYRO
#error "NOGYRO resource test requires CONFIG_TARGET_FC_C6_NOGYRO=1"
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
} reportState_t;

static void snapshotReportState(reportState_t *state)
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

static void assertReportStateUnchanged(const reportState_t *before)
{
    reportState_t after;

    snapshotReportState(&after);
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

static void enableAdcMeterOptions(void)
{
    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("current_meter_type", 1, NULL));
    TEST_ASSERT_TRUE(paramSetU32Bits(
        "feature_mask", (uint32_t)(featureMask() | FEATURE_VBAT |
                                   FEATURE_CURRENT_METER)));
}

static void setN5Scenario(void)
{
    char err[96] = "";
    motorMixer_t motor = {65536, 0, 0, 0};
    const servoMixer_t terminator = {0, INPUT_RC_ROLL, 0, 0, -1};

    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("feature_status_led", 0, NULL));
    enableAdcMeterOptions();
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 0, NULL));
    portConfigInit();
    TEST_ASSERT_TRUE(portConfigApplyPort(1u, SERIAL_FUNCTION_GPS, NULL, err,
                                         sizeof(err)));

    motorProfileReset();
    TEST_ASSERT_TRUE(motorMixerSet(0, &motor));
    for (uint8_t i = 0; i < MAX_SERVO_RULES; ++i) {
        servoMixer_t rule = terminator;

        if (i < 11u) {
            rule.targetChannel = (uint8_t)i;
            rule.inputSource = INPUT_RC_ROLL;
            rule.rate = 100;
        }
        TEST_ASSERT_TRUE(servoMixerSet(i, &rule));
    }
    loadCustomServoMixer();
}

static void test_default_resource_static_and_runtime_only(void)
{
    reportState_t before;
    char line[64];

    TEST_ASSERT_TRUE(outputModelBootResolve());
    enterCli();
    fcConsoleStubClearCapture();
    snapshotReportState(&before);

    fcConsoleStubClearCapture();
    feedText("resource candidates\r\n");
    processAll();
    expectedReset();
    expectedAppend("resource candidates\r\n");
    expectedAppend("### ERROR: resource expects a pin number\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(), "S01:"));
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(), "FREE\r\n"));

    runResourcePinCommand(17, "A17: SERIAL1 UART RX\r\n");
    runResourcePinCommand(16, "A16: FREE \r\n");
    runResourcePinCommand(2, "A02: FREE \r\n");
    runResourcePinCommand(3, "A03: FREE \r\n");
    runResourcePinCommand(15, "A15: STATUS LED \r\n");
    runResourcePinCommand(8, "A08: FREE \r\n");
    runResourcePinCommand(0, "A00: FREE \r\n");

    runResourceCommand("resource output\r\n", "OUT:\r\n");

    fcConsoleStubClearCapture();
    feedText("resource\r\n");
    processAll();
    expectedReset();
    expectedAppend("resource\r\n");
    expectedAppend("IO:\r\n----------------------\r\n");
    for (int pin = 0; pin < 31; ++pin) {
        if (pin == 17) {
            expectedAppend("A17: SERIAL1 UART RX\r\n");
        } else if (pin == 15) {
            expectedAppend("A15: STATUS LED \r\n");
        } else {
            (void)snprintf(line, sizeof(line), "A%02d: FREE \r\n", pin);
            expectedAppend(line);
        }
    }
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(), "I2C"));
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(), "S01:"));

    assertReportStateUnchanged(&before);
}

static void test_n5_report_matches_candidate_plan(void)
{
    const outputCandidatePlan_t *plan;
    static const uint8_t expectedSourceS[] = {
        0, 1, 2, 3, 4, 6, 8, 9, 12, 13,
    };
    reportState_t before;
    char line[160];

    setN5Scenario();
    TEST_ASSERT_FALSE(outputModelBootResolve());
    plan = outputModelPlan();
    TEST_ASSERT_NOT_NULL(plan);
    TEST_ASSERT_EQUAL_UINT8(10u, plan->activeCount);
    TEST_ASSERT_EQUAL_UINT8(2u, plan->unassignedServoCount);
    TEST_ASSERT_TRUE(plan->frequencyValid);
    TEST_ASSERT_FALSE(plan->motorMissing);
    TEST_ASSERT_NOT_NULL(strstr(plan->error, "servo"));
    for (uint8_t i = 0; i < 10u; ++i) {
        TEST_ASSERT_EQUAL_UINT8(expectedSourceS[i], plan->outputs[i].sourceS);
        TEST_ASSERT_EQUAL_UINT8(i, plan->outputs[i].hardwareChannel);
    }

    enterCli();
    fcConsoleStubClearCapture();
    snapshotReportState(&before);

    runResourceCommand(
        "resource output\r\n",
        "OUT:\r\n"
        "S1=GPIO20 MOTOR CH0 333Hz\r\n"
        "S2=GPIO19 SERVO CH1 50Hz\r\n"
        "S3=GPIO18 SERVO CH2 50Hz\r\n"
        "S4=GPIO14 SERVO CH3 50Hz\r\n"
        "S5=GPIO9 SERVO CH4 50Hz\r\n"
        "S7=GPIO1 SERVO CH5 50Hz\r\n"
        "S9=GPIO4 SERVO CH6 50Hz\r\n"
        "S10=GPIO5 SERVO CH7 50Hz\r\n"
        "S13=GPIO2 SERVO CH8 50Hz\r\n"
        "S14=GPIO3 SERVO CH9 50Hz\r\n");

    fcConsoleStubClearCapture();
    feedText("resource candidates\r\n");
    processAll();
    expectedReset();
    expectedAppend("resource candidates\r\n");
    expectedAppend("### ERROR: resource expects a pin number\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(), "S01:"));

    runResourcePinCommand(0, "A00: ADC1 IN\r\n");
    runResourcePinCommand(1, "A01: SERVO6 OUT\r\n");
    runResourcePinCommand(2, "A02: SERVO9 OUT\r\n");
    runResourcePinCommand(3, "A03: SERVO10 OUT\r\n");
    runResourcePinCommand(4, "A04: SERVO7 OUT\r\n");
    runResourcePinCommand(5, "A05: SERVO8 OUT\r\n");
    runResourcePinCommand(6, "A06: SERIAL2 UART TX\r\n");
    runResourcePinCommand(7, "A07: SERIAL2 UART RX\r\n");
    runResourcePinCommand(8, "A08: LED STRIP \r\n");
    runResourcePinCommand(15, "A15: STATUS LED \r\n");
    runResourcePinCommand(17, "A17: SERIAL1 UART RX\r\n");
    runResourcePinCommand(20, "A20: MOTOR1 OUT\r\n");

    fcConsoleStubClearCapture();
    feedText("resource\r\n");
    processAll();
    expectedReset();
    expectedAppend("resource\r\n");
    expectedAppend("IO:\r\n----------------------\r\n");
    for (int pin = 0; pin < 31; ++pin) {
        const char *lineText = NULL;

        switch (pin) {
        case 0: lineText = "A00: ADC1 IN\r\n"; break;
        case 1: lineText = "A01: SERVO6 OUT\r\n"; break;
        case 2: lineText = "A02: SERVO9 OUT\r\n"; break;
        case 3: lineText = "A03: SERVO10 OUT\r\n"; break;
        case 4: lineText = "A04: SERVO7 OUT\r\n"; break;
        case 5: lineText = "A05: SERVO8 OUT\r\n"; break;
        case 6: lineText = "A06: SERIAL2 UART TX\r\n"; break;
        case 7: lineText = "A07: SERIAL2 UART RX\r\n"; break;
        case 8: lineText = "A08: LED STRIP \r\n"; break;
        case 9: lineText = "A09: SERVO5 OUT\r\n"; break;
        case 14: lineText = "A14: SERVO4 OUT\r\n"; break;
        case 15: lineText = "A15: STATUS LED \r\n"; break;
        case 17: lineText = "A17: SERIAL1 UART RX\r\n"; break;
        case 18: lineText = "A18: SERVO3 OUT\r\n"; break;
        case 19: lineText = "A19: SERVO2 OUT\r\n"; break;
        case 20: lineText = "A20: MOTOR1 OUT\r\n"; break;
        default:
            (void)snprintf(line, sizeof(line), "A%02d: FREE \r\n", pin);
            lineText = line;
            break;
        }
        expectedAppend(lineText);
    }
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(), "I2C"));
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(), "UNASSIGNED"));
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(), "S01:"));

    assertReportStateUnchanged(&before);
}

static void test_candidate_invalid_arguments_unchanged(void)
{
    enterCli();
    fcConsoleStubClearCapture();
    feedText("resource nope\r\n");
    processAll();
    expectedReset();
    expectedAppend("resource nope\r\n");
    expectedAppend("### ERROR: resource expects a pin number\r\n");
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("resource 31\r\n");
    processAll();
    expectedReset();
    expectedAppend("resource 31\r\n");
    expectedAppend("### ERROR: resource expects a pin number\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_pending_config_not_shown_until_reboot(void)
{
    char err[96] = "";
    serialConfig_t serial;

    TEST_ASSERT_TRUE(outputModelBootResolve());
    outputConfigMarkBootFrozen();
    paramSetRuntimeGuard(outputParamRuntimeGuard);

    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", 1, NULL));
    TEST_ASSERT_TRUE(paramSetU32Bits(
        "feature_mask", (uint32_t)(featureMask() | FEATURE_VBAT)));
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 1, NULL));
    TEST_ASSERT_TRUE(portConfigApplyPort(1u, SERIAL_FUNCTION_GPS, NULL, err,
                                         sizeof(err)));
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&serial));
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_GPS,
                             serial.portConfigs[serialPortToRow(1u)]
                                 .functionMask);
    TEST_ASSERT_EQUAL_UINT32(0u,
        serialConfigActive()->portConfigs[serialPortToRow(1u)].functionMask);

    enterCli();
    fcConsoleStubClearCapture();
    runResourcePinCommand(8, "A08: FREE \r\n");
    runResourcePinCommand(0, "A00: FREE \r\n");
    runResourcePinCommand(6, "A06: FREE \r\n");
    runResourceCommand("resource output\r\n", "OUT:\r\n");

    outputConfigTestSetBootFrozen(false);
    paramSetRuntimeGuard(NULL);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    fcConsoleStubClearCapture();
    runResourcePinCommand(8, "A08: LED STRIP \r\n");
    runResourcePinCommand(0, "A00: ADC1 IN\r\n");
    runResourcePinCommand(6, "A06: SERIAL2 UART TX\r\n");
    runResourcePinCommand(7, "A07: SERIAL2 UART RX\r\n");
}

static void test_esc_meters_free_gpio0_1_in_resource(void)
{
    enterCli();
    enableAdcMeterOptions();
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 2, NULL));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(1u, outputModelBootSnapshot()->bootAdcVbatChannel);
    TEST_ASSERT_EQUAL_UINT8(2u, outputModelBootSnapshot()->bootAdcCurrentChannel);
    runResourcePinCommand(0, "A00: ADC1 IN\r\n");
    runResourcePinCommand(1, "A01: ADC2 IN\r\n");

    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", 2, NULL));
    TEST_ASSERT_TRUE(paramSet("current_meter_type", 4, NULL));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootAdcVbatChannel);
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootAdcCurrentChannel);
    runResourcePinCommand(0, "A00: FREE \r\n");
    runResourcePinCommand(1, "A01: FREE \r\n");
    runResourceCommand("resource output\r\n", "OUT:\r\n");

    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("current_meter_type", 5, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 2, NULL));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    runResourcePinCommand(0, "A00: FREE \r\n");
    runResourcePinCommand(1, "A01: ADC2 IN\r\n");
}

static void test_actual_like_esc_config_resource_uses_allocation_index(void)
{
    char err[96] = "";
    motorMixer_t motor = {65536, 0, 0, 0};
    const servoMixer_t terminator = {0, INPUT_RC_ROLL, 0, 0, -1};
    const outputCandidatePlan_t *plan;

    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 1, NULL));
    enableAdcMeterOptions();
    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", 2, NULL));
    TEST_ASSERT_TRUE(paramSet("current_meter_type", 4, NULL));
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 2, NULL));
    TEST_ASSERT_TRUE(paramSet("serialrx_provider", PORT_PROVIDER_SBUS, NULL));
    TEST_ASSERT_TRUE(portConfigApplyPort(0u, SERIAL_FUNCTION_TELEMETRY_IBUS,
                                         NULL, err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigApplyPort(1u, SERIAL_FUNCTION_RX_SERIAL, NULL,
                                         err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigApplyPort(2u, SERIAL_FUNCTION_ESCSERIAL, NULL,
                                         err, sizeof(err)));

    motorProfileReset();
    TEST_ASSERT_TRUE(motorMixerSet(0, &motor));
    for (uint8_t i = 0; i < MAX_SERVO_RULES; ++i) {
        servoMixer_t rule = terminator;

        if (i < 7u) {
            rule.targetChannel = (uint8_t)i;
            rule.inputSource = INPUT_RC_ROLL;
            rule.rate = 100;
        }
        TEST_ASSERT_TRUE(servoMixerSet(i, &rule));
    }
    loadCustomServoMixer();
    TEST_ASSERT_TRUE(outputModelBootResolve());
    plan = outputModelPlan();
    TEST_ASSERT_EQUAL_UINT8(8u, plan->activeCount);
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootAdcVbatChannel);
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootAdcCurrentChannel);

    enterCli();
    runResourceCommand(
        "resource output\r\n",
        "OUT:\r\n"
        "S1=GPIO20 MOTOR CH0 333Hz\r\n"
        "S2=GPIO19 SERVO CH1 50Hz\r\n"
        "S3=GPIO18 SERVO CH2 50Hz\r\n"
        "S4=GPIO14 SERVO CH3 50Hz\r\n"
        "S5=GPIO9 SERVO CH4 50Hz\r\n"
        "S6=GPIO0 SERVO CH5 50Hz\r\n"
        "S7=GPIO1 SERVO CH6 50Hz\r\n"
        "S10=GPIO5 SERVO CH7 50Hz\r\n");
    runResourcePinCommand(20, "A20: MOTOR1 OUT\r\n");
    runResourcePinCommand(19, "A19: SERVO2 OUT\r\n");
    runResourcePinCommand(18, "A18: SERVO3 OUT\r\n");
    runResourcePinCommand(14, "A14: SERVO4 OUT\r\n");
    runResourcePinCommand(9, "A09: SERVO5 OUT\r\n");
    runResourcePinCommand(0, "A00: SERVO6 OUT\r\n");
    runResourcePinCommand(1, "A01: SERVO7 OUT\r\n");
    runResourcePinCommand(5, "A05: SERVO8 OUT\r\n");
    runResourcePinCommand(8, "A08: LED STRIP \r\n");
    runResourcePinCommand(7, "A07: SERIAL2 UART RX\r\n");
    runResourcePinCommand(4, "A04: SERIAL3 UART RX\r\n");
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_default_resource_static_and_runtime_only);
    RUN_TEST(test_n5_report_matches_candidate_plan);
    RUN_TEST(test_candidate_invalid_arguments_unchanged);
    RUN_TEST(test_pending_config_not_shown_until_reboot);
    RUN_TEST(test_esc_meters_free_gpio0_1_in_resource);
    RUN_TEST(test_actual_like_esc_config_resource_uses_allocation_index);
    return UNITY_END();
}
