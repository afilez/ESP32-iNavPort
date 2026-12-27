#include "unity.h"

#if defined(CONFIG_TARGET_FC_C6_NOGYRO)
#error "GY87 resource test must not inherit FC_C6_NOGYRO"
#endif
#if defined(CONFIG_TARGET_FC_S3_GY87)
#error "GY87 resource test must not inherit FC_S3_GY87"
#endif
#if !defined(CONFIG_TARGET_FC_C6_GY87) || !CONFIG_TARGET_FC_C6_GY87
#error "GY87 resource test requires CONFIG_TARGET_FC_C6_GY87=1"
#endif

#define main legacy_test_console_main
#include "test_console.c"
#undef main

#include "pwm/output_candidate.h"
#include "pwm/output_model.h"

#include <stddef.h>
#include <stdio.h>
#include <string.h>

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

static void configureActualBoardPorts(void)
{
    char err[96] = "";

    TEST_ASSERT_TRUE(paramSet("serialrx_provider", PORT_PROVIDER_SBUS, NULL));
    TEST_ASSERT_TRUE(portConfigApplyPort(0u, SERIAL_FUNCTION_TELEMETRY_IBUS,
                                         NULL, err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigApplyPort(1u, SERIAL_FUNCTION_RX_SERIAL, NULL,
                                         err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigApplyPort(2u, SERIAL_FUNCTION_ESCSERIAL, NULL,
                                         err, sizeof(err)));
}

static void test_default_adc_meters_claim_adc_pins_in_resource(void)
{
    TEST_ASSERT_TRUE(outputModelBootResolve());
    enterCli();
    runResourcePinCommand(0, "A00: ADC1 IN\r\n");
    runResourcePinCommand(1, "A01: ADC2 IN\r\n");
}

static void test_esc_meters_free_adc_pins_in_resource(void)
{
    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", VOLTAGE_SENSOR_ESC, NULL));
    TEST_ASSERT_TRUE(paramSet("current_meter_type", CURRENT_SENSOR_ESC, NULL));
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 2, NULL));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootAdcVbatChannel);
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootAdcCurrentChannel);
    enterCli();
    runResourcePinCommand(0, "A00: FREE \r\n");
    runResourcePinCommand(1, "A01: FREE \r\n");
    runResourceCommand("resource output\r\n", "OUT:\r\n");
}

static void test_actual_like_esc_config_resource_allocation_labels(void)
{
    const outputCandidatePlan_t *plan;

    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", VOLTAGE_SENSOR_ESC, NULL));
    TEST_ASSERT_TRUE(paramSet("current_meter_type", CURRENT_SENSOR_ESC, NULL));
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 2, NULL));
    configureActualBoardPorts();
    TEST_ASSERT_TRUE(installResourceMixer(1u, 7u));
    plan = outputModelPlan();
    TEST_ASSERT_EQUAL_UINT8(8u, plan->activeCount);
    for (uint8_t i = 0u; i < 8u; ++i) {
        TEST_ASSERT_EQUAL_UINT8(i, plan->outputs[i].hardwareChannel);
    }

    enterCli();
    runResourceCommand(
        "resource output\r\n",
        "OUT:\r\n"
        "S1=GPIO20 MOTOR CH0 400Hz\r\n"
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
    RUN_TEST(test_default_adc_meters_claim_adc_pins_in_resource);
    RUN_TEST(test_esc_meters_free_adc_pins_in_resource);
    RUN_TEST(test_actual_like_esc_config_resource_allocation_labels);
    return UNITY_END();
}
