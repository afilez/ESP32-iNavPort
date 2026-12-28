/*
 * FC_C6_NOGYRO target defaults and capability host test.
 */
#include "unity.h"

#if defined(CONFIG_TARGET_FC_C6_GY87)
#error "NOGYRO test must not inherit FC_C6_GY87"
#endif
#if !defined(CONFIG_TARGET_FC_C6_NOGYRO) || !CONFIG_TARGET_FC_C6_NOGYRO
#error "NOGYRO test requires CONFIG_TARGET_FC_C6_NOGYRO=1"
#endif

#include "config/feature_map.h"
#include "config/param.h"
#include "config/param_defaults.h"
#include "config/port_config.h"
#include "pwm/output_candidate.h"
#include "target_config.h"

#include <stdint.h>
#include <string.h>

#if defined(TARGET_I2C_PORT) || defined(TARGET_I2C_SDA) || defined(TARGET_I2C_SCL)
#error "FC_C6_NOGYRO must not define TARGET_I2C_*"
#endif

static const outputCandidateDescriptor_t s_candidates[] =
    TARGET_OUTPUT_CANDIDATES;

void setUp(void)
{
    TEST_ASSERT_TRUE(paramInit());
    portConfigInit();
    TEST_ASSERT_TRUE(featureInit());
}

void tearDown(void)
{
}

static void assertParam(const char *name, int32_t expected)
{
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramGet(name, &value));
    TEST_ASSERT_EQUAL_INT32(expected, value);
}

static void test_target_capabilities_and_name(void)
{
    TEST_ASSERT_EQUAL_STRING("FC_C6_NOGYRO", TARGET_NAME);
    TEST_ASSERT_EQUAL_INT(1, TARGET_OUTPUT_MODEL_CANDIDATE_S);
    TEST_ASSERT_EQUAL_INT(0, TARGET_SENSOR_SUPPORT);
    TEST_ASSERT_EQUAL_INT(0, TARGET_I2C_SUPPORT);
    TEST_ASSERT_EQUAL_INT(12, TARGET_PWM_CHANNELS);
    TEST_ASSERT_EQUAL_INT(14, TARGET_OUTPUT_CANDIDATE_COUNT);
    TEST_ASSERT_TRUE(TARGET_OUTPUT_CANDIDATE_COUNT <= OUTPUT_CANDIDATE_CAPACITY);
    TEST_ASSERT_EQUAL_INT(333, TARGET_MOTOR_PWM_HZ);
    TEST_ASSERT_EQUAL_INT(16, TARGET_PORT0_TX);
    TEST_ASSERT_EQUAL_INT(17, TARGET_PORT0_RX);
    TEST_ASSERT_EQUAL_INT(100000, TARGET_PORT0_BAUD);
    TEST_ASSERT_EQUAL_INT(6, TARGET_PORT1_TX);
    TEST_ASSERT_EQUAL_INT(7, TARGET_PORT1_RX);
    TEST_ASSERT_EQUAL_INT(4, TARGET_LP_UART_RX);
    TEST_ASSERT_EQUAL_INT(5, TARGET_LP_UART_TX);
    TEST_ASSERT_EQUAL_INT(1, TARGET_LP_UART_TX_ENABLE);
    TEST_ASSERT_EQUAL_INT(8, TARGET_LED_STRIP_GPIO);
    TEST_ASSERT_EQUAL_INT(15, TARGET_STATUS_LED_GPIO);
    TEST_ASSERT_EQUAL_INT(0, ADC_CHANNEL_1_PIN);
    TEST_ASSERT_EQUAL_INT(1, ADC_CHANNEL_2_PIN);
}

static void test_candidate_table_s1_to_s14(void)
{
    static const int8_t expectedPins[] = {
        20, 19, 18, 14, 9, 0, 1, 8, 4, 5, 6, 7, 2, 3,
    };
    static const uint16_t expectedCaps[] = {
        OUTPUT_CANDIDATE_CAP_PWM,
        OUTPUT_CANDIDATE_CAP_PWM,
        OUTPUT_CANDIDATE_CAP_PWM,
        OUTPUT_CANDIDATE_CAP_PWM,
        OUTPUT_CANDIDATE_CAP_PWM,
        OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_ADC,
        OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_ADC,
        OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_LED_STRIP,
        OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_UART_RX,
        OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_UART_TX,
        OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_UART_TX,
        OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_UART_RX,
        OUTPUT_CANDIDATE_CAP_PWM,
        OUTPUT_CANDIDATE_CAP_PWM,
    };
    static const uint8_t expectedTimers[] = {
        0, 1, 1, 1, 1, 2, 2, 3, 4, 4, 5, 5, 6, 6,
    };
    static const uint16_t expectedUsage[] = {
        OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
        OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
        OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
        OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
        OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
        OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
        OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
        OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO |
            OUTPUT_CANDIDATE_USE_LED,
        OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
        OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
        OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
        OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
        OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
        OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
    };

    TEST_ASSERT_EQUAL_size_t(14u, sizeof(s_candidates) / sizeof(s_candidates[0]));
    for (uint8_t i = 0; i < TARGET_OUTPUT_CANDIDATE_COUNT; ++i) {
        TEST_ASSERT_EQUAL_INT8(expectedPins[i], s_candidates[i].pin);
        TEST_ASSERT_EQUAL_HEX16(expectedCaps[i], s_candidates[i].capabilities);
        TEST_ASSERT_EQUAL_UINT8(expectedTimers[i], s_candidates[i].virtualTimer);
        TEST_ASSERT_TRUE(s_candidates[i].virtualTimer <= 6u);
        TEST_ASSERT_EQUAL_HEX16(expectedUsage[i],
                                s_candidates[i].allowedUsage);
        TEST_ASSERT_NOT_EQUAL_INT8(15, s_candidates[i].pin);
        TEST_ASSERT_NOT_EQUAL_INT8(16, s_candidates[i].pin);
        TEST_ASSERT_NOT_EQUAL_INT8(17, s_candidates[i].pin);
        TEST_ASSERT_EQUAL_HEX16(0u, s_candidates[i].capabilities &
                                       (OUTPUT_CANDIDATE_CAP_STATUS_LED |
                                        OUTPUT_CANDIDATE_CAP_I2C));
    }
    TEST_ASSERT_EQUAL_UINT8(0u, s_candidates[0].virtualTimer);
    for (uint8_t i = 1; i <= 4; ++i) {
        TEST_ASSERT_EQUAL_UINT8(1u, s_candidates[i].virtualTimer);
    }
    TEST_ASSERT_EQUAL_UINT8(3u, s_candidates[7].virtualTimer);
    TEST_ASSERT_EQUAL_UINT8(4u, s_candidates[8].virtualTimer);
    TEST_ASSERT_EQUAL_UINT8(4u, s_candidates[9].virtualTimer);
    TEST_ASSERT_EQUAL_UINT8(5u, s_candidates[10].virtualTimer);
    TEST_ASSERT_EQUAL_UINT8(5u, s_candidates[11].virtualTimer);
    TEST_ASSERT_EQUAL_UINT8(6u, s_candidates[12].virtualTimer);
    TEST_ASSERT_EQUAL_UINT8(6u, s_candidates[13].virtualTimer);
    TEST_ASSERT_EQUAL_INT8(0, s_candidates[5].pin);
    TEST_ASSERT_EQUAL_INT8(1, s_candidates[6].pin);
    TEST_ASSERT_EQUAL_INT8(8, s_candidates[7].pin);
    TEST_ASSERT_EQUAL_INT8(4, s_candidates[8].pin);
    TEST_ASSERT_EQUAL_INT8(5, s_candidates[9].pin);
    TEST_ASSERT_EQUAL_INT8(6, s_candidates[10].pin);
    TEST_ASSERT_EQUAL_INT8(7, s_candidates[11].pin);
    TEST_ASSERT_EQUAL_INT8(2, s_candidates[12].pin);
    TEST_ASSERT_EQUAL_INT8(3, s_candidates[13].pin);
}

static void test_port_default_matrix(void)
{
    portConfig_t cfg;
    char err[96] = "";

    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_STRING("", err);
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_SERIAL_RX, cfg.ports[0].function);
    TEST_ASSERT_EQUAL_INT(PORT_PROVIDER_SBUS, cfg.ports[0].provider);
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_RX_SERIAL,
                             cfg.ports[0].functionMask);
    TEST_ASSERT_EQUAL_UINT32(100000u, cfg.ports[0].baud);
    TEST_ASSERT_EQUAL_INT(SERIAL_COMM_SIMPLEX_RX, cfg.ports[0].commMode);
    TEST_ASSERT_TRUE(cfg.ports[0].rxInvert);
    TEST_ASSERT_FALSE(cfg.ports[0].txInvert);
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_NONE, cfg.ports[1].function);
    TEST_ASSERT_EQUAL_UINT32(0u, cfg.ports[1].functionMask);
    TEST_ASSERT_EQUAL_UINT32(0u, cfg.ports[1].baud);
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_NONE, cfg.ports[2].function);
    TEST_ASSERT_EQUAL_UINT32(0u, cfg.ports[2].functionMask);
    TEST_ASSERT_EQUAL_UINT32(0u, cfg.ports[2].baud);
    TEST_ASSERT_EQUAL_INT(PORT_PROVIDER_SBUS, cfg.serialRxProvider);
    TEST_ASSERT_EQUAL_UINT8(0u, cfg.serialRxUart);
    TEST_ASSERT_TRUE(cfg.serialRxInvert);
}

static void test_parameter_defaults(void)
{
    const int32_t expectedMask =
        (int32_t)(FEATURE_OSD | FEATURE_PWM_OUTPUT_ENABLE | FEATURE_TELEMETRY);

    TEST_ASSERT_EQUAL_INT(387, g_paramDefaultCount);
    TEST_ASSERT_EQUAL_INT(g_paramDefaultCount, paramCount());
    assertParam("serial_port_0_function", PORT_FUNCTION_SERIAL_RX);
    assertParam("serial_port_1_function", PORT_FUNCTION_NONE);
    assertParam("serial_port_2_function", PORT_FUNCTION_NONE);
    assertParam("serial_port_3_function", PORT_FUNCTION_NONE);
    assertParam("serial_port_0_baud", 100000);
    assertParam("serial_port_1_baud", 0);
    assertParam("serial_port_2_baud", 0);
    assertParam("serial_port_3_baud", 0);
    assertParam("serialrx_provider", PORT_PROVIDER_SBUS);
    assertParam("serialrx_uart", 0);
    assertParam("receiver_type", 1);
    assertParam("vbat_meter_type", 0);
    assertParam("current_meter_type", 0);
    assertParam("vbat_adc_channel", 0);
    assertParam("current_adc_channel", 0);
    assertParam("feature_led_strip", 0);
    assertParam("feature_status_led", 0);
    assertParam("feature_mask", expectedMask);
    assertParam("servo_protocol", 0);
    assertParam("report_cell_voltage", 0);
    assertParam("acc_hardware", 0);
    assertParam("baro_hardware", 0);
    assertParam("mag_hardware", 0);
    assertParam("pitot_hardware", 0);
    assertParam("rangefinder_hardware", 0);
    assertParam("opflow_hardware", 0);
    TEST_ASSERT_EQUAL_UINT32((uint32_t)expectedMask, featureMask());
    TEST_ASSERT_FALSE(feature(FEATURE_LED_STRIP));
    TEST_ASSERT_FALSE(feature(FEATURE_VBAT));
    TEST_ASSERT_FALSE(feature(FEATURE_CURRENT_METER));
    TEST_ASSERT_TRUE(feature(FEATURE_OSD));
    TEST_ASSERT_TRUE(feature(FEATURE_PWM_OUTPUT_ENABLE));
    TEST_ASSERT_TRUE(feature(FEATURE_TELEMETRY));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_target_capabilities_and_name);
    RUN_TEST(test_candidate_table_s1_to_s14);
    RUN_TEST(test_port_default_matrix);
    RUN_TEST(test_parameter_defaults);
    return UNITY_END();
}
