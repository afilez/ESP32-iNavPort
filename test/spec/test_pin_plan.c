/*
 * Pin priority plan tests (Stage C).
 *
 * The resolver is exercised directly with synthetic requests; the builder is
 * checked against the FC_C6_GY87 target macros and the live serialConfig so the
 * LP UART capability/default split stays visible.
 */
#include "unity.h"

#include "config/feature_map.h"
#include "param.h"
#include "pin_plan.h"
#include "port_config.h"
#include "pwm/output_slot.h"
#include "sensors/battery.h"
#include "target_config.h"

#include <string.h>

static uint8_t s_requiredMotor = 1;
static uint8_t s_requiredServo = 8;

uint8_t mixerGetRequiredMotorOutputs(void)
{
    return s_requiredMotor;
}

uint8_t mixerGetRequiredServoOutputs(void)
{
    return s_requiredServo;
}

void setUp(void)
{
    s_requiredMotor = 1;
    s_requiredServo = 8;
    TEST_ASSERT_TRUE(paramInit());
}

void tearDown(void)
{
}

static const pinPlanRequest_t *findRequest(const pinPlanRequest_t *requests,
                                           size_t count, pinOwner_t owner,
                                           uint8_t index)
{
    for (size_t i = 0; i < count; ++i) {
        if (requests[i].owner == owner && requests[i].index == index) {
            return &requests[i];
        }
    }
    return NULL;
}

static void test_no_valid_plan_returns_no_slot_pins(void)
{
    TEST_ASSERT_EQUAL_INT8(-1, pinPlanPwmSlotPin(0));
    TEST_ASSERT_FALSE(pinPlanRefresh(NULL));
    TEST_ASSERT_EQUAL_INT8(-1, pinPlanPwmSlotPin(0));
    TEST_ASSERT_EQUAL_INT8(-1,
                           pinPlanPwmSlotPin((uint8_t)PIN_RESOURCE_MAX_OUTPUTS));
    TEST_ASSERT_TRUE(strlen(pinPlanLastError()) > 0u);
}

static void test_uart_tx_steals_servo_pin(void)
{
    pinPlanRequest_t requests[] = {
        { 9, PIN_OWNER_SERVO, 0u, PIN_PRIORITY_SERVO, false, false },
        { 9, PIN_OWNER_UART_TX, 0u, PIN_PRIORITY_UART, true, false },
        { 10, PIN_OWNER_SERVO, 1u, PIN_PRIORITY_SERVO, false, false },
    };
    pinPlan_t plan;
    char err[160] = "";

    TEST_ASSERT_TRUE(pinPlanResolve(requests, 3u, &plan, err, sizeof(err)));
    TEST_ASSERT_TRUE(plan.valid);
    TEST_ASSERT_EQUAL_INT(PIN_OWNER_UART_TX, plan.owner[9]);
    TEST_ASSERT_EQUAL_INT8(9, plan.uartTx[0]);
    TEST_ASSERT_TRUE(plan.uartTxEnabled[0]);
    TEST_ASSERT_EQUAL_UINT8(outputSlotCount(), plan.pwmSlotCount);
    TEST_ASSERT_EQUAL_INT8(-1, plan.pwmSlotPins[0]);
    TEST_ASSERT_EQUAL_INT8(10, plan.pwmSlotPins[1]);
    TEST_ASSERT_EQUAL_UINT8(1u, plan.droppedCount);
    TEST_ASSERT_EQUAL_STRING("", err);
}

static void test_i2c_conflict_with_required_uart_is_error(void)
{
    pinPlanRequest_t requests[] = {
        { 5, PIN_OWNER_UART_TX, 1u, PIN_PRIORITY_UART, true, false },
        { 5, PIN_OWNER_I2C, 0u, PIN_PRIORITY_I2C, true, false },
    };
    pinPlan_t plan;
    char err[160] = "";

    memset(&plan, 0, sizeof(plan));
    TEST_ASSERT_FALSE(pinPlanResolve(requests, 2u, &plan, err, sizeof(err)));
    TEST_ASSERT_NOT_NULL(strstr(err, "5"));
    TEST_ASSERT_NOT_NULL(strstr(err, "UART_TX"));
    TEST_ASSERT_NOT_NULL(strstr(err, "I2C"));
    TEST_ASSERT_EQUAL_INT(PIN_OWNER_NONE, plan.owner[5]);
    TEST_ASSERT_FALSE(plan.valid);
}

static void test_status_led_conflict_is_error(void)
{
    pinPlanRequest_t requests[] = {
        { 15, PIN_OWNER_SERVO, 0u, PIN_PRIORITY_SERVO, false, false },
        { 15, PIN_OWNER_STATUS_LED, 0u, PIN_PRIORITY_STATUS_LED, false, true },
    };
    pinPlan_t plan;
    char err[160] = "";

    TEST_ASSERT_FALSE(pinPlanResolve(requests, 2u, &plan, err, sizeof(err)));
    TEST_ASSERT_NOT_NULL(strstr(err, "STATUS_LED"));
    TEST_ASSERT_NOT_NULL(strstr(err, "exclusive"));
}

static void test_missing_pad_required_is_error(void)
{
    pinPlanRequest_t request = {
        -1, PIN_OWNER_UART_TX, 2u, PIN_PRIORITY_UART, true, false
    };
    pinPlan_t plan;
    char err[160] = "";

    TEST_ASSERT_FALSE(pinPlanResolve(&request, 1u, &plan, err, sizeof(err)));
    TEST_ASSERT_NOT_NULL(strstr(err, "-1"));
    TEST_ASSERT_NOT_NULL(strstr(err, "UART_TX"));
    TEST_ASSERT_NOT_NULL(strstr(err, "2"));
    TEST_ASSERT_NOT_NULL(strstr(err, "not present"));
}

static void test_missing_pad_optional_is_dropped(void)
{
    pinPlanRequest_t request = {
        -1, PIN_OWNER_SERVO, 0u, PIN_PRIORITY_SERVO, false, false
    };
    pinPlan_t plan;
    char err[160] = "";

    TEST_ASSERT_TRUE(pinPlanResolve(&request, 1u, &plan, err, sizeof(err)));
    TEST_ASSERT_EQUAL_UINT8(outputSlotCount(), plan.pwmSlotCount);
    TEST_ASSERT_EQUAL_INT8(-1, plan.pwmSlotPins[0]);
    TEST_ASSERT_EQUAL_UINT8(1u, plan.droppedCount);
}

static void test_serial_rx_crsf_requests_both_pads(void)
{
    serialConfig_t cfg;
    pinPlanRequest_t requests[PIN_PLAN_MAX_REQUESTS];
    pinPlan_t plan;
    const pinPlanRequest_t *rx;
    const pinPlanRequest_t *tx;
    size_t count = 0;
    char err[160] = "";

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&cfg));
    cfg.serialRxProvider = PORT_PROVIDER_CRSF;
    TEST_ASSERT_TRUE(pinPlanBuild(&cfg, requests, PIN_PLAN_MAX_REQUESTS,
                                  &count, err, sizeof(err)));

    rx = findRequest(requests, count, PIN_OWNER_UART_RX, 0u);
    tx = findRequest(requests, count, PIN_OWNER_UART_TX, 0u);
    TEST_ASSERT_NOT_NULL(rx);
    TEST_ASSERT_NOT_NULL(tx);
    TEST_ASSERT_TRUE(tx->required);
#if defined(TARGET_PORT0_TX)
    TEST_ASSERT_EQUAL_INT8(TARGET_PORT0_TX, tx->pin);
#endif

    TEST_ASSERT_TRUE(pinPlanResolve(requests, count, &plan, err, sizeof(err)));
    TEST_ASSERT_TRUE(plan.uartRxEnabled[0]);
    TEST_ASSERT_TRUE(plan.uartTxEnabled[0]);
    TEST_ASSERT_EQUAL_INT8(tx->pin, plan.uartTx[0]);
}

static void test_serial_rx_ibus_requests_both_pads(void)
{
    serialConfig_t cfg;
    pinPlanRequest_t requests[PIN_PLAN_MAX_REQUESTS];
    pinPlan_t plan;
    const pinPlanRequest_t *tx;
    size_t count = 0;
    char err[160] = "";

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&cfg));
    cfg.serialRxProvider = PORT_PROVIDER_IBUS;
    cfg.portConfigs[serialPortToRow(0u)].functionMask =
        SERIAL_FUNCTION_RX_SERIAL | SERIAL_FUNCTION_TELEMETRY_IBUS;
    TEST_ASSERT_TRUE(pinPlanBuild(&cfg, requests, PIN_PLAN_MAX_REQUESTS,
                                  &count, err, sizeof(err)));

    tx = findRequest(requests, count, PIN_OWNER_UART_TX, 0u);
    TEST_ASSERT_NOT_NULL(tx);
    TEST_ASSERT_TRUE(tx->required);
    TEST_ASSERT_TRUE(pinPlanResolve(requests, count, &plan, err, sizeof(err)));
    TEST_ASSERT_TRUE(plan.uartTxEnabled[0]);
}

static void test_serial_rx_jetiexbus_requests_both_pads(void)
{
    serialConfig_t cfg;
    pinPlanRequest_t requests[PIN_PLAN_MAX_REQUESTS];
    pinPlan_t plan;
    const pinPlanRequest_t *rx;
    const pinPlanRequest_t *tx;
    size_t count = 0;
    char err[160] = "";

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&cfg));
    cfg.serialRxProvider = PORT_PROVIDER_JETIEXBUS;
    cfg.portConfigs[serialPortToRow(0u)].functionMask =
        SERIAL_FUNCTION_RX_SERIAL;
    TEST_ASSERT_TRUE(pinPlanBuild(&cfg, requests, PIN_PLAN_MAX_REQUESTS,
                                  &count, err, sizeof(err)));

    rx = findRequest(requests, count, PIN_OWNER_UART_RX, 0u);
    tx = findRequest(requests, count, PIN_OWNER_UART_TX, 0u);
    TEST_ASSERT_NOT_NULL(rx);
    TEST_ASSERT_NOT_NULL(tx);
    TEST_ASSERT_TRUE(rx->required);
    TEST_ASSERT_TRUE(tx->required);
    TEST_ASSERT_TRUE(pinPlanResolve(requests, count, &plan, err, sizeof(err)));
    TEST_ASSERT_TRUE(plan.uartRxEnabled[0]);
    TEST_ASSERT_TRUE(plan.uartTxEnabled[0]);
}

static void test_serial_rx_sbus_does_not_request_tx(void)
{
    serialConfig_t cfg;
    pinPlanRequest_t requests[PIN_PLAN_MAX_REQUESTS];
    pinPlan_t plan;
    size_t count = 0;
    char err[160] = "";

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&cfg));
    cfg.serialRxProvider = PORT_PROVIDER_SBUS;
    TEST_ASSERT_TRUE(pinPlanBuild(&cfg, requests, PIN_PLAN_MAX_REQUESTS,
                                  &count, err, sizeof(err)));
    TEST_ASSERT_NOT_NULL(findRequest(requests, count, PIN_OWNER_UART_RX, 0u));
    TEST_ASSERT_NULL(findRequest(requests, count, PIN_OWNER_UART_TX, 0u));

    TEST_ASSERT_TRUE(pinPlanResolve(requests, count, &plan, err, sizeof(err)));
    TEST_ASSERT_FALSE(plan.uartTxEnabled[0]);
    TEST_ASSERT_EQUAL_INT8(-1, plan.uartTx[0]);
}

static void test_builder_lp_tx_request_is_plan_driven(void)
{
    serialConfig_t cfg;
    pinPlanRequest_t requests[PIN_PLAN_MAX_REQUESTS];
    pinPlan_t plan;
    size_t count = 0;
    char err[160] = "";
    const pinPlanRequest_t *lpRx;
    const pinPlanRequest_t *lpTx;

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&cfg));
    TEST_ASSERT_TRUE(pinPlanBuild(&cfg, requests, PIN_PLAN_MAX_REQUESTS,
                                  &count, err, sizeof(err)));

    lpRx = findRequest(requests, count, PIN_OWNER_UART_RX, 2u);
    TEST_ASSERT_NOT_NULL(lpRx);
    TEST_ASSERT_TRUE(lpRx->required);
#if defined(TARGET_LP_UART_RX)
    TEST_ASSERT_EQUAL_INT8(TARGET_LP_UART_RX, lpRx->pin);
#endif

    TEST_ASSERT_TRUE(TARGET_LP_UART_TX_ENABLE == 1);
    lpTx = findRequest(requests, count, PIN_OWNER_UART_TX, 2u);
    TEST_ASSERT_NOT_NULL(lpTx);
    TEST_ASSERT_TRUE(lpTx->required);
    TEST_ASSERT_EQUAL_INT8(TARGET_LP_UART_TX, lpTx->pin);

    TEST_ASSERT_TRUE(pinPlanResolve(requests, count, &plan, err, sizeof(err)));
    TEST_ASSERT_TRUE(plan.uartTxEnabled[2]);
    TEST_ASSERT_EQUAL_INT8(TARGET_LP_UART_TX, plan.uartTx[2]);
    TEST_ASSERT_EQUAL_INT(PIN_OWNER_UART_TX, plan.owner[TARGET_LP_UART_TX]);
    for (uint8_t slot = 0; slot < plan.pwmSlotCount; ++slot) {
        TEST_ASSERT_NOT_EQUAL(TARGET_LP_UART_TX, plan.pwmSlotPins[slot]);
    }
}

static void test_builder_emits_required_missing_rx_and_tx(void)
{
#if !defined(TARGET_PORT1_TX) && !defined(TARGET_PORT1_RX)
    serialConfig_t cfg;
    pinPlanRequest_t requests[PIN_PLAN_MAX_REQUESTS];
    pinPlan_t plan;
    const pinPlanRequest_t *rx;
    const pinPlanRequest_t *tx;
    size_t count = 0;
    char err[160] = "";

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&cfg));
    cfg.portConfigs[1].functionMask = SERIAL_FUNCTION_MSP;
    TEST_ASSERT_TRUE(pinPlanBuild(&cfg, requests, PIN_PLAN_MAX_REQUESTS,
                                  &count, err, sizeof(err)));

    rx = findRequest(requests, count, PIN_OWNER_UART_RX, 1u);
    TEST_ASSERT_NOT_NULL(rx);
    TEST_ASSERT_EQUAL_INT8(-1, rx->pin);
    TEST_ASSERT_TRUE(rx->required);

    tx = findRequest(requests, count, PIN_OWNER_UART_TX, 1u);
    TEST_ASSERT_NOT_NULL(tx);
    TEST_ASSERT_EQUAL_INT8(-1, tx->pin);
    TEST_ASSERT_TRUE(tx->required);

    TEST_ASSERT_FALSE(pinPlanResolve(requests, count, &plan, err, sizeof(err)));
    TEST_ASSERT_NOT_NULL(strstr(err, "not present"));
#else
    TEST_IGNORE_MESSAGE("target defines port 1 pins");
#endif
}

static void test_builder_skips_wire_only_function(void)
{
    serialConfig_t cfg;
    pinPlanRequest_t requests[PIN_PLAN_MAX_REQUESTS];
    size_t count = 0;
    char err[160] = "";

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&cfg));
    cfg.portConfigs[serialPortToRow(1u)].functionMask =
        SERIAL_FUNCTION_TELEMETRY_LTM;

    TEST_ASSERT_TRUE(pinPlanBuild(&cfg, requests, PIN_PLAN_MAX_REQUESTS,
                                  &count, err, sizeof(err)));
    TEST_ASSERT_EQUAL_STRING("", err);
    TEST_ASSERT_NULL(findRequest(requests, count, PIN_OWNER_UART_RX, 1u));
    TEST_ASSERT_NULL(findRequest(requests, count, PIN_OWNER_UART_TX, 1u));
    TEST_ASSERT_NOT_NULL(findRequest(requests, count, PIN_OWNER_UART_RX, 0u));
    TEST_ASSERT_TRUE(pinPlanRefresh(&cfg));
}

static void test_sbus_output_requests_tx_only(void)
{
    serialConfig_t cfg;
    pinPlanRequest_t requests[PIN_PLAN_MAX_REQUESTS];
    pinPlan_t plan;
    const pinPlanRequest_t *tx;
    size_t count = 0;
    char err[160] = "";

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&cfg));
    cfg.portConfigs[serialPortToRow(2u)].functionMask =
        SERIAL_FUNCTION_SERVO_SERIAL;
    TEST_ASSERT_TRUE(pinPlanBuild(&cfg, requests, PIN_PLAN_MAX_REQUESTS,
                                  &count, err, sizeof(err)));
    TEST_ASSERT_NULL(findRequest(requests, count, PIN_OWNER_UART_RX, 2u));
    tx = findRequest(requests, count, PIN_OWNER_UART_TX, 2u);
    TEST_ASSERT_NOT_NULL(tx);
    TEST_ASSERT_TRUE(tx->required);
    TEST_ASSERT_TRUE(pinPlanResolve(requests, count, &plan, err, sizeof(err)));
    TEST_ASSERT_TRUE(plan.uartTxEnabled[2]);
    TEST_ASSERT_FALSE(plan.uartRxEnabled[2]);
}

static void test_rx_plus_sbus_output_requests_both_pads(void)
{
    serialConfig_t cfg;
    pinPlanRequest_t requests[PIN_PLAN_MAX_REQUESTS];
    pinPlan_t plan;
    const pinPlanRequest_t *rx;
    const pinPlanRequest_t *tx;
    size_t count = 0;
    char err[160] = "";

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&cfg));
    cfg.serialRxProvider = PORT_PROVIDER_SBUS;
    cfg.portConfigs[serialPortToRow(1u)].functionMask =
        SERIAL_FUNCTION_RX_SERIAL | SERIAL_FUNCTION_SERVO_SERIAL;
    TEST_ASSERT_TRUE(pinPlanBuild(&cfg, requests, PIN_PLAN_MAX_REQUESTS,
                                  &count, err, sizeof(err)));
    rx = findRequest(requests, count, PIN_OWNER_UART_RX, 1u);
    tx = findRequest(requests, count, PIN_OWNER_UART_TX, 1u);
    TEST_ASSERT_NOT_NULL(rx);
    TEST_ASSERT_NOT_NULL(tx);
    TEST_ASSERT_TRUE(rx->required);
    TEST_ASSERT_TRUE(tx->required);
    TEST_ASSERT_TRUE(pinPlanResolve(requests, count, &plan, err, sizeof(err)));
    TEST_ASSERT_TRUE(plan.uartRxEnabled[1]);
    TEST_ASSERT_TRUE(plan.uartTxEnabled[1]);
}

static void test_rx_plus_sbus_output_rejects_non_sbus_providers(void)
{
    static const portProvider_t providers[] = {
        PORT_PROVIDER_CRSF,
        PORT_PROVIDER_IBUS,
        PORT_PROVIDER_JETIEXBUS,
    };

    for (size_t i = 0; i < sizeof(providers) / sizeof(providers[0]); ++i) {
        serialConfig_t cfg;
        pinPlanRequest_t requests[PIN_PLAN_MAX_REQUESTS];
        size_t count = 0;
        char err[160] = "";

        TEST_ASSERT_TRUE(portConfigGetSerialConfig(&cfg));
        cfg.serialRxProvider = providers[i];
        cfg.portConfigs[serialPortToRow(1u)].functionMask =
            SERIAL_FUNCTION_RX_SERIAL | SERIAL_FUNCTION_SERVO_SERIAL;
        TEST_ASSERT_FALSE(pinPlanBuild(&cfg, requests, PIN_PLAN_MAX_REQUESTS,
                                       &count, err, sizeof(err)));
        TEST_ASSERT_NOT_NULL(strstr(err, "SBUS"));
    }
}

static void test_lp_half_duplex_requests_both_pads(void)
{
    serialConfig_t cfg;
    pinPlanRequest_t requests[PIN_PLAN_MAX_REQUESTS];
    pinPlan_t plan;
    const pinPlanRequest_t *rx;
    const pinPlanRequest_t *tx;
    size_t count = 0;
    char err[160] = "";

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&cfg));
    cfg.serialRxProvider = PORT_PROVIDER_IBUS;
    cfg.portConfigs[serialPortToRow(2u)].functionMask =
        SERIAL_FUNCTION_RX_SERIAL | SERIAL_FUNCTION_TELEMETRY_IBUS;
    TEST_ASSERT_TRUE(pinPlanBuild(&cfg, requests, PIN_PLAN_MAX_REQUESTS,
                                  &count, err, sizeof(err)));
    rx = findRequest(requests, count, PIN_OWNER_UART_RX, 2u);
    tx = findRequest(requests, count, PIN_OWNER_UART_TX, 2u);
    TEST_ASSERT_NOT_NULL(rx);
    TEST_ASSERT_NOT_NULL(tx);
    TEST_ASSERT_TRUE(rx->required);
    TEST_ASSERT_TRUE(tx->required);
    TEST_ASSERT_TRUE(pinPlanResolve(requests, count, &plan, err, sizeof(err)));
    TEST_ASSERT_TRUE(plan.uartRxEnabled[2]);
    TEST_ASSERT_TRUE(plan.uartTxEnabled[2]);
}

static uint8_t acceptedPwmSlots(const pinPlan_t *plan)
{
    uint8_t accepted = 0;

    for (uint8_t i = 0; i < plan->pwmSlotCount; ++i) {
        if (plan->pwmSlotPins[i] != -1) {
            ++accepted;
        }
    }
    return accepted;
}

static int8_t slotForPin(const pinPlan_t *plan, int pin)
{
    for (uint8_t i = 0; i < plan->pwmSlotCount; ++i) {
        if (outputSlotPin(i) == pin) {
            return (int8_t)i;
        }
    }
    return -1;
}

static void setFeatureMaskBits(uint32_t bits)
{
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramGet("feature_mask", &value));
    TEST_ASSERT_TRUE(paramSetU32Bits("feature_mask",
                                     (uint32_t)value | bits));
}

static void clearFeatureMaskBits(uint32_t bits)
{
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramGet("feature_mask", &value));
    TEST_ASSERT_TRUE(paramSetU32Bits("feature_mask",
                                     (uint32_t)value & ~bits));
}

static void configureActualBoardSerial(serialConfig_t *cfg)
{
    char err[160] = "";

    TEST_ASSERT_TRUE(paramSet("serialrx_provider", PORT_PROVIDER_SBUS, NULL));
    TEST_ASSERT_TRUE(portConfigApplyPort(0u, SERIAL_FUNCTION_TELEMETRY_IBUS,
                                         NULL, err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigApplyPort(1u, SERIAL_FUNCTION_RX_SERIAL, NULL,
                                         err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigApplyPort(2u, SERIAL_FUNCTION_ESCSERIAL, NULL,
                                         err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(cfg));
}

static void test_target_output_slots_are_nine_candidates(void)
{
#if defined(TARGET_OUTPUT_SLOT_COUNT)
    static const int8_t expectedPins[9] = {20, 19, 18, 14, 9, 0, 1, 6, 7};

    TEST_ASSERT_EQUAL_INT(1, TARGET_OUTPUT_MODEL_CANDIDATE_S);
    TEST_ASSERT_EQUAL_UINT8(12, TARGET_OUTPUT_CANDIDATE_COUNT);
    TEST_ASSERT_EQUAL_UINT8(9, TARGET_PWM_CHANNELS);
    TEST_ASSERT_EQUAL_UINT8(9, outputSlotCount());
    TEST_ASSERT_EQUAL_UINT8(9, TARGET_OUTPUT_SLOT_COUNT);
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_DOMAIN_MOTOR, outputSlotDomain(0));
    for (uint8_t i = 0; i < 9; ++i) {
        TEST_ASSERT_EQUAL_INT(expectedPins[i], outputSlotPin(i));
        if (i > 0) {
            TEST_ASSERT_EQUAL_UINT8(OUTPUT_DOMAIN_SERVO, outputSlotDomain(i));
        }
    }
#else
    TEST_IGNORE_MESSAGE("target has no output slots");
#endif
}

static void test_pwm_slots_follow_slot_order_when_unblocked(void)
{
#if defined(TARGET_OUTPUT_SLOT_COUNT)
    serialConfig_t cfg;
    uint8_t count;

    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 0, NULL));
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&cfg));
    cfg.portConfigs[serialPortToRow(1u)].functionMask = 0u;
    TEST_ASSERT_TRUE(pinPlanRefresh(&cfg));
    count = outputSlotCount();
    TEST_ASSERT_EQUAL_UINT8(count, pinPlanGet()->pwmSlotCount);
    for (uint8_t i = 0; i < count; ++i) {
        TEST_ASSERT_EQUAL_INT8(outputSlotPin(i), pinPlanPwmSlotPin(i));
    }
    TEST_ASSERT_EQUAL_UINT8(count, acceptedPwmSlots(pinPlanGet()));
    TEST_ASSERT_EQUAL_INT8(-1,
                           pinPlanPwmSlotPin((uint8_t)PIN_RESOURCE_MAX_OUTPUTS));
#else
    TEST_IGNORE_MESSAGE("target has no output slots");
#endif
}

static void test_active_mixer_demand_limits_pwm_requests(void)
{
#if defined(ADC_CHANNEL_1_PIN) && defined(TARGET_PORT1_TX)
    serialConfig_t cfg;
    const pinPlan_t *plan;

    s_requiredMotor = 1;
    s_requiredServo = 3;
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&cfg));
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 2, NULL));
    TEST_ASSERT_TRUE(pinPlanRefresh(&cfg));
    plan = pinPlanGet();

    TEST_ASSERT_EQUAL_UINT8(4u, acceptedPwmSlots(plan));
    TEST_ASSERT_EQUAL_INT8(ADC_CHANNEL_1_PIN, pinPlanAdcPin(ADC_CHN_1));
    TEST_ASSERT_EQUAL_INT8(ADC_CHANNEL_2_PIN, pinPlanAdcPin(ADC_CHN_2));
    TEST_ASSERT_EQUAL_INT(20, pinPlanPwmSlotPin(0));
    TEST_ASSERT_EQUAL_INT(19, pinPlanPwmSlotPin(1));
    TEST_ASSERT_EQUAL_INT(18, pinPlanPwmSlotPin(2));
    TEST_ASSERT_EQUAL_INT(14, pinPlanPwmSlotPin(3));
    TEST_ASSERT_EQUAL_INT(-1, pinPlanPwmSlotPin(4));
    TEST_ASSERT_EQUAL_INT(-1, pinPlanPwmSlotPin(5));
    TEST_ASSERT_EQUAL_INT(-1, pinPlanPwmSlotPin(6));
    TEST_ASSERT_EQUAL_INT(-1, pinPlanPwmSlotPin(7));
    TEST_ASSERT_EQUAL_INT(-1, pinPlanPwmSlotPin(8));

    s_requiredServo = 0;
    TEST_ASSERT_TRUE(pinPlanRefresh(&cfg));
    TEST_ASSERT_EQUAL_UINT8(1u, acceptedPwmSlots(pinPlanGet()));
    s_requiredServo = 8;
#else
    TEST_IGNORE_MESSAGE("target has no ADC channel mapping");
#endif
}

static void test_adc_and_uart_consume_candidate_slots(void)
{
#if defined(ADC_CHANNEL_1_PIN) && defined(TARGET_PORT1_TX)
    serialConfig_t cfg;
    const pinPlan_t *plan;

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&cfg));
    TEST_ASSERT_TRUE(pinPlanRefresh(&cfg));
    plan = pinPlanGet();
    TEST_ASSERT_TRUE(plan->valid);
    TEST_ASSERT_EQUAL_INT8(ADC_CHANNEL_1_PIN, pinPlanAdcPin(ADC_CHN_1));
    TEST_ASSERT_EQUAL_INT8(ADC_CHANNEL_2_PIN, pinPlanAdcPin(ADC_CHN_2));
    TEST_ASSERT_EQUAL_INT8(-1, pinPlanAdcPin(ADC_CHN_NONE));
    TEST_ASSERT_EQUAL_INT8(-1, pinPlanAdcPin(ADC_CHN_COUNT));
    TEST_ASSERT_EQUAL_UINT8(5u, acceptedPwmSlots(plan));
    TEST_ASSERT_EQUAL_INT8(-1, pinPlanPwmSlotPin((uint8_t)slotForPin(plan, 0)));
    TEST_ASSERT_EQUAL_INT8(-1, pinPlanPwmSlotPin((uint8_t)slotForPin(plan, 1)));
    TEST_ASSERT_EQUAL_INT8(-1, pinPlanPwmSlotPin((uint8_t)slotForPin(plan, 6)));
    TEST_ASSERT_EQUAL_INT8(-1, pinPlanPwmSlotPin((uint8_t)slotForPin(plan, 7)));

    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 0, NULL));
    TEST_ASSERT_TRUE(pinPlanRefresh(&cfg));
    plan = pinPlanGet();
    TEST_ASSERT_EQUAL_INT8(ADC_CHANNEL_1_PIN, pinPlanAdcPin(ADC_CHN_1));
    TEST_ASSERT_EQUAL_INT8(-1, pinPlanAdcPin(ADC_CHN_2));
    TEST_ASSERT_EQUAL_UINT8(6u, acceptedPwmSlots(plan));
    TEST_ASSERT_EQUAL_INT8(-1, pinPlanPwmSlotPin((uint8_t)slotForPin(plan, 0)));
    TEST_ASSERT_EQUAL_INT(1, pinPlanPwmSlotPin((uint8_t)slotForPin(plan, 1)));

    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 0, NULL));
    TEST_ASSERT_TRUE(pinPlanRefresh(&cfg));
    plan = pinPlanGet();
    TEST_ASSERT_EQUAL_INT8(-1, pinPlanAdcPin(ADC_CHN_1));
    TEST_ASSERT_EQUAL_INT8(-1, pinPlanAdcPin(ADC_CHN_2));
    TEST_ASSERT_EQUAL_UINT8(7u, acceptedPwmSlots(plan));
    TEST_ASSERT_EQUAL_INT(0, pinPlanPwmSlotPin((uint8_t)slotForPin(plan, 0)));
    TEST_ASSERT_EQUAL_INT(1, pinPlanPwmSlotPin((uint8_t)slotForPin(plan, 1)));

    cfg.portConfigs[serialPortToRow(1u)].functionMask = 0u;
    TEST_ASSERT_TRUE(pinPlanRefresh(&cfg));
    plan = pinPlanGet();
    TEST_ASSERT_EQUAL_UINT8(9u, acceptedPwmSlots(plan));
    TEST_ASSERT_EQUAL_INT(6, pinPlanPwmSlotPin((uint8_t)slotForPin(plan, 6)));
    TEST_ASSERT_EQUAL_INT(7, pinPlanPwmSlotPin((uint8_t)slotForPin(plan, 7)));
#else
    TEST_IGNORE_MESSAGE("target has no ADC channel mapping");
#endif
}

static void test_uart_blocks_adc_channel_of_equal_pin(void)
{
    pinPlanRequest_t requests[] = {
        { 0, PIN_OWNER_UART_TX, 1u, PIN_PRIORITY_UART, true, false },
        { 0, PIN_OWNER_ADC, ADC_CHN_1, PIN_PRIORITY_ADC, false, false },
        { 1, PIN_OWNER_ADC, ADC_CHN_2, PIN_PRIORITY_ADC, false, false },
    };
    pinPlan_t plan;
    char err[160] = "";

    TEST_ASSERT_TRUE(pinPlanResolve(requests, 3u, &plan, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PIN_OWNER_UART_TX, plan.owner[0]);
    TEST_ASSERT_EQUAL_INT8(-1, plan.adcPins[ADC_CHN_1]);
    TEST_ASSERT_EQUAL_INT8(1, plan.adcPins[ADC_CHN_2]);
}

static void test_adc_channel_priority_beats_pwm_slot(void)
{
    pinPlanRequest_t requests[] = {
        { 19, PIN_OWNER_SERVO, 0u, PIN_PRIORITY_SERVO, false, false },
        { 19, PIN_OWNER_ADC, ADC_CHN_1, PIN_PRIORITY_ADC, false, false },
    };
    pinPlan_t plan;
    char err[160] = "";

    TEST_ASSERT_TRUE(pinPlanResolve(requests, 2u, &plan, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PIN_OWNER_ADC, plan.owner[19]);
    TEST_ASSERT_EQUAL_INT8(19, plan.adcPins[ADC_CHN_1]);
    TEST_ASSERT_EQUAL_INT8(-1, plan.pwmSlotPins[0]);
}

static void test_port_config_commit_rejects_plan_failure(void)
{
#if !defined(TARGET_PORT1_TX) && !defined(TARGET_PORT1_RX)
    serialConfig_t cfg;
    serialConfig_t after;
    char err[160] = "";

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&cfg));
    cfg.portConfigs[1].functionMask = SERIAL_FUNCTION_MSP;
    TEST_ASSERT_FALSE(portConfigApplySerialConfig(&cfg, err, sizeof(err)));
    TEST_ASSERT_NOT_NULL(strstr(err, "Pin plan"));
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&after));
    TEST_ASSERT_EQUAL_UINT32(0u, after.portConfigs[1].functionMask);
#else
    TEST_IGNORE_MESSAGE("target defines port 1 pins");
#endif
}

static void test_same_owner_and_index_is_idempotent(void)
{
    pinPlanRequest_t requests[] = {
        { 14, PIN_OWNER_SERVO, 2u, PIN_PRIORITY_SERVO, false, false },
        { 14, PIN_OWNER_SERVO, 2u, PIN_PRIORITY_SERVO, false, false },
        { 16, PIN_OWNER_UART_TX, 0u, PIN_PRIORITY_UART, true, false },
        { 16, PIN_OWNER_UART_TX, 0u, PIN_PRIORITY_UART, true, false },
    };
    pinPlan_t plan;
    char err[160] = "";

    TEST_ASSERT_TRUE(pinPlanResolve(requests, 4u, &plan, err, sizeof(err)));
    TEST_ASSERT_EQUAL_UINT8(outputSlotCount(), plan.pwmSlotCount);
    TEST_ASSERT_EQUAL_INT8(-1, plan.pwmSlotPins[0]);
    TEST_ASSERT_EQUAL_INT8(-1, plan.pwmSlotPins[1]);
    TEST_ASSERT_EQUAL_INT8(14, plan.pwmSlotPins[2]);
    TEST_ASSERT_TRUE(plan.uartTxEnabled[0]);
    TEST_ASSERT_EQUAL_INT8(16, plan.uartTx[0]);
    TEST_ASSERT_EQUAL_UINT8(0u, plan.droppedCount);
}

static void test_middle_slot_hole_preserves_later_slots(void)
{
    pinPlanRequest_t requests[] = {
        { 10, PIN_OWNER_SERVO, 0u, PIN_PRIORITY_SERVO, false, false },
        { 11, PIN_OWNER_SERVO, 1u, PIN_PRIORITY_SERVO, false, false },
        { 12, PIN_OWNER_SERVO, 2u, PIN_PRIORITY_SERVO, false, false },
        { 11, PIN_OWNER_UART_TX, 0u, PIN_PRIORITY_UART, true, false },
    };
    pinPlan_t plan;
    char err[160] = "";

    TEST_ASSERT_TRUE(pinPlanResolve(requests, 4u, &plan, err, sizeof(err)));
    TEST_ASSERT_TRUE(plan.valid);
    TEST_ASSERT_EQUAL_INT(PIN_OWNER_UART_TX, plan.owner[11]);
    TEST_ASSERT_EQUAL_UINT8(outputSlotCount(), plan.pwmSlotCount);
    TEST_ASSERT_EQUAL_INT8(10, plan.pwmSlotPins[0]);
    TEST_ASSERT_EQUAL_INT8(-1, plan.pwmSlotPins[1]);
    TEST_ASSERT_EQUAL_INT8(12, plan.pwmSlotPins[2]);
    TEST_ASSERT_EQUAL_INT8(-1, plan.pwmSlotPins[3]);
    TEST_ASSERT_EQUAL_UINT8(1u, plan.droppedCount);
    TEST_ASSERT_EQUAL_STRING("", err);
}

static void test_adc_requests_follow_meter_and_feature_gating(void)
{
#if defined(ADC_CHANNEL_1_PIN) && defined(ADC_CHANNEL_2_PIN)
    serialConfig_t cfg;
    const pinPlan_t *plan;

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&cfg));

    TEST_ASSERT_TRUE(pinPlanRefresh(&cfg));
    plan = pinPlanGet();
    TEST_ASSERT_EQUAL_INT8(ADC_CHANNEL_1_PIN, pinPlanAdcPin(ADC_CHN_1));
    TEST_ASSERT_EQUAL_INT8(ADC_CHANNEL_2_PIN, pinPlanAdcPin(ADC_CHN_2));
    TEST_ASSERT_EQUAL_UINT8(5u, acceptedPwmSlots(plan));

    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", VOLTAGE_SENSOR_ESC, NULL));
    TEST_ASSERT_TRUE(paramSet("current_meter_type", CURRENT_SENSOR_ESC, NULL));
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", ADC_CHN_1, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", ADC_CHN_2, NULL));
    TEST_ASSERT_TRUE(pinPlanRefresh(&cfg));
    plan = pinPlanGet();
    TEST_ASSERT_TRUE(plan->valid);
    TEST_ASSERT_EQUAL_INT8(-1, pinPlanAdcPin(ADC_CHN_1));
    TEST_ASSERT_EQUAL_INT8(-1, pinPlanAdcPin(ADC_CHN_2));
    TEST_ASSERT_NOT_EQUAL_INT(PIN_OWNER_ADC, plan->owner[ADC_CHANNEL_1_PIN]);
    TEST_ASSERT_NOT_EQUAL_INT(PIN_OWNER_ADC, plan->owner[ADC_CHANNEL_2_PIN]);
    TEST_ASSERT_EQUAL_UINT8(7u, acceptedPwmSlots(plan));
    TEST_ASSERT_EQUAL_INT(ADC_CHANNEL_1_PIN,
                          pinPlanPwmSlotPin((uint8_t)slotForPin(
                              plan, ADC_CHANNEL_1_PIN)));
    TEST_ASSERT_EQUAL_INT(ADC_CHANNEL_2_PIN,
                          pinPlanPwmSlotPin((uint8_t)slotForPin(
                              plan, ADC_CHANNEL_2_PIN)));

    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", VOLTAGE_SENSOR_ADC, NULL));
    TEST_ASSERT_TRUE(paramSet("current_meter_type", CURRENT_SENSOR_ADC, NULL));
    clearFeatureMaskBits(FEATURE_VBAT | FEATURE_CURRENT_METER);
    TEST_ASSERT_TRUE(pinPlanRefresh(&cfg));
    plan = pinPlanGet();
    TEST_ASSERT_EQUAL_INT8(-1, pinPlanAdcPin(ADC_CHN_1));
    TEST_ASSERT_EQUAL_INT8(-1, pinPlanAdcPin(ADC_CHN_2));
    TEST_ASSERT_EQUAL_UINT8(7u, acceptedPwmSlots(plan));

    setFeatureMaskBits(FEATURE_VBAT);
    TEST_ASSERT_TRUE(pinPlanRefresh(&cfg));
    plan = pinPlanGet();
    TEST_ASSERT_EQUAL_INT8(ADC_CHANNEL_1_PIN, pinPlanAdcPin(ADC_CHN_1));
    TEST_ASSERT_EQUAL_INT8(-1, pinPlanAdcPin(ADC_CHN_2));
    TEST_ASSERT_EQUAL_UINT8(6u, acceptedPwmSlots(plan));

    setFeatureMaskBits(FEATURE_CURRENT_METER);
    TEST_ASSERT_TRUE(paramSet("current_meter_type",
                              CURRENT_SENSOR_HALL_ADC, NULL));
    TEST_ASSERT_TRUE(pinPlanRefresh(&cfg));
    plan = pinPlanGet();
    TEST_ASSERT_EQUAL_INT8(ADC_CHANNEL_1_PIN, pinPlanAdcPin(ADC_CHN_1));
    TEST_ASSERT_EQUAL_INT8(ADC_CHANNEL_2_PIN, pinPlanAdcPin(ADC_CHN_2));
    TEST_ASSERT_EQUAL_UINT8(5u, acceptedPwmSlots(plan));

    TEST_ASSERT_TRUE(paramSet("current_meter_type", CURRENT_SENSOR_ESC, NULL));
    TEST_ASSERT_TRUE(pinPlanRefresh(&cfg));
    plan = pinPlanGet();
    TEST_ASSERT_EQUAL_INT8(ADC_CHANNEL_1_PIN, pinPlanAdcPin(ADC_CHN_1));
    TEST_ASSERT_EQUAL_INT8(-1, pinPlanAdcPin(ADC_CHN_2));
    TEST_ASSERT_EQUAL_UINT8(6u, acceptedPwmSlots(plan));

    TEST_ASSERT_TRUE(paramSet("current_meter_type", CURRENT_SENSOR_NONE, NULL));
    TEST_ASSERT_TRUE(pinPlanRefresh(&cfg));
    plan = pinPlanGet();
    TEST_ASSERT_EQUAL_INT8(-1, pinPlanAdcPin(ADC_CHN_2));
    TEST_ASSERT_EQUAL_UINT8(6u, acceptedPwmSlots(plan));

    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", VOLTAGE_SENSOR_NONE, NULL));
    TEST_ASSERT_TRUE(pinPlanRefresh(&cfg));
    plan = pinPlanGet();
    TEST_ASSERT_EQUAL_INT8(-1, pinPlanAdcPin(ADC_CHN_1));
    TEST_ASSERT_EQUAL_UINT8(7u, acceptedPwmSlots(plan));

    setFeatureMaskBits(FEATURE_VBAT | FEATURE_CURRENT_METER);
    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", VOLTAGE_SENSOR_ESC, NULL));
    TEST_ASSERT_TRUE(paramSet("current_meter_type", CURRENT_SENSOR_ADC, NULL));
    TEST_ASSERT_TRUE(pinPlanRefresh(&cfg));
    plan = pinPlanGet();
    TEST_ASSERT_EQUAL_INT8(-1, pinPlanAdcPin(ADC_CHN_1));
    TEST_ASSERT_EQUAL_INT8(ADC_CHANNEL_2_PIN, pinPlanAdcPin(ADC_CHN_2));
    TEST_ASSERT_EQUAL_UINT8(6u, acceptedPwmSlots(plan));
#else
    TEST_IGNORE_MESSAGE("target has no ADC channel mapping");
#endif
}

static void test_actual_board_config_plan_frees_gpio0_1_for_esc_meters(void)
{
#if defined(ADC_CHANNEL_1_PIN) && defined(ADC_CHANNEL_2_PIN) && \
    defined(TARGET_PORT1_RX)
    serialConfig_t cfg;
    const pinPlan_t *plan;

    s_requiredMotor = 1;
    s_requiredServo = 7;
    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", VOLTAGE_SENSOR_ESC, NULL));
    TEST_ASSERT_TRUE(paramSet("current_meter_type", CURRENT_SENSOR_ESC, NULL));
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", ADC_CHN_1, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", ADC_CHN_2, NULL));
    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 1, NULL));
    configureActualBoardSerial(&cfg);

    TEST_ASSERT_TRUE(pinPlanRefresh(&cfg));
    plan = pinPlanGet();
    TEST_ASSERT_TRUE(plan->valid);
    TEST_ASSERT_EQUAL_INT8(-1, pinPlanAdcPin(ADC_CHN_1));
    TEST_ASSERT_EQUAL_INT8(-1, pinPlanAdcPin(ADC_CHN_2));
    TEST_ASSERT_NOT_EQUAL_INT(PIN_OWNER_ADC, plan->owner[ADC_CHANNEL_1_PIN]);
    TEST_ASSERT_NOT_EQUAL_INT(PIN_OWNER_ADC, plan->owner[ADC_CHANNEL_2_PIN]);
    TEST_ASSERT_EQUAL_UINT8(8u, acceptedPwmSlots(plan));
    TEST_ASSERT_EQUAL_INT(ADC_CHANNEL_1_PIN,
                          pinPlanPwmSlotPin((uint8_t)slotForPin(
                              plan, ADC_CHANNEL_1_PIN)));
    TEST_ASSERT_EQUAL_INT(ADC_CHANNEL_2_PIN,
                          pinPlanPwmSlotPin((uint8_t)slotForPin(
                              plan, ADC_CHANNEL_2_PIN)));
    TEST_ASSERT_EQUAL_INT(-1,
                          pinPlanPwmSlotPin((uint8_t)slotForPin(plan, 7)));
    TEST_ASSERT_EQUAL_INT(PIN_OWNER_UART_RX, plan->owner[7]);
#else
    TEST_IGNORE_MESSAGE("target has no ADC/port mapping");
#endif
}

static void test_refresh_keeps_previous_plan_on_failure(void)
{
    serialConfig_t good;
    serialConfig_t bad;
    pinPlan_t before;
    pinPlan_t after;

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&good));
    TEST_ASSERT_TRUE(pinPlanRefresh(&good));
    TEST_ASSERT_EQUAL_STRING("", pinPlanLastError());
    before = *pinPlanGet();
    TEST_ASSERT_TRUE(before.valid);

    bad = good;
    bad.portConfigs[SERIAL_ROW_UART0].functionMask = 1u << 28;
    TEST_ASSERT_FALSE(pinPlanRefresh(&bad));
    TEST_ASSERT_NOT_NULL(strstr(pinPlanLastError(), "mask"));

    after = *pinPlanGet();
    TEST_ASSERT_EQUAL_MEMORY(&before, &after, sizeof(before));
    TEST_ASSERT_TRUE(after.valid);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_no_valid_plan_returns_no_slot_pins);
    RUN_TEST(test_uart_tx_steals_servo_pin);
    RUN_TEST(test_i2c_conflict_with_required_uart_is_error);
    RUN_TEST(test_status_led_conflict_is_error);
    RUN_TEST(test_missing_pad_required_is_error);
    RUN_TEST(test_missing_pad_optional_is_dropped);
    RUN_TEST(test_serial_rx_crsf_requests_both_pads);
    RUN_TEST(test_serial_rx_ibus_requests_both_pads);
    RUN_TEST(test_serial_rx_jetiexbus_requests_both_pads);
    RUN_TEST(test_serial_rx_sbus_does_not_request_tx);
    RUN_TEST(test_sbus_output_requests_tx_only);
    RUN_TEST(test_rx_plus_sbus_output_requests_both_pads);
    RUN_TEST(test_rx_plus_sbus_output_rejects_non_sbus_providers);
    RUN_TEST(test_lp_half_duplex_requests_both_pads);
    RUN_TEST(test_builder_lp_tx_request_is_plan_driven);
    RUN_TEST(test_builder_emits_required_missing_rx_and_tx);
    RUN_TEST(test_builder_skips_wire_only_function);
    RUN_TEST(test_target_output_slots_are_nine_candidates);
    RUN_TEST(test_pwm_slots_follow_slot_order_when_unblocked);
    RUN_TEST(test_active_mixer_demand_limits_pwm_requests);
    RUN_TEST(test_adc_and_uart_consume_candidate_slots);
    RUN_TEST(test_uart_blocks_adc_channel_of_equal_pin);
    RUN_TEST(test_adc_channel_priority_beats_pwm_slot);
    RUN_TEST(test_port_config_commit_rejects_plan_failure);
    RUN_TEST(test_same_owner_and_index_is_idempotent);
    RUN_TEST(test_middle_slot_hole_preserves_later_slots);
    RUN_TEST(test_adc_requests_follow_meter_and_feature_gating);
    RUN_TEST(test_actual_board_config_plan_frees_gpio0_1_for_esc_meters);
    RUN_TEST(test_refresh_keeps_previous_plan_on_failure);
    return UNITY_END();
}
