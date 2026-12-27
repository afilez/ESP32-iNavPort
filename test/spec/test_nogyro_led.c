/*
 * FC_C6_NOGYRO LED strip and status LED candidate-plan gating test.
 *
 * Covers N4-style resource claims: GPIO15 status LED is statically excluded
 * from the candidate table and feature_status_led never re-enters it; the
 * GPIO8 LED strip candidate is claimed/initialized when enabled and released
 * back to PWM when disabled; armed toggles are refused without HAL writes.
 */
#include "unity.h"

#if defined(CONFIG_TARGET_FC_C6_GY87)
#error "NOGYRO test must not inherit FC_C6_GY87"
#endif
#if defined(CONFIG_TARGET_FC_S3_GY87)
#error "NOGYRO test must not inherit FC_S3_GY87"
#endif
#if !defined(CONFIG_TARGET_FC_C6_NOGYRO) || !CONFIG_TARGET_FC_C6_NOGYRO
#error "NOGYRO test requires CONFIG_TARGET_FC_C6_NOGYRO=1"
#endif

#include "attitude/attitude.h"
#include "config/feature_map.h"
#include "config/output_config_guard.h"
#include "config/param.h"
#include "config/pg.h"
#include "config/port_config.h"
#include "control/mixer.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "hal_pwm.h"
#include "led/led_config.h"
#include "led/led_strip.h"
#include "led/status_led.h"
#include "mock_gpio_led.h"
#include "mock_pwm.h"
#include "mock_ws2812.h"
#include "pwm/output_candidate.h"
#include "pwm/output_model.h"
#include "pwm/pwm_output.h"
#include "rc/failsafe.h"
#include "rc/rc_channels.h"
#include "rc/rc_output.h"
#include "rx/rx.h"
#include "target_config.h"

#include <stdint.h>
#include <string.h>

#define TEST_CONTROL_PERIOD_US 10000u

static uint32_t s_nowMs;
static rcChannels_t s_rx;
static int s_logCount;

const rcChannels_t *rxGetChannels(void)
{
    return &s_rx;
}

uint16_t rxGetChannelValue(uint8_t channel)
{
    if (channel >= s_rx.count) {
        return 0;
    }
    return s_rx.channel[channel].data;
}

uint32_t platformMillis(void)
{
    return s_nowMs;
}

void fcLogPrintf(const char *fmt, ...)
{
    (void)fmt;
    ++s_logCount;
}

bool attitudeGetPreparedImu(imuSample_t *out)
{
    (void)out;
    return false;
}

static void setMotorRules(uint8_t count)
{
    motorMixer_t motor = {65536, 0, 0, 0};

    motorProfileReset();
    for (uint8_t i = 0; i < count; ++i) {
        TEST_ASSERT_TRUE(motorMixerSet(i, &motor));
    }
}

static void setServoRules(uint8_t firstTarget, uint8_t count)
{
    servoMixer_t terminator = {0, INPUT_RC_ROLL, 0, 0, -1};

    for (uint8_t i = 0; i < MAX_SERVO_RULES; ++i) {
        servoMixer_t rule = terminator;

        if (i < count) {
            rule.targetChannel = (uint8_t)(firstTarget + i);
            rule.rate = 100;
        }
        TEST_ASSERT_TRUE(servoMixerSet(i, &rule));
    }
    loadCustomServoMixer();
}

static void setLedLength(uint16_t length)
{
    ledConfig_t config;

    memset(&config, 0, sizeof(config));
    config.function = 1;
    for (uint16_t i = 0; i < length; ++i) {
        TEST_ASSERT_TRUE(ledConfigSet(i, &config));
    }
}

static void makeChannels(rcChannels_t *channels, uint16_t armUs,
                         uint16_t throttleUs)
{
    memset(channels, 0, sizeof(*channels));
    channels->count = RC_CHANNEL_COUNT;
    for (uint8_t i = 0; i < RC_CHANNEL_COUNT; ++i) {
        channels->channel[i].data = RC_CHANNEL_CENTER_US;
    }
    channels->channel[3].data = throttleUs;
    channels->channel[4].data = armUs;
    channels->valid = true;
    channels->lastUpdateMs = s_nowMs;
}

static bool armOutputs(void)
{
    rcChannels_t channels;

    makeChannels(&channels, 2000u, 1000u);
    s_rx = channels;
    rcOutputProcess(&s_rx, NULL, OUTPUT_MODE_MANUAL, TEST_CONTROL_PERIOD_US);
    return rcOutputIsArmed();
}

static void configureTightClaims(void)
{
    char err[96] = "";

    TEST_ASSERT_TRUE(paramSet("feature_status_led", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("current_meter_type", 1, NULL));
    TEST_ASSERT_TRUE(paramSetU32Bits(
        "feature_mask", (uint32_t)(featureMask() | FEATURE_VBAT |
                                   FEATURE_CURRENT_METER)));
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 2, NULL));
    portConfigInit();
    TEST_ASSERT_TRUE(portConfigApplyPort(1u, SERIAL_FUNCTION_GPS, NULL, err,
                                         sizeof(err)));
    TEST_ASSERT_TRUE(portConfigApplyPort(2u, SERIAL_FUNCTION_UNUSED_1, NULL,
                                         err, sizeof(err)));
}

void setUp(void)
{
    outputConfigTestSetBootFrozen(false);
    paramSetRuntimeGuard(NULL);
    statusLedDeinit();
    ledStripDeinit();
    pwmOutputDeinit();
    mockPwmReset();
    mockWs2812Reset();
    mockGpioLedReset();
    TEST_ASSERT_TRUE(paramInit());
    pgResetAll();
    stateFlags = 0u;
    TEST_ASSERT_TRUE(featureInit());
    portConfigInit();
    rcModesResetConditions();
    failsafeInit();
    failsafeReset();
    failsafeStartMonitoring();
    memset(&s_rx, 0, sizeof(s_rx));
    s_rx.count = RC_CHANNEL_COUNT;
    for (uint8_t i = 0; i < RC_CHANNEL_COUNT; ++i) {
        s_rx.channel[i].data = RC_CHANNEL_CENTER_US;
    }
    s_rx.channel[3].data = 1000u;
    s_nowMs = 1000u + 800u;
    failsafeOnValidDataReceived();
    s_logCount = 0;
    motorProfileReset();
    setServoRules(0u, 0u);
    ledConfigInit();
    ledConfigSetStripPin(TARGET_LED_STRIP_GPIO);
    statusLedSetEnabled(true);
    statusLedSetBrightness(255);
    statusLedSetState(STATUS_LED_BOOT);
}

static bool rebootOutputModel(void)
{
    outputConfigTestSetBootFrozen(false);
    return outputModelBootResolve();
}

void tearDown(void)
{
}

static void test_defaults_static_exclude_status_and_leave_strip_free(void)
{
    int32_t value = -1;

    TEST_ASSERT_TRUE(paramGet("feature_led_strip", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
    TEST_ASSERT_TRUE(paramGet("feature_status_led", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);

    TEST_ASSERT_TRUE(statusLedApplyCandidateFeature());
    TEST_ASSERT_TRUE(ledConfigApplyStrip());
    TEST_ASSERT_EQUAL_INT(0, mockWs2812InitCalls());
    TEST_ASSERT_EQUAL_INT(0, mockWs2812DeinitCalls());
    TEST_ASSERT_EQUAL_INT(0, mockGpioLedInitCalls());
    TEST_ASSERT_EQUAL_INT(0, mockGpioLedDeinitCalls());

    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_NOT_NULL(outputModelPlan());
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelPlan()->activeCount);
    TEST_ASSERT_TRUE(outputModelCandidatePinInTable(TARGET_LED_STRIP_GPIO));
    TEST_ASSERT_TRUE(outputModelCandidatePinFree(TARGET_LED_STRIP_GPIO));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(TARGET_STATUS_LED_GPIO));
    TEST_ASSERT_FALSE(outputModelCandidatePinFree(TARGET_STATUS_LED_GPIO));
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_FREE,
                            outputModelCandidatePinClaim(TARGET_LED_STRIP_GPIO));

    statusLedSetState(STATUS_LED_ARMED);
    statusLedTick(0);
    statusLedTick(100);
    TEST_ASSERT_EQUAL_INT(0, mockGpioLedInitCalls());
    TEST_ASSERT_EQUAL_INT(0, mockGpioLedWriteCalls());
}

static void test_strip_enable_disable_unarmed_claims_and_reconfigures(void)
{
    int32_t value = -1;

    setMotorRules(1u);
    setServoRules(0u, 7u);
    setLedLength(4u);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_TRUE(rcOutputInit());
    TEST_ASSERT_TRUE(mockPwmConfiguredMcpwm(1));
    TEST_ASSERT_EQUAL_INT(TARGET_LED_STRIP_GPIO, mockPwmMcpwmPin(1));
    TEST_ASSERT_FALSE(outputModelCandidatePinClaimedBy(
        TARGET_LED_STRIP_GPIO, OUTPUT_CANDIDATE_CLAIM_LED_STRIP));
    TEST_ASSERT_TRUE(outputModelCandidatePinActive(TARGET_LED_STRIP_GPIO));

    outputConfigMarkBootFrozen();
    TEST_ASSERT_TRUE(ledConfigSetFeatureEnabled(true));
    TEST_ASSERT_TRUE(paramGet("feature_led_strip", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
    TEST_ASSERT_FALSE(ledConfigFeatureEnabled());
    TEST_ASSERT_FALSE(outputModelCandidatePinClaimedBy(
        TARGET_LED_STRIP_GPIO, OUTPUT_CANDIDATE_CLAIM_LED_STRIP));
    TEST_ASSERT_TRUE(outputModelCandidatePinActive(TARGET_LED_STRIP_GPIO));
    TEST_ASSERT_EQUAL_INT(0, mockWs2812InitCalls());
    TEST_ASSERT_FALSE(ledStripReady());
    TEST_ASSERT_EQUAL_INT(TARGET_LED_STRIP_GPIO, mockPwmMcpwmPin(1));

    /* Reboot applies the accepted config view. */
    TEST_ASSERT_TRUE(rebootOutputModel());
    TEST_ASSERT_TRUE(outputModelCandidatePinClaimedBy(
        TARGET_LED_STRIP_GPIO, OUTPUT_CANDIDATE_CLAIM_LED_STRIP));
    TEST_ASSERT_FALSE(outputModelCandidatePinActive(TARGET_LED_STRIP_GPIO));
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_LED_STRIP,
                            outputModelCandidatePinClaim(TARGET_LED_STRIP_GPIO));
    TEST_ASSERT_TRUE(rcOutputInit());
    TEST_ASSERT_TRUE(ledConfigApplyStrip());
    TEST_ASSERT_EQUAL_INT(1, mockWs2812InitCalls());
    TEST_ASSERT_EQUAL_INT(TARGET_LED_STRIP_GPIO, mockWs2812InitGpio());
    TEST_ASSERT_EQUAL_UINT16(4u, ledStripLength());
    TEST_ASSERT_TRUE(ledStripReady());
    TEST_ASSERT_TRUE(mockPwmConfiguredMcpwm(1));
    TEST_ASSERT_EQUAL_INT(4, mockPwmMcpwmPin(1));

    outputConfigMarkBootFrozen();
    TEST_ASSERT_TRUE(ledConfigSetFeatureEnabled(false));
    TEST_ASSERT_TRUE(paramGet("feature_led_strip", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
    TEST_ASSERT_TRUE(ledConfigFeatureEnabled());
    TEST_ASSERT_TRUE(ledStripReady());
    TEST_ASSERT_EQUAL_INT(1, mockWs2812InitCalls());
    TEST_ASSERT_EQUAL_INT(0, mockWs2812DeinitCalls());
    TEST_ASSERT_TRUE(outputModelCandidatePinClaimedBy(
        TARGET_LED_STRIP_GPIO, OUTPUT_CANDIDATE_CLAIM_LED_STRIP));
    TEST_ASSERT_EQUAL_INT(4, mockPwmMcpwmPin(1));

    TEST_ASSERT_TRUE(rebootOutputModel());
    TEST_ASSERT_FALSE(outputModelCandidatePinClaimedBy(
        TARGET_LED_STRIP_GPIO, OUTPUT_CANDIDATE_CLAIM_LED_STRIP));
    TEST_ASSERT_TRUE(outputModelCandidatePinFree(TARGET_LED_STRIP_GPIO));
    TEST_ASSERT_TRUE(outputModelCandidatePinActive(TARGET_LED_STRIP_GPIO));
    TEST_ASSERT_TRUE(rcOutputInit());
    TEST_ASSERT_TRUE(ledConfigApplyStrip());
    TEST_ASSERT_EQUAL_INT(1, mockWs2812DeinitCalls());
    TEST_ASSERT_FALSE(ledStripReady());
    TEST_ASSERT_EQUAL_INT(TARGET_LED_STRIP_GPIO, mockPwmMcpwmPin(1));
}

static void test_strip_enable_invalid_plan_has_no_partial_claim(void)
{
    int32_t value = -1;
    const outputCandidatePlan_t *plan;

    configureTightClaims();
    setMotorRules(8u);
    setServoRules(0u, 0u);
    /* Without the strip claim, eight motors still fit. */
    TEST_ASSERT_TRUE(outputModelBootResolve());
    plan = outputModelPlan();
    TEST_ASSERT_FALSE(plan->motorMissing);
    TEST_ASSERT_TRUE(outputModelCandidatePinFree(TARGET_LED_STRIP_GPIO));

    outputConfigMarkBootFrozen();
    TEST_ASSERT_TRUE(ledConfigSetFeatureEnabled(true));
    TEST_ASSERT_EQUAL_INT(0, mockWs2812InitCalls());
    TEST_ASSERT_EQUAL_INT(0, mockWs2812DeinitCalls());
    TEST_ASSERT_TRUE(paramGet("feature_led_strip", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
    TEST_ASSERT_FALSE(ledConfigFeatureEnabled());
    TEST_ASSERT_FALSE(outputModelCandidatePinClaimedBy(
        TARGET_LED_STRIP_GPIO, OUTPUT_CANDIDATE_CLAIM_LED_STRIP));
    TEST_ASSERT_TRUE(outputModelCandidatePinFree(TARGET_LED_STRIP_GPIO));
    TEST_ASSERT_EQUAL_MEMORY(plan, outputModelPlan(), sizeof(*plan));

    /* Next boot sees the claim and reports the motor shortage. */
    TEST_ASSERT_FALSE(rebootOutputModel());
    TEST_ASSERT_TRUE(outputModelPlan()->motorMissing);
    TEST_ASSERT_NOT_NULL(strstr(outputModelPlan()->error, "motor"));
    TEST_ASSERT_TRUE(outputModelCandidatePinClaimedBy(
        TARGET_LED_STRIP_GPIO, OUTPUT_CANDIDATE_CLAIM_LED_STRIP));
    TEST_ASSERT_EQUAL_INT(0, mockWs2812InitCalls());
}

static void test_strip_non_candidate_pin_skips_candidate_gate(void)
{
    int32_t value = -1;
    int logsBefore;

    ledConfigSetStripPin(TARGET_STATUS_LED_GPIO);
    TEST_ASSERT_TRUE(paramSet("feature_status_led", 1, NULL));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(TARGET_STATUS_LED_GPIO));
    TEST_ASSERT_FALSE(outputModelCandidatePinClaimedBy(
        TARGET_STATUS_LED_GPIO, OUTPUT_CANDIDATE_CLAIM_STATUS_LED));
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelPlan()->activeCount);

    logsBefore = s_logCount;
    TEST_ASSERT_TRUE(ledConfigSetFeatureEnabled(true));
    TEST_ASSERT_EQUAL_INT(logsBefore, s_logCount);
    TEST_ASSERT_EQUAL_INT(1, mockWs2812InitCalls());
    TEST_ASSERT_EQUAL_INT(TARGET_STATUS_LED_GPIO, mockWs2812InitGpio());
    TEST_ASSERT_TRUE(paramGet("feature_led_strip", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
    TEST_ASSERT_FALSE(outputModelCandidatePinClaimedBy(
        TARGET_STATUS_LED_GPIO, OUTPUT_CANDIDATE_CLAIM_STATUS_LED));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(TARGET_STATUS_LED_GPIO));
    TEST_ASSERT_TRUE(outputModelCandidatePinFree(TARGET_LED_STRIP_GPIO));

    TEST_ASSERT_TRUE(ledConfigSetFeatureEnabled(false));
    TEST_ASSERT_EQUAL_INT(1, mockWs2812DeinitCalls());
    TEST_ASSERT_TRUE(paramGet("feature_led_strip", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
}

static void test_status_feature_enable_disable_unarmed_no_candidate_reentry(void)
{
    int writes;

    setMotorRules(1u);
    setServoRules(0u, 7u);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(8u, outputModelPlan()->activeCount);
    TEST_ASSERT_TRUE(rcOutputInit());
    outputConfigMarkBootFrozen();
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(TARGET_STATUS_LED_GPIO));
    TEST_ASSERT_FALSE(outputModelCandidatePinActive(TARGET_STATUS_LED_GPIO));
    TEST_ASSERT_EQUAL_INT(TARGET_LED_STRIP_GPIO, mockPwmMcpwmPin(1));
    TEST_ASSERT_EQUAL_INT(0, mockGpioLedInitCalls());

    TEST_ASSERT_TRUE(statusLedSetFeatureEnabled(true));
    TEST_ASSERT_EQUAL_INT(1, mockGpioLedInitCalls());
    TEST_ASSERT_EQUAL_INT(TARGET_STATUS_LED_GPIO, mockGpioLedInitPin());
    TEST_ASSERT_EQUAL_UINT8(8u, outputModelPlan()->activeCount);
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(TARGET_STATUS_LED_GPIO));
    TEST_ASSERT_FALSE(outputModelCandidatePinClaimedBy(
        TARGET_STATUS_LED_GPIO, OUTPUT_CANDIDATE_CLAIM_STATUS_LED));
    TEST_ASSERT_FALSE(outputModelCandidatePinActive(TARGET_STATUS_LED_GPIO));
    TEST_ASSERT_EQUAL_INT(TARGET_LED_STRIP_GPIO, mockPwmMcpwmPin(1));
    statusLedSetState(STATUS_LED_ARMED);
    statusLedTick(0);
    TEST_ASSERT_GREATER_THAN_INT(0, mockGpioLedWriteCalls());

    TEST_ASSERT_TRUE(statusLedSetFeatureEnabled(false));
    TEST_ASSERT_EQUAL_INT(1, mockGpioLedDeinitCalls());
    TEST_ASSERT_EQUAL_UINT8(8u, outputModelPlan()->activeCount);
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(TARGET_STATUS_LED_GPIO));
    TEST_ASSERT_FALSE(outputModelCandidatePinClaimedBy(
        TARGET_STATUS_LED_GPIO, OUTPUT_CANDIDATE_CLAIM_STATUS_LED));
    TEST_ASSERT_FALSE(outputModelCandidatePinActive(TARGET_STATUS_LED_GPIO));
    TEST_ASSERT_EQUAL_INT(TARGET_LED_STRIP_GPIO, mockPwmMcpwmPin(1));
    writes = mockGpioLedWriteCalls();
    statusLedTick(100);
    TEST_ASSERT_EQUAL_INT(writes, mockGpioLedWriteCalls());
    TEST_ASSERT_EQUAL_INT(1, mockGpioLedInitCalls());
}

static void test_status_enable_refused_while_armed(void)
{
    int pinBefore;

    setMotorRules(1u);
    setServoRules(0u, 6u);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(7u, outputModelPlan()->activeCount);
    TEST_ASSERT_TRUE(rcOutputInit());
    outputConfigMarkBootFrozen();
    TEST_ASSERT_TRUE(armOutputs());
    pinBefore = mockPwmMcpwmPin(0);

    TEST_ASSERT_FALSE(statusLedSetFeatureEnabled(true));
    TEST_ASSERT_EQUAL_INT(0, mockGpioLedInitCalls());
    TEST_ASSERT_EQUAL_INT(0, mockGpioLedDeinitCalls());
    TEST_ASSERT_EQUAL_UINT8(7u, outputModelPlan()->activeCount);
    TEST_ASSERT_EQUAL_INT(pinBefore, mockPwmMcpwmPin(0));
    TEST_ASSERT_FALSE(outputModelCandidatePinClaimedBy(
        TARGET_STATUS_LED_GPIO, OUTPUT_CANDIDATE_CLAIM_STATUS_LED));
}

static void test_status_disable_refused_while_armed(void)
{
    int pinBefore;
    int32_t value = -1;

    setMotorRules(1u);
    setServoRules(0u, 6u);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_TRUE(rcOutputInit());
    outputConfigMarkBootFrozen();
    TEST_ASSERT_TRUE(statusLedSetFeatureEnabled(true));
    TEST_ASSERT_TRUE(armOutputs());
    pinBefore = mockPwmMcpwmPin(0);

    TEST_ASSERT_FALSE(statusLedSetFeatureEnabled(false));
    TEST_ASSERT_EQUAL_INT(1, mockGpioLedInitCalls());
    TEST_ASSERT_EQUAL_INT(0, mockGpioLedDeinitCalls());
    TEST_ASSERT_EQUAL_INT(pinBefore, mockPwmMcpwmPin(0));
    TEST_ASSERT_TRUE(paramGet("feature_status_led", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(TARGET_STATUS_LED_GPIO));
    TEST_ASSERT_FALSE(outputModelCandidatePinClaimedBy(
        TARGET_STATUS_LED_GPIO, OUTPUT_CANDIDATE_CLAIM_STATUS_LED));
    TEST_ASSERT_FALSE(outputModelCandidatePinActive(TARGET_STATUS_LED_GPIO));
}

static void test_strip_enable_refused_while_armed(void)
{
    int pinBefore;

    setMotorRules(1u);
    setServoRules(0u, 7u);
    setLedLength(4u);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_TRUE(rcOutputInit());
    outputConfigMarkBootFrozen();
    TEST_ASSERT_TRUE(armOutputs());
    pinBefore = mockPwmMcpwmPin(1);

    TEST_ASSERT_FALSE(ledConfigSetFeatureEnabled(true));
    TEST_ASSERT_EQUAL_INT(0, mockWs2812InitCalls());
    TEST_ASSERT_EQUAL_INT(0, mockWs2812DeinitCalls());
    TEST_ASSERT_EQUAL_INT(pinBefore, mockPwmMcpwmPin(1));
    TEST_ASSERT_FALSE(outputModelCandidatePinClaimedBy(
        TARGET_LED_STRIP_GPIO, OUTPUT_CANDIDATE_CLAIM_LED_STRIP));
}

static void test_strip_disable_refused_while_armed(void)
{
    int pinBefore;
    int32_t value = -1;

    setMotorRules(1u);
    setServoRules(0u, 7u);
    setLedLength(4u);
    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 1, NULL));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_TRUE(rcOutputInit());
    TEST_ASSERT_TRUE(ledConfigApplyStrip());
    TEST_ASSERT_TRUE(ledStripReady());
    outputConfigMarkBootFrozen();
    TEST_ASSERT_TRUE(armOutputs());
    pinBefore = mockPwmMcpwmPin(1);

    TEST_ASSERT_FALSE(ledConfigSetFeatureEnabled(false));
    TEST_ASSERT_TRUE(ledStripReady());
    TEST_ASSERT_EQUAL_INT(1, mockWs2812InitCalls());
    TEST_ASSERT_EQUAL_INT(0, mockWs2812DeinitCalls());
    TEST_ASSERT_EQUAL_INT(pinBefore, mockPwmMcpwmPin(1));
    TEST_ASSERT_TRUE(paramGet("feature_led_strip", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
    TEST_ASSERT_TRUE(ledConfigFeatureEnabled());
    TEST_ASSERT_TRUE(outputModelCandidatePinClaimedBy(
        TARGET_LED_STRIP_GPIO, OUTPUT_CANDIDATE_CLAIM_LED_STRIP));
}

static void test_feature_apply_mask_drives_candidate_strip_flow(void)
{
    uint32_t mask;
    int32_t value = -1;

    setMotorRules(1u);
    setServoRules(0u, 7u);
    setLedLength(4u);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_TRUE(rcOutputInit());
    mask = featureMask();
    TEST_ASSERT_EQUAL_HEX32(0u, mask & FEATURE_LED_STRIP);
    TEST_ASSERT_EQUAL_INT(TARGET_LED_STRIP_GPIO, mockPwmMcpwmPin(1));

    outputConfigMarkBootFrozen();
    TEST_ASSERT_TRUE(featureApplyMask(mask | FEATURE_LED_STRIP));
    TEST_ASSERT_EQUAL_HEX32(FEATURE_LED_STRIP,
                            featureMask() & FEATURE_LED_STRIP);
    TEST_ASSERT_TRUE(paramGet("feature_led_strip", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
    TEST_ASSERT_FALSE(ledConfigFeatureEnabled());
    TEST_ASSERT_EQUAL_INT(0, mockWs2812InitCalls());
    TEST_ASSERT_FALSE(outputModelCandidatePinClaimedBy(
        TARGET_LED_STRIP_GPIO, OUTPUT_CANDIDATE_CLAIM_LED_STRIP));
    TEST_ASSERT_EQUAL_INT(TARGET_LED_STRIP_GPIO, mockPwmMcpwmPin(1));

    /* Reboot materializes the new claim and PWM map. */
    TEST_ASSERT_TRUE(rebootOutputModel());
    TEST_ASSERT_TRUE(rcOutputInit());
    TEST_ASSERT_TRUE(ledConfigApplyStrip());
    TEST_ASSERT_TRUE(ledConfigFeatureEnabled());
    TEST_ASSERT_EQUAL_INT(1, mockWs2812InitCalls());
    TEST_ASSERT_TRUE(outputModelCandidatePinClaimedBy(
        TARGET_LED_STRIP_GPIO, OUTPUT_CANDIDATE_CLAIM_LED_STRIP));
    TEST_ASSERT_EQUAL_INT(4, mockPwmMcpwmPin(1));

    outputConfigMarkBootFrozen();
    TEST_ASSERT_TRUE(featureApplyMask(mask));
    TEST_ASSERT_EQUAL_HEX32(0u, featureMask() & FEATURE_LED_STRIP);
    TEST_ASSERT_TRUE(paramGet("feature_led_strip", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
    TEST_ASSERT_TRUE(ledConfigFeatureEnabled());
    TEST_ASSERT_EQUAL_INT(1, mockWs2812InitCalls());
    TEST_ASSERT_EQUAL_INT(0, mockWs2812DeinitCalls());
    TEST_ASSERT_TRUE(outputModelCandidatePinClaimedBy(
        TARGET_LED_STRIP_GPIO, OUTPUT_CANDIDATE_CLAIM_LED_STRIP));

    TEST_ASSERT_TRUE(rebootOutputModel());
    TEST_ASSERT_TRUE(rcOutputInit());
    TEST_ASSERT_TRUE(ledConfigApplyStrip());
    TEST_ASSERT_FALSE(ledConfigFeatureEnabled());
    TEST_ASSERT_EQUAL_INT(1, mockWs2812DeinitCalls());
    TEST_ASSERT_FALSE(outputModelCandidatePinClaimedBy(
        TARGET_LED_STRIP_GPIO, OUTPUT_CANDIDATE_CLAIM_LED_STRIP));
    TEST_ASSERT_TRUE(outputModelCandidatePinFree(TARGET_LED_STRIP_GPIO));
    TEST_ASSERT_EQUAL_INT(TARGET_LED_STRIP_GPIO, mockPwmMcpwmPin(1));
}

static void test_feature_apply_mask_armed_leaves_mask_unchanged(void)
{
    uint32_t baseline;

    setMotorRules(1u);
    setServoRules(0u, 7u);
    setLedLength(4u);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_TRUE(rcOutputInit());
    outputConfigMarkBootFrozen();
    TEST_ASSERT_TRUE(armOutputs());
    baseline = featureMask();

    TEST_ASSERT_FALSE(featureApplyMask(baseline | FEATURE_LED_STRIP));
    TEST_ASSERT_EQUAL_HEX32(baseline, featureMask());
    TEST_ASSERT_EQUAL_INT(0, mockWs2812InitCalls());
    TEST_ASSERT_EQUAL_INT(0, mockWs2812DeinitCalls());
    TEST_ASSERT_FALSE(outputModelCandidatePinClaimedBy(
        TARGET_LED_STRIP_GPIO, OUTPUT_CANDIDATE_CLAIM_LED_STRIP));
}

static void test_status_led_deinit_is_safe_and_reinit_possible(void)
{
    int writes;

    TEST_ASSERT_TRUE(statusLedInit(TARGET_STATUS_LED_GPIO));
    statusLedSetState(STATUS_LED_ARMED);
    statusLedSetEnabled(true);
    statusLedSetBrightness(255);
    statusLedTick(0);
    TEST_ASSERT_TRUE(mockGpioLedLevel());
    writes = mockGpioLedWriteCalls();

    statusLedDeinit();
    TEST_ASSERT_EQUAL_INT(1, mockGpioLedDeinitCalls());
    statusLedTick(100);
    TEST_ASSERT_EQUAL_INT(writes, mockGpioLedWriteCalls());
    TEST_ASSERT_EQUAL_INT(1, mockGpioLedInitCalls());

    statusLedDeinit();
    TEST_ASSERT_EQUAL_INT(2, mockGpioLedDeinitCalls());
    TEST_ASSERT_TRUE(statusLedInit(TARGET_STATUS_LED_GPIO));
    TEST_ASSERT_EQUAL_INT(2, mockGpioLedInitCalls());
    statusLedTick(200);
    TEST_ASSERT_GREATER_THAN_INT(writes, mockGpioLedWriteCalls());
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_defaults_static_exclude_status_and_leave_strip_free);
    RUN_TEST(test_strip_enable_disable_unarmed_claims_and_reconfigures);
    RUN_TEST(test_strip_enable_invalid_plan_has_no_partial_claim);
    RUN_TEST(test_strip_non_candidate_pin_skips_candidate_gate);
    RUN_TEST(test_status_feature_enable_disable_unarmed_no_candidate_reentry);
    RUN_TEST(test_status_enable_refused_while_armed);
    RUN_TEST(test_status_disable_refused_while_armed);
    RUN_TEST(test_strip_enable_refused_while_armed);
    RUN_TEST(test_strip_disable_refused_while_armed);
    RUN_TEST(test_feature_apply_mask_drives_candidate_strip_flow);
    RUN_TEST(test_feature_apply_mask_armed_leaves_mask_unchanged);
    RUN_TEST(test_status_led_deinit_is_safe_and_reinit_possible);
    return UNITY_END();
}
