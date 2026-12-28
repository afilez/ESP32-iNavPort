/*
 * FC_C6_NOGYRO candidate output-model adapter, PWM output and O3 wiring test.
 */
#include "unity.h"

#if defined(CONFIG_TARGET_FC_C6_GY87)
#error "NOGYRO test must not inherit FC_C6_GY87"
#endif
#if !defined(CONFIG_TARGET_FC_C6_NOGYRO) || !CONFIG_TARGET_FC_C6_NOGYRO
#error "NOGYRO test requires CONFIG_TARGET_FC_C6_NOGYRO=1"
#endif

#include "attitude/attitude.h"
#include "config/feature_map.h"
#include "config/param.h"
#include "config/pg.h"
#include "config/port_config.h"
#include "control/mixer.h"
#include "control/setpoint.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "hal_pwm.h"
#include "mock_pwm.h"
#include "pwm/output_candidate.h"
#include "pwm/output_model.h"
#include "pwm/servo_protocol.h"
#include "pwm/pwm_output.h"
#include "rc/failsafe.h"
#include "rc/rc_channels.h"
#include "rc/rc_output.h"
#include "rx/rx.h"
#include "target_config.h"

#include <stdint.h>
#include <string.h>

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

void setUp(void)
{
    pwmOutputDeinit();
    mockPwmReset();
    TEST_ASSERT_TRUE(paramInit());
    pgResetAll();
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
    s_nowMs = 1000u;
    s_nowMs += 800u;
    failsafeOnValidDataReceived();
    s_logCount = 0;
}

void tearDown(void)
{
}

static void enableAdcMeterOptions(void)
{
    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("current_meter_type", 1, NULL));
    TEST_ASSERT_TRUE(paramSetU32Bits(
        "feature_mask", (uint32_t)(featureMask() | FEATURE_VBAT |
                                   FEATURE_CURRENT_METER)));
}

static void setMotorRules(uint8_t count)
{
    motorMixer_t motor = { 65536, 0, 0, 0 };

    motorProfileReset();
    for (uint8_t i = 0; i < count; ++i) {
        TEST_ASSERT_TRUE(motorMixerSet(i, &motor));
    }
}

static void setServoRulesSequential(uint8_t firstTarget, uint8_t count)
{
    for (uint8_t i = 0; i < count; ++i) {
        servoMixer_t rule = {
            (uint8_t)(firstTarget + i), INPUT_RC_ROLL, 100, 0, -1
        };

        TEST_ASSERT_TRUE(servoMixerSet(i, &rule));
    }
}

static void setServoRule(uint8_t index, uint8_t target)
{
    servoMixer_t rule = { target, INPUT_RC_ROLL, 100, 0, -1 };

    TEST_ASSERT_TRUE(servoMixerSet(index, &rule));
}

static void assertPlanSourceOrder(const outputCandidatePlan_t *plan,
                                  const uint8_t *expected, uint8_t count)
{
    TEST_ASSERT_EQUAL_UINT8(count, plan->activeCount);
    for (uint8_t i = 0; i < count; ++i) {
        TEST_ASSERT_EQUAL_UINT8(expected[i], plan->outputs[i].sourceS);
        TEST_ASSERT_EQUAL_UINT8(i, plan->outputs[i].hardwareChannel);
    }
}

static void test_plan_n5_working_example_end_to_end(void)
{
    static const uint8_t expectedSourceS[] = {
        0, 1, 2, 3, 4, 6, 8, 9, 12, 13,
    };
    static const int8_t expectedServoPins[] = {
        19, 18, 14, 9, 1, 4, 5, 2, 3,
    };
    static const uint8_t expectedServoSourceS[] = {
        1, 2, 3, 4, 6, 8, 9, 12, 13,
    };
    const outputCandidatePlan_t *plan;
    char err[96] = "";

    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("feature_status_led", 0, NULL));
    enableAdcMeterOptions();
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 0, NULL));
    portConfigInit();
    TEST_ASSERT_TRUE(portConfigApplyPort(1u, SERIAL_FUNCTION_GPS, NULL, err,
                                         sizeof(err)));
    setMotorRules(1u);
    setServoRulesSequential(0u, 11u);

    TEST_ASSERT_FALSE(outputModelBootResolve());
    plan = outputModelPlan();
    TEST_ASSERT_NOT_NULL(plan);
    TEST_ASSERT_TRUE(plan->frequencyValid);
    TEST_ASSERT_FALSE(plan->motorMissing);
    TEST_ASSERT_NOT_NULL(strstr(plan->error, "servo"));
    TEST_ASSERT_EQUAL_UINT8(10u, plan->activeCount);
    TEST_ASSERT_EQUAL_UINT8(1u, plan->motorRequested);
    TEST_ASSERT_EQUAL_UINT8(1u, plan->motorAssigned);
    TEST_ASSERT_EQUAL_UINT8(11u, plan->servoRequested);
    TEST_ASSERT_EQUAL_UINT8(9u, plan->servoAssigned);
    TEST_ASSERT_EQUAL_UINT8(2u, plan->unassignedServoCount);
    assertPlanSourceOrder(plan, expectedSourceS, 10u);
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_DOMAIN_MOTOR,
                            plan->outputs[0].domain);
    TEST_ASSERT_EQUAL_UINT32(333u, plan->outputs[0].frequencyHz);
    TEST_ASSERT_EQUAL_INT8(20, plan->outputs[0].pin);
    for (uint8_t i = 0; i < 9u; ++i) {
        const outputCandidateOutput_t *output = &plan->outputs[i + 1u];

        TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_DOMAIN_SERVO,
                                output->domain);
        TEST_ASSERT_EQUAL_INT8(expectedServoPins[i], output->pin);
        TEST_ASSERT_EQUAL_UINT32(50u, output->frequencyHz);
        TEST_ASSERT_EQUAL_UINT8(i, output->targetChannel);
        TEST_ASSERT_EQUAL_INT8((int8_t)expectedServoSourceS[i],
                               plan->servoSourceS[i]);
    }
    TEST_ASSERT_EQUAL_INT8(OUTPUT_CANDIDATE_SOURCE_NONE,
                           plan->servoSourceS[9]);
    TEST_ASSERT_EQUAL_INT8(OUTPUT_CANDIDATE_SOURCE_NONE,
                           plan->servoSourceS[10]);
    TEST_ASSERT_EQUAL_UINT8(10u, outputModelActiveCount());
    TEST_ASSERT_EQUAL_INT8(20, outputModelActivePin(0));
    TEST_ASSERT_EQUAL_INT8(3, outputModelActivePin(9));
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_DOMAIN_SERVO,
                            outputModelActiveDomain(9));
    TEST_ASSERT_FALSE(rcOutputReconfigurePwm());
}

static void test_esc_meters_do_not_claim_adc_pins(void)
{
    enableAdcMeterOptions();
    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", 2, NULL));
    TEST_ASSERT_TRUE(paramSet("current_meter_type", 4, NULL));
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 2, NULL));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootAdcVbatChannel);
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootAdcCurrentChannel);
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_FREE,
                            outputModelCandidatePinClaim(0));
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_FREE,
                            outputModelCandidatePinClaim(1));

    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("current_meter_type", 1, NULL));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(1u, outputModelBootSnapshot()->bootAdcVbatChannel);
    TEST_ASSERT_EQUAL_UINT8(2u, outputModelBootSnapshot()->bootAdcCurrentChannel);
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_ADC,
                            outputModelCandidatePinClaim(0));
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_ADC,
                            outputModelCandidatePinClaim(1));

    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("current_meter_type", 5, NULL));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootAdcVbatChannel);
    TEST_ASSERT_EQUAL_UINT8(2u, outputModelBootSnapshot()->bootAdcCurrentChannel);
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_FREE,
                            outputModelCandidatePinClaim(0));
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_ADC,
                            outputModelCandidatePinClaim(1));

    TEST_ASSERT_TRUE(paramSetU32Bits(
        "feature_mask", (uint32_t)(featureMask() & ~FEATURE_CURRENT_METER)));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootAdcCurrentChannel);
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_FREE,
                            outputModelCandidatePinClaim(1));
}

static void test_candidate_membership_and_static_exclusion(void)
{
    static const uint8_t expectedTimers[] = {
        0, 1, 1, 1, 1, 2, 2, 3, 4, 4, 5, 5, 6, 6,
    };
    const outputCandidateTable_t *table = outputModelCandidateTable();

    TEST_ASSERT_NOT_NULL(table);
    for (uint8_t i = 0; i < TARGET_OUTPUT_CANDIDATE_COUNT; ++i) {
        TEST_ASSERT_EQUAL_UINT8(expectedTimers[i],
                                table->descriptors[i].virtualTimer);
        TEST_ASSERT_TRUE(table->descriptors[i].virtualTimer <= 6u);
        TEST_ASSERT_EQUAL_HEX16(
            (uint16_t)(OUTPUT_CANDIDATE_USE_MOTOR |
                       OUTPUT_CANDIDATE_USE_SERVO |
                       (i == 7u ? OUTPUT_CANDIDATE_USE_LED : 0u)),
            table->descriptors[i].allowedUsage);
    }
    TEST_ASSERT_TRUE(outputModelCandidatePinInTable(20));
    TEST_ASSERT_TRUE(outputModelCandidatePinInTable(8));
    TEST_ASSERT_TRUE(outputModelCandidatePinInTable(2));
    TEST_ASSERT_TRUE(outputModelCandidatePinInTable(3));
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_FREE,
                            outputModelCandidatePinClaim(2));
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_FREE,
                            outputModelCandidatePinClaim(3));
    TEST_ASSERT_FALSE(outputModelCandidatePinClaimedBy(2,
                                                       OUTPUT_CANDIDATE_CLAIM_I2C));
    TEST_ASSERT_FALSE(outputModelCandidatePinClaimedBy(3,
                                                       OUTPUT_CANDIDATE_CLAIM_I2C));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(TARGET_STATUS_LED_GPIO));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(16));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(17));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(-1));

    TEST_ASSERT_TRUE(paramSet("feature_status_led", 1, NULL));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(TARGET_STATUS_LED_GPIO));
    TEST_ASSERT_FALSE(outputModelCandidatePinClaimedBy(
        TARGET_STATUS_LED_GPIO, OUTPUT_CANDIDATE_CLAIM_STATUS_LED));
    TEST_ASSERT_FALSE(outputModelCandidatePinFree(TARGET_STATUS_LED_GPIO));
    TEST_ASSERT_FALSE(outputModelCandidatePinActive(TARGET_STATUS_LED_GPIO));
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelPlan()->activeCount);

    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 1, NULL));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_TRUE(outputModelCandidatePinInTable(TARGET_LED_STRIP_GPIO));
    TEST_ASSERT_TRUE(outputModelCandidatePinClaimedBy(
        TARGET_LED_STRIP_GPIO, OUTPUT_CANDIDATE_CLAIM_LED_STRIP));
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_LED_STRIP,
                            outputModelCandidatePinClaim(TARGET_LED_STRIP_GPIO));
}

static void test_runtime_declaration_toggle_matrix(void)
{
    static const int8_t allPins[] = {
        20, 19, 18, 14, 9, 0, 1, 8, 4, 5, 6, 7, 2, 3,
    };
    char err[96] = "";

    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelPlan()->activeCount);
    for (uint8_t i = 0; i < TARGET_OUTPUT_CANDIDATE_COUNT; ++i) {
        TEST_ASSERT_TRUE(outputModelCandidatePinFree(allPins[i]));
    }
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(TARGET_STATUS_LED_GPIO));

    enableAdcMeterOptions();
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 2, NULL));
    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 1, NULL));
    TEST_ASSERT_TRUE(portConfigApplyPort(1u, SERIAL_FUNCTION_GPS, NULL, err,
                                         sizeof(err)));
    TEST_ASSERT_TRUE(portConfigApplyPort(2u, SERIAL_FUNCTION_MSP, NULL, err,
                                         sizeof(err)));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_ADC,
                            outputModelCandidatePinClaim(0));
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_ADC,
                            outputModelCandidatePinClaim(1));
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_LED_STRIP,
                            outputModelCandidatePinClaim(8));
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_UART_TX,
                            outputModelCandidatePinClaim(5));
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_UART_RX,
                            outputModelCandidatePinClaim(4));
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_UART_TX,
                            outputModelCandidatePinClaim(6));
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_UART_RX,
                            outputModelCandidatePinClaim(7));
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_FREE,
                            outputModelCandidatePinClaim(2));
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_FREE,
                            outputModelCandidatePinClaim(3));
    TEST_ASSERT_FALSE(outputModelCandidatePinClaimedBy(2,
                                                       OUTPUT_CANDIDATE_CLAIM_I2C));
    TEST_ASSERT_FALSE(outputModelCandidatePinClaimedBy(3,
                                                       OUTPUT_CANDIDATE_CLAIM_I2C));

    TEST_ASSERT_TRUE(paramSet("feature_status_led", 1, NULL));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_FREE,
                            outputModelCandidatePinClaim(2));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(TARGET_STATUS_LED_GPIO));
    TEST_ASSERT_FALSE(outputModelCandidatePinClaimedBy(
        TARGET_STATUS_LED_GPIO, OUTPUT_CANDIDATE_CLAIM_STATUS_LED));

    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 0, NULL));
    portConfigInit();
    TEST_ASSERT_TRUE(outputModelBootResolve());
    for (uint8_t i = 0; i < TARGET_OUTPUT_CANDIDATE_COUNT; ++i) {
        TEST_ASSERT_TRUE(outputModelCandidatePinFree(allPins[i]));
        TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_FREE,
                                outputModelCandidatePinClaim(allPins[i]));
    }
}

static void test_twelve_channel_cap_shortage_sets_pwm_error(void)
{
    static const uint8_t expectedSourceS[] = {
        0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11,
    };
    const outputCandidatePlan_t *plan;
    rcChannels_t channels;

    setMotorRules(1u);
    setServoRulesSequential(0u, 14u);

    TEST_ASSERT_FALSE(outputModelBootResolve());
    plan = outputModelPlan();
    TEST_ASSERT_EQUAL_UINT8(12u, plan->activeCount);
    TEST_ASSERT_EQUAL_UINT8(1u, plan->motorAssigned);
    TEST_ASSERT_EQUAL_UINT8(14u, plan->servoRequested);
    TEST_ASSERT_EQUAL_UINT8(11u, plan->servoAssigned);
    TEST_ASSERT_EQUAL_UINT8(3u, plan->unassignedServoCount);
    TEST_ASSERT_FALSE(plan->motorMissing);
    TEST_ASSERT_TRUE(plan->frequencyValid);
    TEST_ASSERT_NOT_NULL(strstr(plan->error, "servo"));
    assertPlanSourceOrder(plan, expectedSourceS, 12u);
    TEST_ASSERT_EQUAL_INT8(OUTPUT_CANDIDATE_SOURCE_NONE,
                           plan->servoSourceS[11]);
    TEST_ASSERT_EQUAL_INT8(OUTPUT_CANDIDATE_SOURCE_NONE,
                           plan->servoSourceS[13]);

    mockPwmReset();
    TEST_ASSERT_FALSE(rcOutputInit());
    TEST_ASSERT_EQUAL_UINT8(0u, rcOutputCount());
    TEST_ASSERT_FALSE(mockPwmConfiguredLedc(0));
    TEST_ASSERT_FALSE(mockPwmConfiguredMcpwm(0));
    TEST_ASSERT_EQUAL_INT(0, mockPwmPulseWrites());
    channels = s_rx;
    channels.channel[4].data = 2000u;
    channels.channel[3].data = 1000u;
    channels.valid = true;
    channels.lastUpdateMs = s_nowMs;
    s_rx = channels;
    rcOutputProcess(&s_rx, NULL, OUTPUT_MODE_MANUAL, 10000u);
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    TEST_ASSERT_TRUE((rcOutputArmingDisableFlags() &
                      ARMING_DISABLED_PWM_OUTPUT_ERROR) != 0u);
    TEST_ASSERT_EQUAL_INT(0, mockPwmPulseWrites());
}

static void test_target_channel_mapping_pwm_pins_frequencies_and_reconfigure(void)
{
    const outputCandidatePlan_t *plan;
    uint16_t pulses[16];
    rcChannels_t channels;

    setMotorRules(1u);
    setServoRule(0u, 2u);
    servoParams[2].middle = 1600;
    TEST_ASSERT_TRUE(outputModelBootResolve());
    plan = outputModelPlan();
    TEST_ASSERT_EQUAL_UINT8(2u, plan->activeCount);
    TEST_ASSERT_EQUAL_UINT8(0u, plan->outputs[0].sourceS);
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_DOMAIN_MOTOR,
                            plan->outputs[0].domain);
    TEST_ASSERT_EQUAL_UINT8(1u, plan->outputs[1].sourceS);
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_DOMAIN_SERVO,
                            plan->outputs[1].domain);
    TEST_ASSERT_EQUAL_UINT8(2u, plan->outputs[1].targetChannel);
    TEST_ASSERT_EQUAL_INT8(19, plan->outputs[1].pin);
    TEST_ASSERT_EQUAL_INT8(1, plan->servoSourceS[2]);

    TEST_ASSERT_EQUAL_INT(333, pwmOutputResolveFrequency(0));
    TEST_ASSERT_EQUAL_INT(50, pwmOutputResolveFrequency(1));
    TEST_ASSERT_TRUE(plan->outputs[1].hasRule);
    TEST_ASSERT_TRUE(rcOutputInit());
    TEST_ASSERT_EQUAL_UINT8(2u, rcOutputCount());
    TEST_ASSERT_TRUE(mockPwmConfiguredLedc(0));
    TEST_ASSERT_TRUE(mockPwmConfiguredLedc(1));
    TEST_ASSERT_EQUAL_INT(20, mockPwmLedcPin(0));
    TEST_ASSERT_EQUAL_INT(19, mockPwmLedcPin(1));
    TEST_ASSERT_EQUAL_UINT32(333u, mockPwmLedcFrequency(0));
    TEST_ASSERT_EQUAL_UINT32(50u, mockPwmLedcFrequency(1));
    TEST_ASSERT_EQUAL_UINT8(2u, pwmOutputGetPulses(pulses, 16u));
    TEST_ASSERT_EQUAL_UINT16(mixerMotorZeroUs(), pulses[0]);
    TEST_ASSERT_EQUAL_UINT16(1600u, pulses[1]);
    TEST_ASSERT_FALSE(rcOutputReconfigurePwm());

    channels = s_rx;
    channels.channel[4].data = 1000u;
    channels.channel[3].data = 1000u;
    channels.valid = true;
    channels.lastUpdateMs = s_nowMs;
    s_rx = channels;
    rcOutputProcess(&s_rx, NULL, OUTPUT_MODE_MANUAL, 10000u);
    s_rx.channel[4].data = 2000u;
    rcOutputProcess(&s_rx, NULL, OUTPUT_MODE_MANUAL, 10000u);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    TEST_ASSERT_FALSE(rcOutputReconfigurePwm());
}

static void test_disarmed_rc_throttle_mixes_and_stabilized_uses_mincommand(void)
{
    servoMixer_t rcRule = { 0u, INPUT_RC_THROTTLE, 100, 0, -1 };
    servoMixer_t stabRule = { 1u, INPUT_STABILIZED_THROTTLE, 100, 0, -1 };
    uint16_t pulses[16];
    rcChannels_t channels;

    TEST_ASSERT_TRUE(servoMixerSet(0, &rcRule));
    TEST_ASSERT_TRUE(servoMixerSet(1, &stabRule));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_TRUE(rcOutputInit());

    channels = s_rx;
    channels.channel[4].data = 1000u;
    channels.channel[3].data = 2000u;
    channels.valid = true;
    channels.lastUpdateMs = s_nowMs;
    s_rx = channels;
    rcOutputProcess(&s_rx, NULL, OUTPUT_MODE_MANUAL, 10000u);

    TEST_ASSERT_FALSE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_UINT8(2u, pwmOutputGetPulses(pulses, 16u));
    TEST_ASSERT_EQUAL_UINT16(2000u, pulses[0]);
    TEST_ASSERT_EQUAL_UINT16(mixerMinCommandUs(), pulses[1]);
}

static void test_motor_missing_flag_blocks_pwm_availability(void)
{
    const outputCandidatePlan_t *plan;
    rcChannels_t channels;
    char err[96] = "";

    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("feature_status_led", 1, NULL));
    enableAdcMeterOptions();
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 2, NULL));
    portConfigInit();
    TEST_ASSERT_TRUE(portConfigApplyPort(1u, SERIAL_FUNCTION_GPS, NULL, err,
                                         sizeof(err)));
    TEST_ASSERT_TRUE(portConfigApplyPort(2u, SERIAL_FUNCTION_UNUSED_1, NULL,
                                         err, sizeof(err)));
    setMotorRules(8u);

    TEST_ASSERT_FALSE(outputModelBootResolve());
    plan = outputModelPlan();
    TEST_ASSERT_TRUE(plan->motorMissing);
    TEST_ASSERT_EQUAL_UINT8(8u, plan->motorRequested);
    TEST_ASSERT_EQUAL_UINT8(7u, plan->motorAssigned);
    TEST_ASSERT_EQUAL_UINT8(7u, plan->activeCount);
    TEST_ASSERT_TRUE(plan->frequencyValid);
    TEST_ASSERT_NOT_NULL(strstr(plan->error, "motor"));

    mockPwmReset();
    TEST_ASSERT_FALSE(rcOutputInit());
    TEST_ASSERT_EQUAL_UINT8(0u, rcOutputCount());
    TEST_ASSERT_FALSE(mockPwmConfiguredLedc(0));
    TEST_ASSERT_FALSE(mockPwmConfiguredMcpwm(0));
    TEST_ASSERT_EQUAL_INT(0, mockPwmPulseWrites());
    channels = s_rx;
    channels.channel[4].data = 2000u;
    channels.channel[3].data = 1000u;
    channels.valid = true;
    channels.lastUpdateMs = s_nowMs;
    s_rx = channels;
    rcOutputProcess(&s_rx, NULL, OUTPUT_MODE_MANUAL, 10000u);
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    TEST_ASSERT_TRUE((rcOutputArmingDisableFlags() &
                      ARMING_DISABLED_PWM_OUTPUT_ERROR) != 0u);
    TEST_ASSERT_EQUAL_INT(0, mockPwmPulseWrites());
}

static void test_boot_plan_is_frozen_until_reboot_resolve(void)
{
    const outputCandidatePlan_t *plan;
    outputCandidatePlan_t before;

    setMotorRules(1u);
    setServoRulesSequential(0u, 1u);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    plan = outputModelPlan();
    TEST_ASSERT_EQUAL_UINT8(2u, plan->activeCount);
    before = *plan;

    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 1, NULL));
    setMotorRules(2u);
    TEST_ASSERT_EQUAL_MEMORY(&before, outputModelPlan(), sizeof(before));
    TEST_ASSERT_EQUAL_UINT8(2u, outputModelPlan()->activeCount);

    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(3u, outputModelPlan()->activeCount);
}

static void test_boot_snapshot_fields_and_repeat_determinism(void)
{
    outputCandidatePlan_t firstPlan;
    outputBootSnapshot_t firstSnapshot;
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("servo_pwm_rate", 50, NULL));
    TEST_ASSERT_TRUE(paramSet("motor_pwm_protocol", 0, NULL));
    setMotorRules(1u);
    setServoRulesSequential(2u, 3u);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    firstPlan = *outputModelPlan();
    firstSnapshot = *outputModelBootSnapshot();
    TEST_ASSERT_EQUAL_UINT8(2u, firstSnapshot.bootServoMin);
    TEST_ASSERT_EQUAL_UINT8(4u, firstSnapshot.bootServoMax);
    TEST_ASSERT_EQUAL_UINT8(3u, firstSnapshot.bootServoSpan);
    TEST_ASSERT_EQUAL_UINT8(1u, firstSnapshot.bootMotorCount);
    TEST_ASSERT_EQUAL_UINT32(50u, firstSnapshot.bootServoPwmRateHz);
    TEST_ASSERT_EQUAL_UINT8(SERVO_PROTOCOL_PWM, firstSnapshot.bootServoProtocol);
    TEST_ASSERT_EQUAL_UINT8(0u, firstSnapshot.bootMotorPwmProtocol);
    TEST_ASSERT_EQUAL_UINT8(0u, firstSnapshot.bootAdcVbatChannel);
    TEST_ASSERT_EQUAL_UINT8(0u, firstSnapshot.bootAdcCurrentChannel);
    TEST_ASSERT_TRUE(firstSnapshot.bootLedStripEnabled);
    TEST_ASSERT_EQUAL_INT8(TARGET_LED_STRIP_GPIO, firstSnapshot.bootLedStripPin);
    TEST_ASSERT_EQUAL_MEMORY(&serialConfig, &firstSnapshot.bootSerialConfig,
                             sizeof(serialConfig));

    /* Repeating boot resolution with the same config is deterministic. */
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_MEMORY(&firstPlan, outputModelPlan(),
                             sizeof(firstPlan));
    TEST_ASSERT_EQUAL_MEMORY(&firstSnapshot, outputModelBootSnapshot(),
                             sizeof(firstSnapshot));

    /* Config-view writes do not alter the frozen snapshots until reboot. */
    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("servo_pwm_rate", 100, NULL));
    TEST_ASSERT_TRUE(paramSet("motor_pwm_protocol", 2, NULL));
    TEST_ASSERT_TRUE(paramGet("feature_led_strip", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
    TEST_ASSERT_EQUAL_MEMORY(&firstPlan, outputModelPlan(),
                             sizeof(firstPlan));
    TEST_ASSERT_EQUAL_MEMORY(&firstSnapshot, outputModelBootSnapshot(),
                             sizeof(firstSnapshot));

    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_FALSE(outputModelBootSnapshot()->bootLedStripEnabled);
    TEST_ASSERT_EQUAL_UINT32(100u, outputModelBootSnapshot()->bootServoPwmRateHz);
    TEST_ASSERT_EQUAL_UINT8(2u, outputModelBootSnapshot()->bootMotorPwmProtocol);
    TEST_ASSERT_FALSE(outputModelCandidatePinClaimedBy(
        TARGET_LED_STRIP_GPIO, OUTPUT_CANDIDATE_CLAIM_LED_STRIP));
}

static void test_timer_output_mode_overrides_group_allocation_and_led(void)
{
    const outputCandidatePlan_t *plan;
    const outputBootSnapshot_t *snapshot;

    TEST_ASSERT_EQUAL_UINT8(7u, outputModelVirtualTimerCount());
    for (uint8_t i = 0u; i < TIMER_OUTPUT_OVERRIDE_COUNT; ++i) {
        TEST_ASSERT_EQUAL_UINT8(TIMER_OUTPUT_MODE_AUTO,
                                timerOutputModeConfigGet(i));
    }
    TEST_ASSERT_EQUAL_INT8(TARGET_LED_STRIP_GPIO, outputModelTimerLedPin());
    TEST_ASSERT_FALSE(outputTimerModeSetConfig(
        TIMER_OUTPUT_OVERRIDE_COUNT, TIMER_OUTPUT_MODE_MOTORS));
    TEST_ASSERT_FALSE(outputTimerModeSetConfig(
        1u, (uint8_t)TIMER_OUTPUT_MODE_COUNT));

    TEST_ASSERT_TRUE(outputTimerModeSetConfig(1u,
                                              TIMER_OUTPUT_MODE_MOTORS));
    mixerProfilesReset();
    setMotorRules(1u);
    setServoRulesSequential(0u, 1u);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    plan = outputModelPlan();
    TEST_ASSERT_EQUAL_UINT8(2u, plan->activeCount);
    TEST_ASSERT_EQUAL_UINT8(0u, plan->outputs[0].sourceS);
    TEST_ASSERT_EQUAL_INT8(20, plan->outputs[0].pin);
    TEST_ASSERT_EQUAL_UINT8(5u, plan->outputs[1].sourceS);
    TEST_ASSERT_EQUAL_INT8(0, plan->outputs[1].pin);
    TEST_ASSERT_EQUAL_HEX16(OUTPUT_CANDIDATE_USE_MOTOR,
                            outputModelCandidateAllowedUsage(1u));
    TEST_ASSERT_EQUAL_HEX16(
        OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
        outputModelCandidateAllowedUsage(5u));

    TEST_ASSERT_TRUE(outputTimerModeSetConfig(1u,
                                              TIMER_OUTPUT_MODE_SERVOS));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    plan = outputModelPlan();
    TEST_ASSERT_EQUAL_UINT8(2u, plan->activeCount);
    TEST_ASSERT_EQUAL_UINT8(0u, plan->outputs[0].sourceS);
    TEST_ASSERT_EQUAL_UINT8(1u, plan->outputs[1].sourceS);
    TEST_ASSERT_EQUAL_INT8(19, plan->outputs[1].pin);
    TEST_ASSERT_EQUAL_HEX16(OUTPUT_CANDIDATE_USE_SERVO,
                            outputModelCandidateAllowedUsage(1u));

    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 1, NULL));
    TEST_ASSERT_TRUE(outputTimerModeSetConfig(1u, TIMER_OUTPUT_MODE_LED));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    snapshot = outputModelBootSnapshot();
    TEST_ASSERT_EQUAL_INT8(19, outputModelActiveLedPin());
    TEST_ASSERT_EQUAL_INT8(19, snapshot->bootLedStripPin);
    TEST_ASSERT_TRUE(outputModelCandidatePinClaimedBy(
        19, OUTPUT_CANDIDATE_CLAIM_LED_STRIP));
    TEST_ASSERT_FALSE(outputModelCandidatePinClaimedBy(
        18, OUTPUT_CANDIDATE_CLAIM_LED_STRIP));
    for (uint8_t i = 1u; i <= 4u; ++i) {
        TEST_ASSERT_EQUAL_HEX16(0u, outputModelCandidateAllowedUsage(i));
    }
    plan = outputModelPlan();
    TEST_ASSERT_EQUAL_UINT8(2u, plan->activeCount);
    TEST_ASSERT_EQUAL_UINT8(0u, plan->outputs[0].sourceS);
    TEST_ASSERT_EQUAL_UINT8(5u, plan->outputs[1].sourceS);
    TEST_ASSERT_EQUAL_INT8(0, plan->outputs[1].pin);

    TEST_ASSERT_TRUE(outputTimerModeSetConfig(1u, TIMER_OUTPUT_MODE_AUTO));
    TEST_ASSERT_TRUE(outputTimerModeSetConfig(3u, TIMER_OUTPUT_MODE_MOTORS));
    mixerProfilesReset();
    setMotorRules(8u);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    snapshot = outputModelBootSnapshot();
    TEST_ASSERT_EQUAL_INT8(-1, outputModelActiveLedPin());
    TEST_ASSERT_EQUAL_INT8(-1, snapshot->bootLedStripPin);
    TEST_ASSERT_FALSE(outputModelCandidatePinClaimedBy(
        TARGET_LED_STRIP_GPIO, OUTPUT_CANDIDATE_CLAIM_LED_STRIP));
    TEST_ASSERT_EQUAL_HEX16(OUTPUT_CANDIDATE_USE_MOTOR,
                            outputModelCandidateAllowedUsage(7u));
    plan = outputModelPlan();
    TEST_ASSERT_EQUAL_UINT8(8u, plan->activeCount);
    TEST_ASSERT_EQUAL_UINT8(8u, plan->motorAssigned);
    TEST_ASSERT_EQUAL_UINT8(7u, plan->outputs[7].sourceS);
    TEST_ASSERT_EQUAL_INT8(8, plan->outputs[7].pin);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_plan_n5_working_example_end_to_end);
    RUN_TEST(test_esc_meters_do_not_claim_adc_pins);
    RUN_TEST(test_candidate_membership_and_static_exclusion);
    RUN_TEST(test_runtime_declaration_toggle_matrix);
    RUN_TEST(test_twelve_channel_cap_shortage_sets_pwm_error);
    RUN_TEST(test_target_channel_mapping_pwm_pins_frequencies_and_reconfigure);
    RUN_TEST(test_disarmed_rc_throttle_mixes_and_stabilized_uses_mincommand);
    RUN_TEST(test_motor_missing_flag_blocks_pwm_availability);
    RUN_TEST(test_boot_plan_is_frozen_until_reboot_resolve);
    RUN_TEST(test_boot_snapshot_fields_and_repeat_determinism);
    RUN_TEST(test_timer_output_mode_overrides_group_allocation_and_led);
    return UNITY_END();
}
