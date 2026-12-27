/*
 * Per-TARGET candidate S output model tests.
 *
 * The same source is compiled for FC_C6_GY87 and FC_S3_GY87 to assert each
 * target's static candidate table, runtime claim matrix, active capacity,
 * motor frequency, and feature-pin exclusion behavior.
 */
#include "unity.h"

#if defined(CONFIG_TARGET_FC_C6_NOGYRO)
#error "candidate target test must not inherit FC_C6_NOGYRO"
#endif

#include "attitude/attitude.h"
#include "config/feature_map.h"
#include "config/output_config_guard.h"
#include "config/param.h"
#include "config/pg.h"
#include "config/pin_plan.h"
#include "config/port_config.h"
#include "control/mixer.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "hal_adc.h"
#include "hal_pwm.h"
#include "led/led_config.h"
#include "led/led_strip.h"
#include "led/status_led.h"
#include "mock_gpio_led.h"
#include "mock_pwm.h"
#include "mock_ws2812.h"
#include "pwm/output_candidate.h"
#include "pwm/output_model.h"
#include "pwm/servo_protocol.h"
#include "pwm/pwm_output.h"
#include "rc/failsafe.h"
#include "rc/rc_channels.h"
#include "rc/rc_output.h"
#include "rx/rx.h"
#include "sensors/adc.h"
#include "sensors/battery.h"
#include "target_config.h"

#include <stdint.h>
#include <string.h>

#if defined(CONFIG_TARGET_FC_C6_GY87) && CONFIG_TARGET_FC_C6_GY87
#define EXPECTED_TARGET_NAME "FC_C6_GY87"
#define EXPECTED_CANDIDATE_COUNT 12u
#define EXPECTED_VIRTUAL_TIMER_COUNT 6u
#define EXPECTED_INITIAL_ACTIVE_WITH_DEFAULTS 5u
#define EXPECTED_FULL_ACTIVE_COUNT 12u
static const int8_t s_expectedCandidatePins[] = {
    20, 19, 18, 14, 9, 0, 1, 8, 5, 4, 6, 7,
};
static const uint8_t s_expectedCandidateTimers[] = {
    0, 1, 1, 1, 1, 2, 2, 3, 3, 4, 4, 5,
};
static const uint16_t s_expectedCandidateCaps[] = {
    OUTPUT_CANDIDATE_CAP_PWM,
    OUTPUT_CANDIDATE_CAP_PWM,
    OUTPUT_CANDIDATE_CAP_PWM,
    OUTPUT_CANDIDATE_CAP_PWM,
    OUTPUT_CANDIDATE_CAP_PWM,
    OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_ADC,
    OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_ADC,
    OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_LED_STRIP,
    OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_UART_TX,
    OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_UART_RX,
    OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_UART_TX,
    OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_UART_RX,
};
static const uint16_t s_expectedCandidateUsage[] = {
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
};
#elif defined(CONFIG_TARGET_FC_S3_GY87) && CONFIG_TARGET_FC_S3_GY87
#if defined(TARGET_STATUS_LED_GPIO)
#error "FC_S3_GY87 has no discrete status LED"
#endif
#if defined(ADC_CHANNEL_1_PIN) || defined(ADC_CHANNEL_1_UNIT) || \
    defined(ADC_CHANNEL_1_ADC_CHANNEL) || defined(ADC_CHANNEL_2_PIN) || \
    defined(ADC_CHANNEL_2_UNIT) || defined(ADC_CHANNEL_2_ADC_CHANNEL)
#error "FC_S3_GY87 has no ADC pin mapping"
#endif
#define EXPECTED_TARGET_NAME "FC_S3_GY87"
#define EXPECTED_CANDIDATE_COUNT 7u
#define EXPECTED_VIRTUAL_TIMER_COUNT 3u
#define EXPECTED_INITIAL_ACTIVE_WITH_DEFAULTS 7u
#define EXPECTED_FULL_ACTIVE_COUNT 7u
static const int8_t s_expectedCandidatePins[] = {9, 10, 11, 12, 13, 8, 7};
static const uint8_t s_expectedCandidateTimers[] = {
    0, 1, 1, 1, 1, 2, 2,
};
static const uint16_t s_expectedCandidateCaps[] = {
    OUTPUT_CANDIDATE_CAP_PWM, OUTPUT_CANDIDATE_CAP_PWM,
    OUTPUT_CANDIDATE_CAP_PWM, OUTPUT_CANDIDATE_CAP_PWM,
    OUTPUT_CANDIDATE_CAP_PWM, OUTPUT_CANDIDATE_CAP_PWM,
    OUTPUT_CANDIDATE_CAP_PWM,
};
static const uint16_t s_expectedCandidateUsage[] = {
    OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
    OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
    OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
    OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
    OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
    OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
    OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
};
#else
#error "candidate target test needs FC_C6_GY87 or FC_S3_GY87"
#endif

static uint32_t s_nowMs;
static rcChannels_t s_rx;
static int s_logCount;

static int s_halAdcInitCalls;
static int s_halAdcDeinitCalls;
static uint8_t s_halAdcLastUnit;
static uint8_t s_halAdcLastChannel;
static bool s_fakePinPlanValid;
static pinPlan_t s_fakePinPlan;

static void resetAdcCallCounts(void)
{
    s_halAdcInitCalls = 0;
    s_halAdcDeinitCalls = 0;
    s_halAdcLastUnit = 0u;
    s_halAdcLastChannel = 0u;
}

static void resetAdcMocks(void)
{
    resetAdcCallCounts();
    s_fakePinPlanValid = false;
    memset(&s_fakePinPlan, 0, sizeof(s_fakePinPlan));
}

#if defined(CONFIG_TARGET_FC_C6_GY87) && CONFIG_TARGET_FC_C6_GY87
static void setFakeAdcPinPlan(void)
{
    memset(&s_fakePinPlan, 0, sizeof(s_fakePinPlan));
    s_fakePinPlan.valid = true;
    s_fakePinPlan.owner[0] = PIN_OWNER_ADC;
    s_fakePinPlan.owner[1] = PIN_OWNER_ADC;
    s_fakePinPlan.adcPins[ADC_CHN_1] = 0;
    s_fakePinPlan.adcPins[ADC_CHN_2] = 1;
    s_fakePinPlanValid = true;
}
#endif

bool halAdcInit(uint8_t unit, uint8_t channel)
{
    ++s_halAdcInitCalls;
    s_halAdcLastUnit = unit;
    s_halAdcLastChannel = channel;
    return true;
}

void halAdcDeinit(void)
{
    ++s_halAdcDeinitCalls;
}

uint16_t halAdcReadRaw(uint8_t unit, uint8_t channel)
{
    (void)unit;
    (void)channel;
    return 0u;
}

uint32_t halAdcReadMillivolts(uint8_t unit, uint8_t channel)
{
    (void)unit;
    (void)channel;
    return 0u;
}

uint32_t halAdcRawToMillivolts(uint8_t unit, uint8_t channel, uint16_t raw)
{
    (void)unit;
    (void)channel;
    (void)raw;
    return 0u;
}

const pinPlan_t *pinPlanGet(void)
{
    return s_fakePinPlanValid ? &s_fakePinPlan : NULL;
}

int8_t pinPlanAdcPin(uint8_t channel)
{
    if (!s_fakePinPlanValid || channel >= ADC_CHN_COUNT) {
        return -1;
    }
    return s_fakePinPlan.adcPins[channel];
}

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

static void setServoRulesSequential(uint8_t firstTarget, uint8_t count)
{
    const servoMixer_t terminator = {0, INPUT_RC_ROLL, 0, 0, -1};

    for (uint8_t i = 0; i < MAX_SERVO_RULES; ++i) {
        TEST_ASSERT_TRUE(servoMixerSet(i, &terminator));
    }
    for (uint8_t i = 0; i < count; ++i) {
        servoMixer_t rule = {
            (uint8_t)(firstTarget + i), INPUT_RC_ROLL, 100, 0, -1
        };

        TEST_ASSERT_TRUE(servoMixerSet(i, &rule));
    }
    loadCustomServoMixer();
}

static void freeAllRuntimeClaims(void)
{
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 0, NULL));
    portConfigInit();
    serialConfig.portConfigs[serialPortToRow(1u)].functionMask = 0u;
    serialConfig.portConfigs[serialPortToRow(2u)].functionMask = 0u;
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

#if defined(CONFIG_TARGET_FC_C6_GY87)
static bool armOutputs(void)
{
    rcChannels_t channels;

    makeChannels(&channels, 2000u, 1000u);
    s_rx = channels;
    rcOutputProcess(&s_rx, NULL, OUTPUT_MODE_MANUAL, 10000u);
    return rcOutputIsArmed();
}
#endif

void setUp(void)
{
    outputConfigTestSetBootFrozen(false);
    paramSetRuntimeGuard(NULL);
    resetAdcMocks();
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
    ledConfigInit();
    ledConfigSetStripPin(TARGET_LED_STRIP_GPIO);
    statusLedSetEnabled(true);
    statusLedSetBrightness(255);
    statusLedSetState(STATUS_LED_BOOT);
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
    setMotorRules(0u);
    setServoRulesSequential(0u, 0u);
    (void)outputModelBootResolve();
}

void tearDown(void)
{
}

static void test_candidate_table_exact_caps_and_static_exclusions(void)
{
    const outputCandidateTable_t *table = outputModelCandidateTable();

    TEST_ASSERT_EQUAL_STRING(EXPECTED_TARGET_NAME, TARGET_NAME);
    TEST_ASSERT_EQUAL_INT(1, TARGET_OUTPUT_MODEL_CANDIDATE_S);
    TEST_ASSERT_EQUAL_INT(400, TARGET_MOTOR_PWM_HZ);
    TEST_ASSERT_EQUAL_UINT8(EXPECTED_CANDIDATE_COUNT,
                            TARGET_OUTPUT_CANDIDATE_COUNT);
    TEST_ASSERT_TRUE(TARGET_OUTPUT_CANDIDATE_COUNT <= OUTPUT_CANDIDATE_CAPACITY);
    TEST_ASSERT_NOT_NULL(table);
    TEST_ASSERT_NOT_NULL(table->descriptors);
    TEST_ASSERT_EQUAL_UINT8(EXPECTED_CANDIDATE_COUNT, table->count);

    for (uint8_t i = 0; i < EXPECTED_CANDIDATE_COUNT; ++i) {
        int8_t pin = table->descriptors[i].pin;

        TEST_ASSERT_EQUAL_INT8(s_expectedCandidatePins[i], pin);
        TEST_ASSERT_EQUAL_HEX16(s_expectedCandidateCaps[i],
                                table->descriptors[i].capabilities);
        TEST_ASSERT_EQUAL_UINT8(s_expectedCandidateTimers[i],
                                table->descriptors[i].virtualTimer);
        TEST_ASSERT_TRUE(table->descriptors[i].virtualTimer <
                         EXPECTED_VIRTUAL_TIMER_COUNT);
        TEST_ASSERT_EQUAL_HEX16(s_expectedCandidateUsage[i],
                                table->descriptors[i].allowedUsage);
        TEST_ASSERT_TRUE((table->descriptors[i].capabilities &
                          OUTPUT_CANDIDATE_CAP_PWM) != 0u);
        TEST_ASSERT_TRUE(outputModelCandidatePinInTable(pin));
        for (uint8_t j = 0; j < i; ++j) {
            TEST_ASSERT_NOT_EQUAL_INT8(table->descriptors[j].pin, pin);
        }
        TEST_ASSERT_TRUE(pin >= 0 && pin <= 48);
    }

    TEST_ASSERT_EQUAL_UINT8(0u, table->descriptors[0].virtualTimer);
    for (uint8_t i = 1; i <= 4; ++i) {
        TEST_ASSERT_EQUAL_UINT8(1u, table->descriptors[i].virtualTimer);
    }
#if defined(CONFIG_TARGET_FC_C6_GY87)
    TEST_ASSERT_EQUAL_UINT8(2u, table->descriptors[5].virtualTimer);
    TEST_ASSERT_EQUAL_UINT8(2u, table->descriptors[6].virtualTimer);
    TEST_ASSERT_EQUAL_UINT8(3u, table->descriptors[7].virtualTimer);
    TEST_ASSERT_EQUAL_UINT8(3u, table->descriptors[8].virtualTimer);
    TEST_ASSERT_EQUAL_UINT8(4u, table->descriptors[9].virtualTimer);
    TEST_ASSERT_EQUAL_UINT8(4u, table->descriptors[10].virtualTimer);
    TEST_ASSERT_EQUAL_UINT8(5u, table->descriptors[11].virtualTimer);
#else
    TEST_ASSERT_EQUAL_UINT8(2u, table->descriptors[5].virtualTimer);
    TEST_ASSERT_EQUAL_UINT8(2u, table->descriptors[6].virtualTimer);
#endif

#if defined(CONFIG_TARGET_FC_C6_GY87)
    TEST_ASSERT_TRUE((s_expectedCandidateCaps[5] &
                      OUTPUT_CANDIDATE_CAP_ADC) != 0u);
    TEST_ASSERT_TRUE((s_expectedCandidateCaps[6] &
                      OUTPUT_CANDIDATE_CAP_ADC) != 0u);
    TEST_ASSERT_TRUE((s_expectedCandidateCaps[7] &
                      OUTPUT_CANDIDATE_CAP_LED_STRIP) != 0u);
    TEST_ASSERT_TRUE((s_expectedCandidateCaps[8] &
                      OUTPUT_CANDIDATE_CAP_UART_TX) != 0u);
    TEST_ASSERT_TRUE((s_expectedCandidateCaps[9] &
                      OUTPUT_CANDIDATE_CAP_UART_RX) != 0u);
    TEST_ASSERT_TRUE((s_expectedCandidateCaps[10] &
                      OUTPUT_CANDIDATE_CAP_UART_TX) != 0u);
    TEST_ASSERT_TRUE((s_expectedCandidateCaps[11] &
                      OUTPUT_CANDIDATE_CAP_UART_RX) != 0u);
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(2));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(3));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(TARGET_STATUS_LED_GPIO));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(16));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(17));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(48));
#else
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(3));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(4));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(48));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(5));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(6));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(1));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(2));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(43));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(44));
    for (uint8_t i = 0; i < EXPECTED_CANDIDATE_COUNT; ++i) {
        TEST_ASSERT_EQUAL_HEX16(OUTPUT_CANDIDATE_CAP_PWM,
                                s_expectedCandidateCaps[i]);
    }
#endif
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(-1));
}

static void test_frequency_group_rejection(void)
{
    static const uint32_t frequencies[5] = {50u, 60u, 70u, 80u, 90u};
    outputCandidateOutput_t outputs[5];
    char error[OUTPUT_CANDIDATE_ERROR_LEN] = "";

    memset(outputs, 0, sizeof(outputs));
    for (uint8_t i = 0; i < 5u; ++i) {
        outputs[i].pin = (int8_t)i;
        outputs[i].sourceS = i;
        outputs[i].hardwareChannel = i;
        outputs[i].frequencyHz = frequencies[i];
    }
    TEST_ASSERT_FALSE(outputCandidateValidateFrequency(outputs, 5u,
                                                       error,
                                                       sizeof(error)));
    TEST_ASSERT_NOT_NULL(strstr(error, "too many LEDC frequency groups"));
}

#if defined(CONFIG_TARGET_FC_C6_GY87)
static void test_gy87_default_claim_matrix(void)
{
    int32_t value = -1;
    portConfig_t cfg;
    char err[96] = "";
    outputCandidatePlan_t plan;

    TEST_ASSERT_TRUE(paramGet("vbat_adc_channel", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
    TEST_ASSERT_TRUE(paramGet("current_adc_channel", &value));
    TEST_ASSERT_EQUAL_INT32(2, value);
    TEST_ASSERT_TRUE(paramGet("feature_led_strip", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
    TEST_ASSERT_TRUE(paramGet("feature_status_led", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_SERIAL_RX, cfg.ports[0].function);
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_GNSS, cfg.ports[1].function);
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_MSP, cfg.ports[2].function);

    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelPlan()->activeCount);
    TEST_ASSERT_TRUE(outputModelCandidatePinFree(20));
    TEST_ASSERT_TRUE(outputModelCandidatePinFree(19));
    TEST_ASSERT_TRUE(outputModelCandidatePinFree(18));
    TEST_ASSERT_TRUE(outputModelCandidatePinFree(14));
    TEST_ASSERT_TRUE(outputModelCandidatePinFree(9));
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
    TEST_ASSERT_FALSE(outputModelCandidatePinFree(TARGET_STATUS_LED_GPIO));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(TARGET_STATUS_LED_GPIO));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(2));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(3));

    setMotorRules(1u);
    setServoRulesSequential(0u, 11u);
    TEST_ASSERT_FALSE(outputModelBootResolve());
    plan = *outputModelPlan();
    TEST_ASSERT_EQUAL_UINT8(EXPECTED_INITIAL_ACTIVE_WITH_DEFAULTS,
                            plan.activeCount);
    TEST_ASSERT_EQUAL_UINT8(1u, plan.motorAssigned);
    TEST_ASSERT_EQUAL_UINT8(4u, plan.servoAssigned);
    TEST_ASSERT_EQUAL_UINT8(7u, plan.unassignedServoCount);
    TEST_ASSERT_FALSE(plan.motorMissing);
    TEST_ASSERT_TRUE(plan.frequencyValid);
    TEST_ASSERT_NOT_NULL(strstr(plan.error, "servo"));
    for (uint8_t i = 0; i < EXPECTED_INITIAL_ACTIVE_WITH_DEFAULTS; ++i) {
        TEST_ASSERT_EQUAL_UINT8(i, plan.outputs[i].sourceS);
        TEST_ASSERT_EQUAL_INT8(s_expectedCandidatePins[i],
                               plan.outputs[i].pin);
    }
}

static void test_gy87_runtime_claim_toggle_matrix(void)
{
    char err[96] = "";

    freeAllRuntimeClaims();
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelPlan()->activeCount);
    for (uint8_t i = 0; i < EXPECTED_CANDIDATE_COUNT; ++i) {
        TEST_ASSERT_TRUE(outputModelCandidatePinFree(
            s_expectedCandidatePins[i]));
        TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_FREE,
                                outputModelCandidatePinClaim(
                                    s_expectedCandidatePins[i]));
    }
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(TARGET_STATUS_LED_GPIO));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(2));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(3));

    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 2, NULL));
    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 1, NULL));
    TEST_ASSERT_TRUE(portConfigApplyPort(1u, SERIAL_FUNCTION_GPS, NULL, err,
                                         sizeof(err)));
    TEST_ASSERT_TRUE(portConfigApplyPort(2u, SERIAL_FUNCTION_MSP, NULL, err,
                                         sizeof(err)));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelPlan()->activeCount);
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
    for (uint8_t i = 0; i < 5u; ++i) {
        TEST_ASSERT_TRUE(outputModelCandidatePinFree(
            s_expectedCandidatePins[i]));
    }
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(TARGET_STATUS_LED_GPIO));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(2));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(3));

    TEST_ASSERT_TRUE(paramSet("feature_status_led", 0, NULL));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_ADC,
                            outputModelCandidatePinClaim(0));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(TARGET_STATUS_LED_GPIO));
    TEST_ASSERT_FALSE(outputModelCandidatePinClaimedBy(
        TARGET_STATUS_LED_GPIO, OUTPUT_CANDIDATE_CLAIM_STATUS_LED));
    TEST_ASSERT_TRUE(paramSet("feature_status_led", 1, NULL));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(TARGET_STATUS_LED_GPIO));

    freeAllRuntimeClaims();
    TEST_ASSERT_TRUE(outputModelBootResolve());
    for (uint8_t i = 0; i < EXPECTED_CANDIDATE_COUNT; ++i) {
        TEST_ASSERT_TRUE(outputModelCandidatePinFree(
            s_expectedCandidatePins[i]));
    }
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(2));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(3));
}

static void test_gy87_twelve_active_capacity_and_frequency(void)
{
    const outputCandidatePlan_t *plan;

    freeAllRuntimeClaims();
    TEST_ASSERT_TRUE(outputModelBootResolve());
    for (uint8_t i = 0; i < EXPECTED_CANDIDATE_COUNT; ++i) {
        TEST_ASSERT_TRUE(outputModelCandidatePinFree(
            s_expectedCandidatePins[i]));
    }

    setMotorRules(1u);
    setServoRulesSequential(0u, 14u);
    TEST_ASSERT_FALSE(outputModelBootResolve());
    plan = outputModelPlan();
    TEST_ASSERT_NOT_NULL(plan);
    TEST_ASSERT_EQUAL_UINT8(12u, plan->activeCount);
    TEST_ASSERT_EQUAL_UINT8(1u, plan->motorAssigned);
    TEST_ASSERT_EQUAL_UINT8(14u, plan->servoRequested);
    TEST_ASSERT_EQUAL_UINT8(11u, plan->servoAssigned);
    TEST_ASSERT_EQUAL_UINT8(3u, plan->unassignedServoCount);
    TEST_ASSERT_FALSE(plan->motorMissing);
    TEST_ASSERT_TRUE(plan->frequencyValid);
    TEST_ASSERT_NOT_NULL(strstr(plan->error, "servo"));
    TEST_ASSERT_EQUAL_UINT8(12u, outputModelActiveCount());
    for (uint8_t i = 0; i < 12u; ++i) {
        TEST_ASSERT_EQUAL_UINT8(i, plan->outputs[i].sourceS);
        TEST_ASSERT_EQUAL_INT8(s_expectedCandidatePins[i],
                               plan->outputs[i].pin);
        TEST_ASSERT_EQUAL_UINT8(i, plan->outputs[i].hardwareChannel);
        if (i == 0u) {
            TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_DOMAIN_MOTOR,
                                    plan->outputs[i].domain);
            TEST_ASSERT_EQUAL_UINT32(400u, plan->outputs[i].frequencyHz);
        } else {
            TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_DOMAIN_SERVO,
                                    plan->outputs[i].domain);
            TEST_ASSERT_EQUAL_UINT32(50u, plan->outputs[i].frequencyHz);
        }
    }
    TEST_ASSERT_EQUAL_INT(400, pwmOutputResolveFrequency(0));
    TEST_ASSERT_EQUAL_INT(50, pwmOutputResolveFrequency(11));
    mockPwmReset();
    TEST_ASSERT_FALSE(rcOutputInit());
    TEST_ASSERT_EQUAL_UINT8(0u, rcOutputCount());
    for (uint8_t i = 0; i < 6u; ++i) {
        TEST_ASSERT_FALSE(mockPwmConfiguredLedc(i));
        TEST_ASSERT_FALSE(mockPwmConfiguredMcpwm(i));
    }
    TEST_ASSERT_EQUAL_INT(0, mockPwmPulseWrites());
    TEST_ASSERT_EQUAL_UINT8(12u, outputModelActiveCount());
}

static void test_gy87_exhausted_pool_reports_missing_motor(void)
{
    const outputCandidatePlan_t *plan;

    freeAllRuntimeClaims();
    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 1, NULL));
    setMotorRules(12u);
    TEST_ASSERT_FALSE(outputModelBootResolve());
    plan = outputModelPlan();
    TEST_ASSERT_NOT_NULL(plan);
    TEST_ASSERT_TRUE(plan->motorMissing);
    TEST_ASSERT_EQUAL_UINT8(12u, plan->motorRequested);
    TEST_ASSERT_EQUAL_UINT8(11u, plan->motorAssigned);
    TEST_ASSERT_EQUAL_UINT8(11u, plan->activeCount);
    TEST_ASSERT_NOT_NULL(strstr(plan->error, "motor"));
    mockPwmReset();
    TEST_ASSERT_FALSE(rcOutputInit());
    TEST_ASSERT_EQUAL_UINT8(0u, rcOutputCount());
    TEST_ASSERT_FALSE(mockPwmConfiguredLedc(0));
    TEST_ASSERT_FALSE(mockPwmConfiguredMcpwm(0));
    TEST_ASSERT_EQUAL_INT(0, mockPwmPulseWrites());
    TEST_ASSERT_EQUAL_UINT8(11u, outputModelActiveCount());
}

static void test_gy87_led_strip_claim_and_release(void)
{
    int32_t value = -1;

    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 0, NULL));
    freeAllRuntimeClaims();
    ledConfigInit();
    ledConfigSetStripPin(TARGET_LED_STRIP_GPIO);
    setLedLength(4u);
    setMotorRules(1u);
    setServoRulesSequential(0u, 7u);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_TRUE(outputModelCandidatePinFree(TARGET_LED_STRIP_GPIO));
    TEST_ASSERT_TRUE(outputModelCandidatePinInTable(TARGET_LED_STRIP_GPIO));
    TEST_ASSERT_TRUE(rcOutputInit());
    TEST_ASSERT_EQUAL_UINT8(8u, rcOutputCount());
    TEST_ASSERT_TRUE(mockPwmConfiguredMcpwm(1));
    TEST_ASSERT_EQUAL_INT(TARGET_LED_STRIP_GPIO, mockPwmMcpwmPin(1));

    outputConfigMarkBootFrozen();
    TEST_ASSERT_TRUE(ledConfigSetFeatureEnabled(true));
    TEST_ASSERT_TRUE(paramGet("feature_led_strip", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
    TEST_ASSERT_FALSE(ledConfigFeatureEnabled());
    TEST_ASSERT_FALSE(outputModelCandidatePinClaimedBy(
        TARGET_LED_STRIP_GPIO, OUTPUT_CANDIDATE_CLAIM_LED_STRIP));
    TEST_ASSERT_TRUE(outputModelCandidatePinActive(TARGET_LED_STRIP_GPIO));
    TEST_ASSERT_EQUAL_INT(0, mockWs2812InitCalls());
    TEST_ASSERT_EQUAL_INT(TARGET_LED_STRIP_GPIO, mockPwmMcpwmPin(1));

    outputConfigTestSetBootFrozen(false);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_TRUE(outputModelCandidatePinClaimedBy(
        TARGET_LED_STRIP_GPIO, OUTPUT_CANDIDATE_CLAIM_LED_STRIP));
    TEST_ASSERT_FALSE(outputModelCandidatePinActive(TARGET_LED_STRIP_GPIO));
    TEST_ASSERT_TRUE(rcOutputInit());
    TEST_ASSERT_TRUE(ledConfigApplyStrip());
    TEST_ASSERT_EQUAL_INT(1, mockWs2812InitCalls());
    TEST_ASSERT_EQUAL_INT(TARGET_LED_STRIP_GPIO, mockWs2812InitGpio());
    TEST_ASSERT_EQUAL_INT(5, mockPwmMcpwmPin(1));

    outputConfigMarkBootFrozen();
    TEST_ASSERT_TRUE(ledConfigSetFeatureEnabled(false));
    TEST_ASSERT_TRUE(paramGet("feature_led_strip", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
    TEST_ASSERT_TRUE(ledConfigFeatureEnabled());
    TEST_ASSERT_TRUE(outputModelCandidatePinClaimedBy(
        TARGET_LED_STRIP_GPIO, OUTPUT_CANDIDATE_CLAIM_LED_STRIP));
    TEST_ASSERT_EQUAL_INT(1, mockWs2812InitCalls());
    TEST_ASSERT_EQUAL_INT(0, mockWs2812DeinitCalls());
    TEST_ASSERT_EQUAL_INT(5, mockPwmMcpwmPin(1));

    outputConfigTestSetBootFrozen(false);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_TRUE(outputModelCandidatePinFree(TARGET_LED_STRIP_GPIO));
    TEST_ASSERT_TRUE(outputModelCandidatePinActive(TARGET_LED_STRIP_GPIO));
    TEST_ASSERT_TRUE(rcOutputInit());
    TEST_ASSERT_TRUE(ledConfigApplyStrip());
    TEST_ASSERT_EQUAL_INT(1, mockWs2812DeinitCalls());
    TEST_ASSERT_EQUAL_INT(TARGET_LED_STRIP_GPIO, mockPwmMcpwmPin(1));
}

static void test_gy87_status_led_static_exclusion_and_feature_guard(void)
{
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(TARGET_STATUS_LED_GPIO));
    setMotorRules(1u);
    setServoRulesSequential(0u, 2u);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_TRUE(rcOutputInit());

    TEST_ASSERT_TRUE(statusLedApplyCandidateFeature());
    TEST_ASSERT_EQUAL_INT(1, mockGpioLedInitCalls());
    TEST_ASSERT_EQUAL_INT(TARGET_STATUS_LED_GPIO, mockGpioLedInitPin());
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(TARGET_STATUS_LED_GPIO));
    TEST_ASSERT_FALSE(outputModelCandidatePinActive(TARGET_STATUS_LED_GPIO));
    TEST_ASSERT_FALSE(outputModelCandidatePinClaimedBy(
        TARGET_STATUS_LED_GPIO, OUTPUT_CANDIDATE_CLAIM_STATUS_LED));
    TEST_ASSERT_EQUAL_UINT8(3u, outputModelPlan()->activeCount);

    TEST_ASSERT_TRUE(statusLedSetFeatureEnabled(false));
    TEST_ASSERT_EQUAL_INT(1, mockGpioLedDeinitCalls());
    TEST_ASSERT_EQUAL_UINT8(3u, outputModelPlan()->activeCount);
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(TARGET_STATUS_LED_GPIO));

    TEST_ASSERT_TRUE(armOutputs());
    TEST_ASSERT_FALSE(statusLedSetFeatureEnabled(true));
    TEST_ASSERT_EQUAL_INT(1, mockGpioLedInitCalls());
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(TARGET_STATUS_LED_GPIO));
}
static void test_gy87_param_guard_frozen_dual_view_and_storage_bypass(void)
{
    static const struct {
        const char *name;
        int32_t baseline;
        int32_t value;
    } mappingParams[] = {
        { "feature_led_strip", 0, 1 },
        { "vbat_adc_channel", 0, 1 },
        { "current_adc_channel", 0, 2 },
        { "motor_pwm_protocol", 0, 2 },
        { "servo_pwm_rate", 50, 330 },
        { "servo_protocol", 0, 1 },
        { "motor_direction_inverted", 0, 1 },
    };
    outputBootSnapshot_t baseline;
    const char *reason = NULL;
    int32_t applied = 0;
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("motor_pwm_protocol", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("servo_pwm_rate", 50, NULL));
    TEST_ASSERT_TRUE(paramSet("servo_protocol", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("motor_direction_inverted", 0, NULL));
    freeAllRuntimeClaims();
    ledConfigInit();
    ledConfigSetStripPin(TARGET_LED_STRIP_GPIO);
    setMotorRules(1u);
    setServoRulesSequential(0u, 1u);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    baseline = *outputModelBootSnapshot();

    outputConfigMarkBootFrozen();
    paramSetRuntimeGuard(outputParamRuntimeGuard);
    TEST_ASSERT_TRUE(rcOutputInit());
    TEST_ASSERT_TRUE(armOutputs());

    for (size_t i = 0;
         i < sizeof(mappingParams) / sizeof(mappingParams[0]); ++i) {
        reason = NULL;
        TEST_ASSERT_FALSE(paramSetChecked(mappingParams[i].name,
                                          mappingParams[i].value,
                                          &applied, &reason));
        TEST_ASSERT_EQUAL_STRING(
            "Output mapping changes require disarmed configuration and reboot",
            reason);
        TEST_ASSERT_TRUE(paramGet(mappingParams[i].name, &value));
        TEST_ASSERT_EQUAL_INT32(mappingParams[i].baseline, value);
    }
    TEST_ASSERT_EQUAL_MEMORY(&baseline, outputModelBootSnapshot(),
                             sizeof(baseline));
    TEST_ASSERT_EQUAL_MEMORY(&baseline.bootPlan, outputModelPlan(),
                             sizeof(baseline.bootPlan));

    /* Storage restore bypasses the runtime guard even while armed. */
    for (size_t i = 0;
         i < sizeof(mappingParams) / sizeof(mappingParams[0]); ++i) {
        TEST_ASSERT_TRUE(paramSetFromStorage(mappingParams[i].name,
                                             mappingParams[i].value));
        TEST_ASSERT_TRUE(paramGet(mappingParams[i].name, &value));
        TEST_ASSERT_EQUAL_INT32(mappingParams[i].value, value);
        TEST_ASSERT_TRUE(paramSetFromStorage(mappingParams[i].name,
                                             mappingParams[i].baseline));
    }
    TEST_ASSERT_EQUAL_MEMORY(&baseline, outputModelBootSnapshot(),
                             sizeof(baseline));

    rcOutputForceDisarm();
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    for (size_t i = 0;
         i < sizeof(mappingParams) / sizeof(mappingParams[0]); ++i) {
        TEST_ASSERT_TRUE(paramSet(mappingParams[i].name,
                                  mappingParams[i].value, &applied));
        TEST_ASSERT_TRUE(paramGet(mappingParams[i].name, &value));
        TEST_ASSERT_EQUAL_INT32(mappingParams[i].value, value);
    }
    mixerConfigParamsStore();
    TEST_ASSERT_EQUAL_INT8(1,
                           mixerProfiles[0].mixer_config.motorDirectionInverted);
    TEST_ASSERT_EQUAL_MEMORY(&baseline, outputModelBootSnapshot(),
                             sizeof(baseline));
    TEST_ASSERT_EQUAL_MEMORY(&baseline.bootPlan, outputModelPlan(),
                             sizeof(baseline.bootPlan));

    /* Reboot rebuilds the active snapshot from the config view. */
    outputConfigTestSetBootFrozen(false);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_TRUE(outputModelBootSnapshot()->bootLedStripEnabled);
    TEST_ASSERT_EQUAL_UINT8(1u, outputModelBootSnapshot()->bootAdcVbatChannel);
    TEST_ASSERT_EQUAL_UINT8(2u, outputModelBootSnapshot()->bootAdcCurrentChannel);
    TEST_ASSERT_EQUAL_UINT8(2u, outputModelBootSnapshot()->bootMotorPwmProtocol);
    TEST_ASSERT_EQUAL_UINT32(330u, outputModelBootSnapshot()->bootServoPwmRateHz);
    TEST_ASSERT_EQUAL_UINT8(SERVO_PROTOCOL_SBUS,
                            outputModelBootSnapshot()->bootServoProtocol);
    TEST_ASSERT_TRUE(outputModelBootSnapshot()->bootMotorDirectionInverted);
    TEST_ASSERT_TRUE(outputModelCandidatePinClaimedBy(
        TARGET_LED_STRIP_GPIO, OUTPUT_CANDIDATE_CLAIM_LED_STRIP));
    paramSetRuntimeGuard(NULL);
    outputConfigTestSetBootFrozen(false);
}

static void test_gy87_adc_active_snapshot_freeze_and_reboot(void)
{
    int32_t value = 0;

    freeAllRuntimeClaims();
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 2, NULL));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(1u, adcActiveVbatChannel());
    TEST_ASSERT_EQUAL_UINT8(2u, adcActiveCurrentChannel());
    TEST_ASSERT_EQUAL_UINT8(1u, outputModelBootSnapshot()->bootAdcVbatChannel);
    TEST_ASSERT_EQUAL_UINT8(2u, outputModelBootSnapshot()->bootAdcCurrentChannel);
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_ADC,
                            outputModelCandidatePinClaim(0));
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_ADC,
                            outputModelCandidatePinClaim(1));

    outputConfigMarkBootFrozen();
    paramSetRuntimeGuard(outputParamRuntimeGuard);

    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 0, NULL));
    TEST_ASSERT_TRUE(paramGet("vbat_adc_channel", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
    TEST_ASSERT_EQUAL_UINT8(1u, adcActiveVbatChannel());
    TEST_ASSERT_EQUAL_UINT8(2u, adcActiveCurrentChannel());
    TEST_ASSERT_EQUAL_UINT8(1u, outputModelBootSnapshot()->bootAdcVbatChannel);
    TEST_ASSERT_EQUAL_UINT8(2u, outputModelBootSnapshot()->bootAdcCurrentChannel);
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_ADC,
                            outputModelCandidatePinClaim(0));
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_ADC,
                            outputModelCandidatePinClaim(1));

    outputConfigTestSetBootFrozen(false);
    paramSetRuntimeGuard(NULL);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(0u, adcActiveVbatChannel());
    TEST_ASSERT_EQUAL_UINT8(2u, adcActiveCurrentChannel());
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootAdcVbatChannel);
    TEST_ASSERT_EQUAL_UINT8(2u, outputModelBootSnapshot()->bootAdcCurrentChannel);
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_FREE,
                            outputModelCandidatePinClaim(0));
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_ADC,
                            outputModelCandidatePinClaim(1));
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

static void test_gy87_esc_meters_free_adc_pins_and_actual_config_resolves(void)
{
    static const int8_t expectedPins[8] = {20, 19, 18, 14, 9, 0, 1, 5};
    static const uint8_t expectedSourceS[8] = {0, 1, 2, 3, 4, 5, 6, 8};
    const outputCandidatePlan_t *plan;

    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", VOLTAGE_SENSOR_ESC, NULL));
    TEST_ASSERT_TRUE(paramSet("current_meter_type", CURRENT_SENSOR_ESC,
                              NULL));
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 2, NULL));
    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 1, NULL));
    configureActualBoardPorts();

    TEST_ASSERT_TRUE(outputModelBootResolve());
    plan = outputModelPlan();
    TEST_ASSERT_EQUAL_UINT8(0u, plan->activeCount);
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootAdcVbatChannel);
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootAdcCurrentChannel);
    TEST_ASSERT_EQUAL_UINT8(0u, adcActiveVbatChannel());
    TEST_ASSERT_EQUAL_UINT8(0u, adcActiveCurrentChannel());
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_FREE,
                            outputModelCandidatePinClaim(0));
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_FREE,
                            outputModelCandidatePinClaim(1));
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_LED_STRIP,
                            outputModelCandidatePinClaim(8));
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_UART_RX,
                            outputModelCandidatePinClaim(7));
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_UART_RX,
                            outputModelCandidatePinClaim(4));
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_FREE,
                            outputModelCandidatePinClaim(5));
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_FREE,
                            outputModelCandidatePinClaim(6));

    resetAdcMocks();
    TEST_ASSERT_TRUE(adcInit());
    TEST_ASSERT_EQUAL_INT(0, s_halAdcInitCalls);

    setMotorRules(1u);
    setServoRulesSequential(0u, 7u);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    plan = outputModelPlan();
    TEST_ASSERT_EQUAL_UINT8(8u, plan->activeCount);
    TEST_ASSERT_EQUAL_UINT8(1u, plan->motorAssigned);
    TEST_ASSERT_EQUAL_UINT8(7u, plan->servoRequested);
    TEST_ASSERT_EQUAL_UINT8(7u, plan->servoAssigned);
    TEST_ASSERT_EQUAL_UINT8(0u, plan->unassignedServoCount);
    TEST_ASSERT_FALSE(plan->motorMissing);
    TEST_ASSERT_TRUE(plan->frequencyValid);
    for (uint8_t i = 0u; i < 8u; ++i) {
        TEST_ASSERT_EQUAL_INT8(expectedPins[i], plan->outputs[i].pin);
        TEST_ASSERT_EQUAL_UINT8(expectedSourceS[i], plan->outputs[i].sourceS);
        TEST_ASSERT_EQUAL_UINT8(i, plan->outputs[i].hardwareChannel);
    }

    mockPwmReset();
    TEST_ASSERT_TRUE(rcOutputInit());
    TEST_ASSERT_EQUAL_UINT8(8u, rcOutputCount());
    for (uint8_t channel = 0u; channel < 6u; ++channel) {
        TEST_ASSERT_TRUE(mockPwmConfiguredLedc(channel));
        TEST_ASSERT_EQUAL_INT(expectedPins[channel],
                              mockPwmLedcPin(channel));
    }
    TEST_ASSERT_TRUE(mockPwmConfiguredMcpwm(0));
    TEST_ASSERT_EQUAL_INT(1, mockPwmMcpwmPin(0));
    TEST_ASSERT_TRUE(mockPwmConfiguredMcpwm(1));
    TEST_ASSERT_EQUAL_INT(5, mockPwmMcpwmPin(1));

    TEST_ASSERT_TRUE(armOutputs());
    TEST_ASSERT_EQUAL_HEX32(0u,
                            rcOutputArmingDisableFlags() &
                                ARMING_DISABLED_PWM_OUTPUT_ERROR);
}

static void test_gy87_adc_meter_feature_gating_matrix(void)
{
    setFakeAdcPinPlan();
    freeAllRuntimeClaims();
    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", VOLTAGE_SENSOR_ADC, NULL));
    TEST_ASSERT_TRUE(paramSet("current_meter_type", CURRENT_SENSOR_ADC, NULL));
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 2, NULL));

    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(1u, outputModelBootSnapshot()->bootAdcVbatChannel);
    TEST_ASSERT_EQUAL_UINT8(2u, outputModelBootSnapshot()->bootAdcCurrentChannel);
    TEST_ASSERT_EQUAL_UINT8(1u, adcActiveVbatChannel());
    TEST_ASSERT_EQUAL_UINT8(2u, adcActiveCurrentChannel());
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_ADC,
                            outputModelCandidatePinClaim(0));
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_ADC,
                            outputModelCandidatePinClaim(1));
    resetAdcCallCounts();
    TEST_ASSERT_TRUE(adcInit());
    TEST_ASSERT_EQUAL_INT(2, s_halAdcInitCalls);
    TEST_ASSERT_EQUAL_UINT8(1u, s_halAdcLastChannel);

    TEST_ASSERT_TRUE(paramSetU32Bits(
        "feature_mask", (uint32_t)(featureMask() & ~FEATURE_VBAT)));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootAdcVbatChannel);
    TEST_ASSERT_EQUAL_UINT8(2u, outputModelBootSnapshot()->bootAdcCurrentChannel);
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_FREE,
                            outputModelCandidatePinClaim(0));
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_ADC,
                            outputModelCandidatePinClaim(1));
    resetAdcCallCounts();
    TEST_ASSERT_TRUE(adcInit());
    TEST_ASSERT_EQUAL_INT(1, s_halAdcInitCalls);

    TEST_ASSERT_TRUE(paramSetU32Bits(
        "feature_mask", (uint32_t)(featureMask() & ~FEATURE_CURRENT_METER)));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootAdcVbatChannel);
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootAdcCurrentChannel);
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_FREE,
                            outputModelCandidatePinClaim(0));
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_FREE,
                            outputModelCandidatePinClaim(1));
    resetAdcCallCounts();
    TEST_ASSERT_TRUE(adcInit());
    TEST_ASSERT_EQUAL_INT(0, s_halAdcInitCalls);

    TEST_ASSERT_TRUE(paramSetU32Bits(
        "feature_mask", (uint32_t)(featureMask() | FEATURE_VBAT |
                                   FEATURE_CURRENT_METER)));
    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", VOLTAGE_SENSOR_ESC, NULL));
    TEST_ASSERT_TRUE(paramSet("current_meter_type", CURRENT_SENSOR_ADC, NULL));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootAdcVbatChannel);
    TEST_ASSERT_EQUAL_UINT8(2u, outputModelBootSnapshot()->bootAdcCurrentChannel);
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_FREE,
                            outputModelCandidatePinClaim(0));
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_ADC,
                            outputModelCandidatePinClaim(1));

    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", VOLTAGE_SENSOR_NONE, NULL));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootAdcVbatChannel);
    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", VOLTAGE_SENSOR_ADC, NULL));
    TEST_ASSERT_TRUE(paramSet("current_meter_type", CURRENT_SENSOR_NONE, NULL));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootAdcCurrentChannel);
    TEST_ASSERT_TRUE(paramSet("current_meter_type", CURRENT_SENSOR_ESC, NULL));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootAdcCurrentChannel);
    TEST_ASSERT_TRUE(paramSet("current_meter_type", CURRENT_SENSOR_HALL_ADC,
                              NULL));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(1u, outputModelBootSnapshot()->bootAdcVbatChannel);
    TEST_ASSERT_EQUAL_UINT8(2u, outputModelBootSnapshot()->bootAdcCurrentChannel);
    TEST_ASSERT_EQUAL_UINT8(2u, adcActiveCurrentChannel());
}

static void test_gy87_meter_type_param_guard_transitions(void)
{
    const char *reason = NULL;
    const char *expectedReason =
        "Output mapping changes require disarmed configuration and reboot";
    outputCandidatePlan_t planBefore;
    outputBootSnapshot_t snapshotBefore;
    int32_t applied = 0;
    int32_t value = 0;

    freeAllRuntimeClaims();
    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", VOLTAGE_SENSOR_ADC, NULL));
    TEST_ASSERT_TRUE(paramSet("current_meter_type", CURRENT_SENSOR_ADC, NULL));
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 2, NULL));
    setMotorRules(1u);
    setServoRulesSequential(0u, 1u);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    snapshotBefore = *outputModelBootSnapshot();
    planBefore = *outputModelPlan();
    outputConfigMarkBootFrozen();
    paramSetRuntimeGuard(outputParamRuntimeGuard);
    TEST_ASSERT_TRUE(rcOutputInit());
    TEST_ASSERT_TRUE(armOutputs());

    TEST_ASSERT_FALSE(paramSetChecked("vbat_meter_type", VOLTAGE_SENSOR_ESC,
                                      &applied, &reason));
    TEST_ASSERT_EQUAL_STRING(expectedReason, reason);
    TEST_ASSERT_TRUE(paramGet("vbat_meter_type", &value));
    TEST_ASSERT_EQUAL_INT32(VOLTAGE_SENSOR_ADC, value);

    TEST_ASSERT_FALSE(paramSetChecked("vbat_meter_type", VOLTAGE_SENSOR_NONE,
                                      &applied, &reason));
    TEST_ASSERT_EQUAL_STRING(expectedReason, reason);

    TEST_ASSERT_FALSE(paramSetChecked("current_meter_type", CURRENT_SENSOR_ESC,
                                      &applied, &reason));
    TEST_ASSERT_EQUAL_STRING(expectedReason, reason);
    TEST_ASSERT_FALSE(paramSetChecked("current_meter_type", CURRENT_SENSOR_NONE,
                                      &applied, &reason));
    TEST_ASSERT_EQUAL_STRING(expectedReason, reason);
    TEST_ASSERT_FALSE(paramSetChecked("current_meter_type",
                                      CURRENT_SENSOR_VIRTUAL, &applied,
                                      &reason));
    TEST_ASSERT_EQUAL_STRING(expectedReason, reason);

    TEST_ASSERT_TRUE(paramSetChecked("current_meter_type",
                                     CURRENT_SENSOR_HALL_ADC, &applied,
                                     &reason));
    TEST_ASSERT_EQUAL_INT32(CURRENT_SENSOR_HALL_ADC, applied);
    TEST_ASSERT_TRUE(paramSetChecked("current_meter_type", CURRENT_SENSOR_ADC,
                                     &applied, &reason));
    TEST_ASSERT_EQUAL_MEMORY(&snapshotBefore, outputModelBootSnapshot(),
                             sizeof(snapshotBefore));
    TEST_ASSERT_EQUAL_MEMORY(&planBefore, outputModelPlan(),
                             sizeof(planBefore));

    rcOutputForceDisarm();
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", VOLTAGE_SENSOR_ESC, &applied));
    TEST_ASSERT_EQUAL_INT32(VOLTAGE_SENSOR_ESC, applied);
    TEST_ASSERT_TRUE(paramGet("vbat_meter_type", &value));
    TEST_ASSERT_EQUAL_INT32(VOLTAGE_SENSOR_ESC, value);
    TEST_ASSERT_EQUAL_MEMORY(&snapshotBefore, outputModelBootSnapshot(),
                             sizeof(snapshotBefore));
    TEST_ASSERT_EQUAL_MEMORY(&planBefore, outputModelPlan(),
                             sizeof(planBefore));
    TEST_ASSERT_EQUAL_UINT8(1u, adcActiveVbatChannel());
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_ADC,
                            outputModelCandidatePinClaim(0));

    outputConfigTestSetBootFrozen(false);
    paramSetRuntimeGuard(NULL);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootAdcVbatChannel);
    TEST_ASSERT_EQUAL_UINT8(2u, outputModelBootSnapshot()->bootAdcCurrentChannel);
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_FREE,
                            outputModelCandidatePinClaim(0));
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_ADC,
                            outputModelCandidatePinClaim(1));

    outputConfigTestSetBootFrozen(false);
    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", VOLTAGE_SENSOR_ESC, NULL));
    TEST_ASSERT_TRUE(paramSet("current_meter_type", CURRENT_SENSOR_ESC, NULL));
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 2, NULL));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootAdcVbatChannel);
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootAdcCurrentChannel);
    outputConfigMarkBootFrozen();
    paramSetRuntimeGuard(outputParamRuntimeGuard);
    TEST_ASSERT_TRUE(rcOutputInit());
    TEST_ASSERT_TRUE(armOutputs());

    TEST_ASSERT_TRUE(paramSetChecked("vbat_adc_channel", 2, &applied, &reason));
    TEST_ASSERT_EQUAL_INT32(2, applied);
    TEST_ASSERT_TRUE(paramSetChecked("current_adc_channel", 1, &applied,
                                     &reason));
    TEST_ASSERT_EQUAL_INT32(1, applied);
    TEST_ASSERT_TRUE(paramSetChecked("vbat_meter_type", VOLTAGE_SENSOR_NONE,
                                     &applied, &reason));
    TEST_ASSERT_EQUAL_INT32(VOLTAGE_SENSOR_NONE, applied);
    TEST_ASSERT_FALSE(paramSetChecked("vbat_meter_type", VOLTAGE_SENSOR_ADC,
                                      &applied, &reason));
    TEST_ASSERT_EQUAL_STRING(expectedReason, reason);
    TEST_ASSERT_FALSE(paramSetChecked("current_meter_type",
                                      CURRENT_SENSOR_HALL_ADC, &applied,
                                      &reason));
    TEST_ASSERT_EQUAL_STRING(expectedReason, reason);

    paramSetRuntimeGuard(NULL);
    outputConfigTestSetBootFrozen(false);
}
#else
static void test_s3_runtime_declaration_toggle_matrix(void)
{
    char err[96] = "";

    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelPlan()->activeCount);
    for (uint8_t i = 0; i < EXPECTED_CANDIDATE_COUNT; ++i) {
        TEST_ASSERT_TRUE(outputModelCandidatePinFree(
            s_expectedCandidatePins[i]));
        TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_FREE,
                                outputModelCandidatePinClaim(
                                    s_expectedCandidatePins[i]));
    }

    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", VOLTAGE_SENSOR_ADC, NULL));
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 1, NULL));
    TEST_ASSERT_FALSE(outputModelBootResolve());
    TEST_ASSERT_NOT_NULL(strstr(outputModelPlan()->error, "no pin"));
    for (uint8_t i = 0; i < EXPECTED_CANDIDATE_COUNT; ++i) {
        TEST_ASSERT_TRUE(outputModelCandidatePinFree(
            s_expectedCandidatePins[i]));
    }
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("current_meter_type", CURRENT_SENSOR_ADC, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 2, NULL));
    TEST_ASSERT_FALSE(outputModelBootResolve());
    TEST_ASSERT_NOT_NULL(strstr(outputModelPlan()->error, "no pin"));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 0, NULL));
    TEST_ASSERT_TRUE(outputModelBootResolve());

    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", VOLTAGE_SENSOR_NONE, NULL));
    TEST_ASSERT_TRUE(paramSet("current_meter_type", CURRENT_SENSOR_ESC, NULL));
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 2, NULL));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootAdcVbatChannel);
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootAdcCurrentChannel);
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 0, NULL));

    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("feature_status_led", 1, NULL));
    TEST_ASSERT_TRUE(portConfigApplyPort(0u, SERIAL_FUNCTION_RX_SERIAL, NULL,
                                         err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigApplyPort(1u, SERIAL_FUNCTION_GPS, NULL, err,
                                         sizeof(err)));
    TEST_ASSERT_TRUE(portConfigApplyPort(2u, SERIAL_FUNCTION_MSP, NULL, err,
                                         sizeof(err)));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelPlan()->activeCount);
    for (uint8_t i = 0; i < EXPECTED_CANDIDATE_COUNT; ++i) {
        TEST_ASSERT_TRUE(outputModelCandidatePinFree(
            s_expectedCandidatePins[i]));
        TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_CLAIM_FREE,
                                outputModelCandidatePinClaim(
                                    s_expectedCandidatePins[i]));
    }
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(3));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(4));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(48));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(5));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(6));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(1));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(2));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(43));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(44));

    freeAllRuntimeClaims();
    TEST_ASSERT_TRUE(paramSet("feature_status_led", 0, NULL));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    for (uint8_t i = 0; i < EXPECTED_CANDIDATE_COUNT; ++i) {
        TEST_ASSERT_TRUE(outputModelCandidatePinFree(
            s_expectedCandidatePins[i]));
    }
}

static void test_s3_seven_candidate_capacity_and_frequency(void)
{
    int32_t value = -1;
    const outputCandidatePlan_t *plan;
    rcChannels_t channels;

    TEST_ASSERT_TRUE(paramGet("vbat_adc_channel", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
    TEST_ASSERT_TRUE(paramGet("current_adc_channel", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    for (uint8_t i = 0; i < EXPECTED_CANDIDATE_COUNT; ++i) {
        TEST_ASSERT_TRUE(outputModelCandidatePinFree(
            s_expectedCandidatePins[i]));
    }
    freeAllRuntimeClaims();
    TEST_ASSERT_TRUE(outputModelBootResolve());
    for (uint8_t i = 0; i < EXPECTED_CANDIDATE_COUNT; ++i) {
        TEST_ASSERT_TRUE(outputModelCandidatePinFree(
            s_expectedCandidatePins[i]));
    }

    setMotorRules(1u);
    setServoRulesSequential(0u, 8u);
    TEST_ASSERT_FALSE(outputModelBootResolve());
    plan = outputModelPlan();
    TEST_ASSERT_NOT_NULL(plan);
    TEST_ASSERT_EQUAL_UINT8(7u, plan->activeCount);
    TEST_ASSERT_EQUAL_UINT8(1u, plan->motorAssigned);
    TEST_ASSERT_EQUAL_UINT8(8u, plan->servoRequested);
    TEST_ASSERT_EQUAL_UINT8(6u, plan->servoAssigned);
    TEST_ASSERT_EQUAL_UINT8(2u, plan->unassignedServoCount);
    TEST_ASSERT_FALSE(plan->motorMissing);
    TEST_ASSERT_TRUE(plan->frequencyValid);
    TEST_ASSERT_NOT_NULL(strstr(plan->error, "servo"));
    for (uint8_t i = 0; i < 7u; ++i) {
        TEST_ASSERT_EQUAL_UINT8(i, plan->outputs[i].sourceS);
        TEST_ASSERT_EQUAL_INT8(s_expectedCandidatePins[i],
                               plan->outputs[i].pin);
        if (i == 0u) {
            TEST_ASSERT_EQUAL_UINT32(400u, plan->outputs[i].frequencyHz);
        } else {
            TEST_ASSERT_EQUAL_UINT32(50u, plan->outputs[i].frequencyHz);
        }
    }
    TEST_ASSERT_EQUAL_INT(400, pwmOutputResolveFrequency(0));
    TEST_ASSERT_EQUAL_INT(50, pwmOutputResolveFrequency(6));
    mockPwmReset();
    TEST_ASSERT_FALSE(rcOutputInit());
    TEST_ASSERT_EQUAL_UINT8(0u, rcOutputCount());
    for (uint8_t i = 0; i < 6u; ++i) {
        TEST_ASSERT_FALSE(mockPwmConfiguredLedc(i));
    }
    TEST_ASSERT_FALSE(mockPwmConfiguredMcpwm(0));
    TEST_ASSERT_EQUAL_INT(0, mockPwmPulseWrites());
    TEST_ASSERT_EQUAL_UINT8(7u, outputModelActiveCount());
    makeChannels(&channels, 2000u, 1000u);
    s_rx = channels;
    rcOutputProcess(&s_rx, NULL, OUTPUT_MODE_MANUAL, 10000u);
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_HEX32(
        ARMING_DISABLED_PWM_OUTPUT_ERROR | ARMING_DISABLED_ARM_SWITCH,
        rcOutputArmingDisableFlags());
    TEST_ASSERT_EQUAL_INT(0, mockPwmPulseWrites());
}

static void test_s3_led_strip_non_candidate_no_candidate_rollback(void)
{
    int32_t value = -1;
    outputCandidatePlan_t before;

    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(TARGET_LED_STRIP_GPIO));
    freeAllRuntimeClaims();
    ledConfigInit();
    ledConfigSetStripPin(TARGET_LED_STRIP_GPIO);
    setLedLength(4u);
    setMotorRules(1u);
    setServoRulesSequential(0u, 6u);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    outputConfigMarkBootFrozen();
    before = *outputModelPlan();
    TEST_ASSERT_EQUAL_UINT8(7u, before.activeCount);
    TEST_ASSERT_FALSE(outputModelCandidatePinClaimedBy(
        TARGET_LED_STRIP_GPIO, OUTPUT_CANDIDATE_CLAIM_LED_STRIP));

    TEST_ASSERT_TRUE(ledConfigSetFeatureEnabled(true));
    TEST_ASSERT_EQUAL_INT(1, mockWs2812InitCalls());
    TEST_ASSERT_EQUAL_INT(TARGET_LED_STRIP_GPIO, mockWs2812InitGpio());
    TEST_ASSERT_TRUE(paramGet("feature_led_strip", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
    TEST_ASSERT_EQUAL_MEMORY(&before, outputModelPlan(), sizeof(before));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(TARGET_LED_STRIP_GPIO));
    TEST_ASSERT_FALSE(outputModelCandidatePinClaimedBy(
        TARGET_LED_STRIP_GPIO, OUTPUT_CANDIDATE_CLAIM_LED_STRIP));

    TEST_ASSERT_TRUE(ledConfigSetFeatureEnabled(false));
    TEST_ASSERT_EQUAL_INT(1, mockWs2812DeinitCalls());
    TEST_ASSERT_TRUE(paramGet("feature_led_strip", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
    TEST_ASSERT_EQUAL_MEMORY(&before, outputModelPlan(), sizeof(before));
    outputConfigTestSetBootFrozen(false);
}

static void test_s3_no_status_led_feature_is_safe(void)
{
    TEST_ASSERT_TRUE(statusLedApplyCandidateFeature());
    TEST_ASSERT_EQUAL_INT(0, mockGpioLedInitCalls());
    TEST_ASSERT_EQUAL_INT(0, mockGpioLedDeinitCalls());
}
#endif

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_candidate_table_exact_caps_and_static_exclusions);
    RUN_TEST(test_frequency_group_rejection);
#if defined(CONFIG_TARGET_FC_C6_GY87)
    RUN_TEST(test_gy87_default_claim_matrix);
    RUN_TEST(test_gy87_runtime_claim_toggle_matrix);
    RUN_TEST(test_gy87_twelve_active_capacity_and_frequency);
    RUN_TEST(test_gy87_exhausted_pool_reports_missing_motor);
    RUN_TEST(test_gy87_led_strip_claim_and_release);
    RUN_TEST(test_gy87_status_led_static_exclusion_and_feature_guard);
    RUN_TEST(test_gy87_param_guard_frozen_dual_view_and_storage_bypass);
    RUN_TEST(test_gy87_adc_active_snapshot_freeze_and_reboot);
    RUN_TEST(test_gy87_esc_meters_free_adc_pins_and_actual_config_resolves);
    RUN_TEST(test_gy87_adc_meter_feature_gating_matrix);
    RUN_TEST(test_gy87_meter_type_param_guard_transitions);
#else
    RUN_TEST(test_s3_runtime_declaration_toggle_matrix);
    RUN_TEST(test_s3_seven_candidate_capacity_and_frequency);
    RUN_TEST(test_s3_led_strip_non_candidate_no_candidate_rollback);
    RUN_TEST(test_s3_no_status_led_feature_is_safe);
#endif
    return UNITY_END();
}
