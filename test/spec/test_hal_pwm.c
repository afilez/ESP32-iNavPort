#include "unity.h"

#include "hal_pwm.h"
#include "mocks/mock_pwm.h"
#include "pwm/pwm_output.h"

#include <stddef.h>
#include <stdint.h>

#define DUTY_AT_50HZ(us) \
    ((uint32_t)(((uint64_t)(us) * 16384ULL) / 20000ULL))

/* Production formula: duty = pulseUs * 16384 / (1000000 / frequencyHz). */
#define DUTY_AT(freq, us) \
    ((uint32_t)(((uint64_t)(us) * 16384ULL) / (1000000ULL / (freq))))

static hal_pwm_output_t s_outputs[9];

static hal_pwm_config_t makeConfig(void)
{
    static const int8_t pins[9] = {0, 1, 2, 3, 5, 14, 18, 19, 20};
    hal_pwm_config_t config;

    for (uint8_t i = 0; i < 9; i++) {
        s_outputs[i].pin = pins[i];
        s_outputs[i].frequencyHz = 50;
    }
    config.channels = 9;
    config.minPulseUs = 1000;
    config.maxPulseUs = 2000;
    config.outputs = s_outputs;
    return config;
}

void setUp(void)
{
    halPwmDeinit();
    mockPwmReset();
}

void tearDown(void)
{
}

void test_init_rejects_invalid_config(void)
{
    hal_pwm_config_t config;

    TEST_ASSERT_FALSE(halPwmInit(NULL));

    config = makeConfig();
    config.outputs = NULL;
    TEST_ASSERT_FALSE(halPwmInit(&config));

    config = makeConfig();
    config.channels = 0;
    TEST_ASSERT_FALSE(halPwmInit(&config));

    config = makeConfig();
    config.channels = HAL_PWM_MAX_CHANNELS + 1;
    TEST_ASSERT_FALSE(halPwmInit(&config));

    config = makeConfig();
    s_outputs[0].frequencyHz = 0;
    TEST_ASSERT_FALSE(halPwmInit(&config));

    config = makeConfig();
    s_outputs[0].frequencyHz = 501;
    TEST_ASSERT_FALSE(halPwmInit(&config));

    config = makeConfig();
    s_outputs[0].frequencyHz = 1000;
    TEST_ASSERT_FALSE(halPwmInit(&config));

    config = makeConfig();
    config.minPulseUs = 2001;
    TEST_ASSERT_FALSE(halPwmInit(&config));

    config = makeConfig();
    config.maxPulseUs = 20001;
    TEST_ASSERT_FALSE(halPwmInit(&config));

    TEST_ASSERT_FALSE(mockPwmConfiguredLedc(0));
    TEST_ASSERT_FALSE(mockPwmConfiguredMcpwm(0));
}

void test_init_binds_six_ledc_and_three_mcpwm_pins(void)
{
    static const int8_t pins[9] = {0, 1, 2, 3, 5, 14, 18, 19, 20};
    hal_pwm_config_t config = makeConfig();

    TEST_ASSERT_TRUE(halPwmInit(&config));

    for (uint8_t channel = 0; channel < 6; channel++) {
        TEST_ASSERT_TRUE(mockPwmConfiguredLedc(channel));
        TEST_ASSERT_EQUAL_INT(pins[channel], mockPwmLedcPin(channel));
        TEST_ASSERT_EQUAL_UINT32(0, mockPwmLedcDuty(channel));
    }
    for (uint8_t index = 0; index < 3; index++) {
        TEST_ASSERT_TRUE(mockPwmConfiguredMcpwm(index));
        TEST_ASSERT_EQUAL_INT(pins[6 + index], mockPwmMcpwmPin(index));
        TEST_ASSERT_EQUAL_UINT32(1000, mockPwmMcpwmCompare(index));
        TEST_ASSERT_TRUE(mockPwmMcpwmRunning(index));
    }
}

void test_set_clamps_pulse_to_config_range(void)
{
    hal_pwm_config_t config = makeConfig();

    TEST_ASSERT_TRUE(halPwmInit(&config));

    halPwmSetPulseUs(0, 0);
    TEST_ASSERT_EQUAL_UINT32(DUTY_AT_50HZ(1000), mockPwmLedcDuty(0));
    halPwmSetPulseUs(0, 3000);
    TEST_ASSERT_EQUAL_UINT32(DUTY_AT_50HZ(2000), mockPwmLedcDuty(0));
    halPwmSetPulseUs(0, 1500);
    TEST_ASSERT_EQUAL_UINT32(DUTY_AT_50HZ(1500), mockPwmLedcDuty(0));

    halPwmSetPulseUs(6, 0);
    TEST_ASSERT_EQUAL_UINT32(1000, mockPwmMcpwmCompare(0));
    halPwmSetPulseUs(6, 3000);
    TEST_ASSERT_EQUAL_UINT32(2000, mockPwmMcpwmCompare(0));
    halPwmSetPulseUs(6, 1750);
    TEST_ASSERT_EQUAL_UINT32(1750, mockPwmMcpwmCompare(0));
}

void test_set_ignores_channel_outside_config(void)
{
    hal_pwm_config_t config = makeConfig();

    TEST_ASSERT_TRUE(halPwmInit(&config));
    halPwmSetPulseUs(0, 1500);

    halPwmSetPulseUs(9, 2000);
    halPwmSetPulseUs(255, 2000);
    TEST_ASSERT_EQUAL_UINT32(DUTY_AT_50HZ(1500), mockPwmLedcDuty(0));
    TEST_ASSERT_EQUAL_UINT32(1000, mockPwmMcpwmCompare(0));
}

void test_set_ignores_channel_without_pin(void)
{
    static const int8_t pins[9] = {0, 1, 2, 3, -1, 14, 18, 19, 20};
    hal_pwm_output_t outputs[9];
    hal_pwm_config_t config;

    for (uint8_t i = 0; i < 9; i++) {
        outputs[i].pin = pins[i];
        outputs[i].frequencyHz = 50;
    }
    config.channels = 9;
    config.minPulseUs = 1000;
    config.maxPulseUs = 2000;
    config.outputs = outputs;

    TEST_ASSERT_TRUE(halPwmInit(&config));
    TEST_ASSERT_FALSE(mockPwmConfiguredLedc(4));

    halPwmSetPulseUs(4, 2000);
    TEST_ASSERT_EQUAL_UINT32(0, mockPwmLedcDuty(4));
    TEST_ASSERT_EQUAL_UINT32(1000, mockPwmMcpwmCompare(0));
}

void test_set_before_init_is_noop(void)
{
    halPwmSetPulseUs(0, 1500);
    halPwmSetPulseUs(8, 1500);

    TEST_ASSERT_FALSE(mockPwmConfiguredLedc(0));
    TEST_ASSERT_FALSE(mockPwmConfiguredMcpwm(2));
}

void test_init_fails_when_ledc_timer_fails(void)
{
    hal_pwm_config_t config = makeConfig();

    mockPwmFailLedcTimer();
    TEST_ASSERT_FALSE(halPwmInit(&config));

    halPwmSetPulseUs(0, 1500);
    TEST_ASSERT_FALSE(mockPwmConfiguredLedc(0));
    TEST_ASSERT_FALSE(mockPwmConfiguredMcpwm(0));
}

void test_init_fails_when_mcpwm_timer_fails(void)
{
    static const int8_t pins[9] = {0, 1, 2, 3, 5, 14, 18, 19, 20};
    hal_pwm_config_t config = makeConfig();

    mockPwmFailMcpwm();
    TEST_ASSERT_FALSE(halPwmInit(&config));

    TEST_ASSERT_EQUAL_INT(6, mockPwmLedcStops());
    TEST_ASSERT_TRUE(mockPwmGpioResets() >= 9);
    for (uint8_t i = 0; i < 9; i++) {
        TEST_ASSERT_TRUE(mockPwmGpioResetSeen(pins[i]));
    }
    for (uint8_t channel = 0; channel < 6; channel++) {
        TEST_ASSERT_FALSE(mockPwmConfiguredLedc(channel));
    }
    for (uint8_t index = 0; index < 3; index++) {
        TEST_ASSERT_FALSE(mockPwmConfiguredMcpwm(index));
    }
}

void test_deinit_stops_ledc_and_resets_pins(void)
{
    static const int8_t pins[9] = {0, 1, 2, 3, 5, 14, 18, 19, 20};
    hal_pwm_config_t config = makeConfig();

    TEST_ASSERT_TRUE(halPwmInit(&config));
    int resetsBefore = mockPwmGpioResets();
    halPwmDeinit();

    TEST_ASSERT_EQUAL_INT(6, mockPwmLedcStops());
    TEST_ASSERT_EQUAL_INT(9, mockPwmGpioResets() - resetsBefore);
    for (uint8_t channel = 0; channel < 6; channel++) {
        TEST_ASSERT_FALSE(mockPwmConfiguredLedc(channel));
    }
    for (uint8_t index = 0; index < 3; index++) {
        TEST_ASSERT_FALSE(mockPwmConfiguredMcpwm(index));
        TEST_ASSERT_FALSE(mockPwmMcpwmRunning(index));
    }
    for (uint8_t channel = 0; channel < 9; channel++) {
        TEST_ASSERT_TRUE(mockPwmGpioResetSeen(pins[channel]));
    }

    halPwmSetPulseUs(0, 1500);
    TEST_ASSERT_EQUAL_UINT32(0, mockPwmLedcDuty(0));
}

void test_pwm_output_applies_safe_value_to_nine_channels(void)
{
    TEST_ASSERT_TRUE(pwmOutputInit());

    for (uint8_t channel = 0; channel < 6; channel++) {
        TEST_ASSERT_EQUAL_UINT32(DUTY_AT_50HZ(1000), mockPwmLedcDuty(channel));
    }
    for (uint8_t index = 0; index < 3; index++) {
        TEST_ASSERT_EQUAL_UINT32(1000, mockPwmMcpwmCompare(index));
    }

    pwmOutputSetAllUs(2000);
    for (uint8_t channel = 0; channel < 6; channel++) {
        TEST_ASSERT_EQUAL_UINT32(DUTY_AT_50HZ(2000), mockPwmLedcDuty(channel));
    }
    for (uint8_t index = 0; index < 3; index++) {
        TEST_ASSERT_EQUAL_UINT32(2000, mockPwmMcpwmCompare(index));
    }

    pwmOutputSetChannelUs(2, 1500);
    TEST_ASSERT_EQUAL_UINT32(DUTY_AT_50HZ(1500), mockPwmLedcDuty(2));
    pwmOutputSetChannelUs(8, 1500);
    TEST_ASSERT_EQUAL_UINT32(1500, mockPwmMcpwmCompare(2));

    pwmOutputDeinit();
    TEST_ASSERT_EQUAL_INT(6, mockPwmLedcStops());
}

void test_pwm_output_default_range_is_1000_2000(void)
{
    uint16_t minUs = 0;
    uint16_t maxUs = 0;

    pwmOutputGetRange(&minUs, &maxUs);
    TEST_ASSERT_EQUAL_UINT16(1000, minUs);
    TEST_ASSERT_EQUAL_UINT16(2000, maxUs);

    pwmOutputGetRange(NULL, NULL);
    TEST_ASSERT_TRUE(pwmOutputInit());
    TEST_ASSERT_EQUAL_UINT32(DUTY_AT_50HZ(1000), mockPwmLedcDuty(0));
}

void test_pwm_output_set_range_rejects_invalid_and_keeps_previous(void)
{
    uint16_t minUs = 0;
    uint16_t maxUs = 0;

    TEST_ASSERT_TRUE(pwmOutputInit());
    TEST_ASSERT_TRUE(pwmOutputSetRange(1200, 1800));

    TEST_ASSERT_FALSE(pwmOutputSetRange(499, 1800));
    TEST_ASSERT_FALSE(pwmOutputSetRange(1200, 2501));
    TEST_ASSERT_FALSE(pwmOutputSetRange(1500, 1500));
    TEST_ASSERT_FALSE(pwmOutputSetRange(1800, 1200));
    TEST_ASSERT_FALSE(pwmOutputSetRange(0, 2000));
    TEST_ASSERT_FALSE(pwmOutputSetRange(1000, 0));
    TEST_ASSERT_FALSE(pwmOutputSetRange(0, 0));

    pwmOutputGetRange(&minUs, &maxUs);
    TEST_ASSERT_EQUAL_UINT16(1200, minUs);
    TEST_ASSERT_EQUAL_UINT16(1800, maxUs);

    TEST_ASSERT_TRUE(pwmOutputSetRange(1000, 2000));
}

void test_pwm_output_set_range_500_2500_clamps_low_and_high(void)
{
    TEST_ASSERT_TRUE(pwmOutputSetRange(500, 2500));
    TEST_ASSERT_TRUE(pwmOutputInit());

    pwmOutputSetChannelUs(0, 400);
    TEST_ASSERT_EQUAL_UINT32(DUTY_AT_50HZ(500), mockPwmLedcDuty(0));
    pwmOutputSetChannelUs(0, 2600);
    TEST_ASSERT_EQUAL_UINT32(DUTY_AT_50HZ(2500), mockPwmLedcDuty(0));

    pwmOutputSetChannelUs(6, 400);
    TEST_ASSERT_EQUAL_UINT32(500, mockPwmMcpwmCompare(0));
    pwmOutputSetChannelUs(6, 2600);
    TEST_ASSERT_EQUAL_UINT32(2500, mockPwmMcpwmCompare(0));

    TEST_ASSERT_TRUE(pwmOutputSetRange(1200, 1800));
    pwmOutputSetChannelUs(0, 2600);
    TEST_ASSERT_EQUAL_UINT32(DUTY_AT_50HZ(1800), mockPwmLedcDuty(0));

    TEST_ASSERT_TRUE(pwmOutputSetRange(1000, 2000));
}

void test_pwm_output_50hz_frame_accepts_2500(void)
{
    TEST_ASSERT_TRUE(pwmOutputSetRange(500, 2500));
    TEST_ASSERT_TRUE(pwmOutputInit());

    pwmOutputSetChannelUs(0, 2500);
    TEST_ASSERT_EQUAL_UINT32(DUTY_AT_50HZ(2500), mockPwmLedcDuty(0));
    pwmOutputSetChannelUs(6, 2500);
    TEST_ASSERT_EQUAL_UINT32(2500, mockPwmMcpwmCompare(0));

    TEST_ASSERT_TRUE(pwmOutputSetRange(1000, 2000));
}

void test_duty_mapping_follows_configured_frequency(void)
{
    static const uint16_t pulsesUs[3] = {1000, 1500, 2000};

    hal_pwm_config_t config50 = makeConfig();
    TEST_ASSERT_TRUE(halPwmInit(&config50));
    for (uint8_t i = 0; i < 3; i++) {
        halPwmSetPulseUs(0, pulsesUs[i]);
        TEST_ASSERT_EQUAL_UINT32(DUTY_AT(50, pulsesUs[i]), mockPwmLedcDuty(0));
    }

    halPwmDeinit();

    hal_pwm_config_t config400 = makeConfig();
    for (uint8_t i = 0; i < 9; i++) {
        s_outputs[i].frequencyHz = 400;
    }
    TEST_ASSERT_TRUE(halPwmInit(&config400));
    for (uint8_t i = 0; i < 3; i++) {
        halPwmSetPulseUs(0, pulsesUs[i]);
        TEST_ASSERT_EQUAL_UINT32(DUTY_AT(400, pulsesUs[i]), mockPwmLedcDuty(0));
    }
}

static hal_pwm_config_t makeGroupConfig(const int8_t *pins,
                                        const uint16_t *frequencies,
                                        uint8_t channels, uint16_t minUs,
                                        uint16_t maxUs)
{
    static hal_pwm_output_t outputs[HAL_PWM_MAX_CHANNELS];
    hal_pwm_config_t config;

    for (uint8_t i = 0; i < channels; i++) {
        outputs[i].pin = pins[i];
        outputs[i].frequencyHz = frequencies[i];
    }
    config.channels = channels;
    config.minPulseUs = minUs;
    config.maxPulseUs = maxUs;
    config.outputs = outputs;
    return config;
}

void test_ledc_grouping_uses_one_timer_per_distinct_frequency(void)
{
    static const int8_t pins[6] = {0, 1, 2, 3, 5, 14};
    static const uint16_t frequencies[6] = {50, 50, 50, 50, 400, 400};
    hal_pwm_config_t config = makeGroupConfig(pins, frequencies, 6, 1000, 2000);
    int timer50;
    int timer400;
    uint8_t resolution;

    TEST_ASSERT_TRUE(halPwmInit(&config));

    timer50 = mockPwmLedcTimerIndex(0);
    timer400 = mockPwmLedcTimerIndex(4);
    TEST_ASSERT_TRUE(timer50 >= 0 && timer50 < MOCK_PWM_LEDC_TIMERS);
    TEST_ASSERT_TRUE(timer400 >= 0 && timer400 < MOCK_PWM_LEDC_TIMERS);
    TEST_ASSERT_TRUE(timer50 != timer400);
    TEST_ASSERT_EQUAL_INT(timer50, mockPwmLedcTimerIndex(1));
    TEST_ASSERT_EQUAL_INT(timer50, mockPwmLedcTimerIndex(2));
    TEST_ASSERT_EQUAL_INT(timer50, mockPwmLedcTimerIndex(3));
    TEST_ASSERT_EQUAL_INT(timer400, mockPwmLedcTimerIndex(5));

    TEST_ASSERT_TRUE(mockPwmLedcTimerConfigured((uint8_t)timer50));
    TEST_ASSERT_TRUE(mockPwmLedcTimerConfigured((uint8_t)timer400));
    TEST_ASSERT_EQUAL_UINT32(50, mockPwmLedcFrequency((uint8_t)timer50));
    TEST_ASSERT_EQUAL_UINT32(400, mockPwmLedcFrequency((uint8_t)timer400));

    resolution = mockPwmLedcResolution((uint8_t)timer50);
    TEST_ASSERT_TRUE(resolution >= 1 && resolution <= 14);
    TEST_ASSERT_TRUE(((uint64_t)50 << resolution) <= 80000000ULL);
    if (resolution < 14) {
        TEST_ASSERT_TRUE(((uint64_t)50 << (resolution + 1)) > 80000000ULL);
    }
    resolution = mockPwmLedcResolution((uint8_t)timer400);
    TEST_ASSERT_TRUE(resolution >= 1 && resolution <= 14);
    TEST_ASSERT_TRUE(((uint64_t)400 << resolution) <= 80000000ULL);

    halPwmSetPulseUs(0, 1500);
    halPwmSetPulseUs(3, 1500);
    halPwmSetPulseUs(4, 1500);
    halPwmSetPulseUs(5, 1500);
    TEST_ASSERT_EQUAL_UINT32(DUTY_AT(50, 1500), mockPwmLedcDuty(0));
    TEST_ASSERT_EQUAL_UINT32(DUTY_AT(50, 1500), mockPwmLedcDuty(3));
    TEST_ASSERT_EQUAL_UINT32(DUTY_AT(400, 1500), mockPwmLedcDuty(4));
    TEST_ASSERT_EQUAL_UINT32(DUTY_AT(400, 1500), mockPwmLedcDuty(5));
}

void test_ledc_grouping_rejects_a_fifth_frequency(void)
{
    static const int8_t pins[6] = {0, 1, 2, 3, 5, 14};
    static const uint16_t frequencies[6] = {50, 100, 200, 250, 400, 500};
    hal_pwm_config_t config = makeGroupConfig(pins, frequencies, 6, 400, 500);

    TEST_ASSERT_FALSE(halPwmInit(&config));
    for (uint8_t channel = 0; channel < 6; channel++) {
        TEST_ASSERT_FALSE(mockPwmConfiguredLedc(channel));
    }
}

void test_mcpwm_grouping_shares_operator_period_within_fixed_mapping(void)
{
    static const int8_t pins[12] = {0, 1, 2, 3, 5, 14, 18, 19, 20, 21, 22, 23};
    static const uint16_t frequencies[12] = {50, 50, 50, 50, 50, 50,
                                             50, 200, 400, 50, 200, 400};
    hal_pwm_config_t config = makeGroupConfig(pins, frequencies, 12, 1000, 2000);

    TEST_ASSERT_TRUE(halPwmInit(&config));

    TEST_ASSERT_EQUAL_INT(21, mockPwmMcpwmPin(3));
    TEST_ASSERT_EQUAL_INT(22, mockPwmMcpwmPin(4));
    TEST_ASSERT_EQUAL_INT(23, mockPwmMcpwmPin(5));

    TEST_ASSERT_TRUE(mockPwmMcpwmTimerIndex(0) >= 0);
    TEST_ASSERT_EQUAL_INT(mockPwmMcpwmTimerIndex(0),
                          mockPwmMcpwmTimerIndex(3));
    TEST_ASSERT_EQUAL_INT(mockPwmMcpwmTimerIndex(1),
                          mockPwmMcpwmTimerIndex(4));
    TEST_ASSERT_EQUAL_INT(mockPwmMcpwmTimerIndex(2),
                          mockPwmMcpwmTimerIndex(5));
    TEST_ASSERT_TRUE(mockPwmMcpwmTimerIndex(0) != mockPwmMcpwmTimerIndex(1));
    TEST_ASSERT_TRUE(mockPwmMcpwmTimerIndex(0) != mockPwmMcpwmTimerIndex(2));
    TEST_ASSERT_TRUE(mockPwmMcpwmTimerIndex(1) != mockPwmMcpwmTimerIndex(2));

    TEST_ASSERT_EQUAL_UINT32(20000, mockPwmMcpwmPeriodTicks(0));
    TEST_ASSERT_EQUAL_UINT32(20000, mockPwmMcpwmPeriodTicks(3));
    TEST_ASSERT_EQUAL_UINT32(5000, mockPwmMcpwmPeriodTicks(1));
    TEST_ASSERT_EQUAL_UINT32(5000, mockPwmMcpwmPeriodTicks(4));
    TEST_ASSERT_EQUAL_UINT32(2500, mockPwmMcpwmPeriodTicks(2));
    TEST_ASSERT_EQUAL_UINT32(2500, mockPwmMcpwmPeriodTicks(5));

    halPwmSetPulseUs(9, 1500);
    TEST_ASSERT_EQUAL_UINT32(1500, mockPwmMcpwmCompare(3));
    TEST_ASSERT_EQUAL_UINT32(1000, mockPwmMcpwmCompare(0));
    halPwmSetPulseUs(11, 1500);
    TEST_ASSERT_EQUAL_UINT32(1500, mockPwmMcpwmCompare(5));
}

void test_mcpwm_grouping_rejects_conflicting_operator_frequency(void)
{
    static const int8_t pins[12] = {0, 1, 2, 3, 5, 14, 18, 19, 20, 21, 22, 23};
    static const uint16_t frequencies[12] = {50, 50, 50, 50, 50, 50,
                                             50, 50, 50, 400, 50, 50};
    hal_pwm_config_t config = makeGroupConfig(pins, frequencies, 12, 1000, 2000);

    TEST_ASSERT_FALSE(halPwmInit(&config));
    for (uint8_t channel = 0; channel < 6; channel++) {
        TEST_ASSERT_FALSE(mockPwmConfiguredLedc(channel));
    }
    for (uint8_t index = 0; index < 6; index++) {
        TEST_ASSERT_FALSE(mockPwmConfiguredMcpwm(index));
    }
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_pwm_output_default_range_is_1000_2000);
    RUN_TEST(test_init_rejects_invalid_config);
    RUN_TEST(test_init_binds_six_ledc_and_three_mcpwm_pins);
    RUN_TEST(test_set_clamps_pulse_to_config_range);
    RUN_TEST(test_set_ignores_channel_outside_config);
    RUN_TEST(test_set_ignores_channel_without_pin);
    RUN_TEST(test_set_before_init_is_noop);
    RUN_TEST(test_init_fails_when_ledc_timer_fails);
    RUN_TEST(test_init_fails_when_mcpwm_timer_fails);
    RUN_TEST(test_deinit_stops_ledc_and_resets_pins);
    RUN_TEST(test_pwm_output_applies_safe_value_to_nine_channels);
    RUN_TEST(test_pwm_output_set_range_rejects_invalid_and_keeps_previous);
    RUN_TEST(test_pwm_output_set_range_500_2500_clamps_low_and_high);
    RUN_TEST(test_pwm_output_50hz_frame_accepts_2500);
    RUN_TEST(test_duty_mapping_follows_configured_frequency);
    RUN_TEST(test_ledc_grouping_uses_one_timer_per_distinct_frequency);
    RUN_TEST(test_ledc_grouping_rejects_a_fifth_frequency);
    RUN_TEST(test_mcpwm_grouping_shares_operator_period_within_fixed_mapping);
    RUN_TEST(test_mcpwm_grouping_rejects_conflicting_operator_frequency);
    return UNITY_END();
}
