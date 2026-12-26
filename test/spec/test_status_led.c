/*
 * Host tests for the discrete status LED: GPIO plumbing, enable/brightness
 * threshold and the seven time patterns with an injected millisecond clock.
 *
 * The GPIO HAL is mocked by test/spec/mocks/mock_gpio_led.c so this binary
 * links only main/led/status_led.c; no ESP-IDF driver is part of it.
 */

#include "unity.h"

#include "config/output_config_guard.h"
#include "config/param.h"
#include "mock_gpio_led.h"
#include "status_led.h"
#include "target_config.h"

#include <stdbool.h>
#include <stdint.h>

#define TEST_LED_PIN 15

void setUp(void)
{
    mockGpioLedReset();
    TEST_ASSERT_TRUE(paramInit());
}

void tearDown(void)
{
}

static void initWithDefaults(void)
{
    TEST_ASSERT_TRUE(statusLedInit(TEST_LED_PIN));
    statusLedSetBrightness(255);
    statusLedSetEnabled(true);
    statusLedSetState(STATUS_LED_ARMED);
}

static void tickAt(uint32_t ms)
{
    statusLedTick(ms);
}

void test_init_passes_status_led_gpio_to_hal(void)
{
    TEST_ASSERT_TRUE(statusLedInit(TEST_LED_PIN));
    TEST_ASSERT_EQUAL_INT(1, mockGpioLedInitCalls());
    TEST_ASSERT_EQUAL_INT(TEST_LED_PIN, mockGpioLedInitPin());
    TEST_ASSERT_EQUAL_INT(0, mockGpioLedWriteCalls());
}

void test_init_without_pin_disables(void)
{
    TEST_ASSERT_FALSE(statusLedInit(-1));
    TEST_ASSERT_EQUAL_INT(0, mockGpioLedWriteCalls());

    statusLedSetState(STATUS_LED_ARMED);
    statusLedSetBrightness(255);
    statusLedSetEnabled(true);
    tickAt(0);
    tickAt(100);
    tickAt(1000);

    TEST_ASSERT_EQUAL_INT(0, mockGpioLedWriteCalls());
    TEST_ASSERT_EQUAL_INT(1, mockGpioLedInitCalls());
}

void test_init_failure_disables_writes(void)
{
    mockGpioLedSetInitResult(false);

    TEST_ASSERT_FALSE(statusLedInit(TEST_LED_PIN));
    TEST_ASSERT_EQUAL_INT(1, mockGpioLedInitCalls());

    statusLedSetState(STATUS_LED_ARMED);
    tickAt(0);

    TEST_ASSERT_EQUAL_INT(0, mockGpioLedWriteCalls());
}

void test_brightness_is_boolean_threshold(void)
{
    initWithDefaults();

    statusLedSetBrightness(0);
    tickAt(0);
    TEST_ASSERT_FALSE(mockGpioLedLevel());

    statusLedSetBrightness(1);
    tickAt(100);
    TEST_ASSERT_TRUE(mockGpioLedLevel());

    statusLedSetBrightness(255);
    tickAt(200);
    TEST_ASSERT_TRUE(mockGpioLedLevel());

    TEST_ASSERT_EQUAL_INT(2, mockGpioLedWriteCalls());
}

void test_disabled_forces_led_off(void)
{
    initWithDefaults();

    tickAt(0);
    TEST_ASSERT_TRUE(mockGpioLedLevel());

    statusLedSetEnabled(false);
    tickAt(100);
    TEST_ASSERT_FALSE(mockGpioLedLevel());

    tickAt(200);
    TEST_ASSERT_FALSE(mockGpioLedLevel());

    TEST_ASSERT_EQUAL_INT(2, mockGpioLedWriteCalls());
}

void test_unchanged_tick_does_not_rewrite(void)
{
    initWithDefaults();

    tickAt(0);
    tickAt(100);
    tickAt(150);
    statusLedSetState(STATUS_LED_ARMED);
    statusLedSetBrightness(255);
    statusLedSetEnabled(true);
    tickAt(200);

    TEST_ASSERT_EQUAL_INT(1, mockGpioLedWriteCalls());
}

void test_changed_state_rewrites(void)
{
    initWithDefaults();

    statusLedSetState(STATUS_LED_DISARMED);
    tickAt(0);
    TEST_ASSERT_FALSE(mockGpioLedLevel());

    statusLedSetState(STATUS_LED_ARMED);
    tickAt(100);
    TEST_ASSERT_TRUE(mockGpioLedLevel());

    TEST_ASSERT_EQUAL_INT(2, mockGpioLedWriteCalls());
}

void test_invalid_state_is_ignored(void)
{
    initWithDefaults();

    tickAt(0);
    TEST_ASSERT_TRUE(mockGpioLedLevel());

    statusLedSetState((statusLedState_t)STATUS_LED_STATE_COUNT);
    tickAt(100);
    statusLedSetState((statusLedState_t)255);
    tickAt(200);

    TEST_ASSERT_TRUE(mockGpioLedLevel());
    TEST_ASSERT_EQUAL_INT(1, mockGpioLedWriteCalls());
}

void test_tick_before_init_is_noop(void)
{
    statusLedSetState(STATUS_LED_ARMED);
    tickAt(0);

    TEST_ASSERT_EQUAL_INT(0, mockGpioLedInitCalls());
    TEST_ASSERT_EQUAL_INT(0, mockGpioLedWriteCalls());
}

void test_failed_init_is_retried(void)
{
    mockGpioLedSetInitResult(false);
    TEST_ASSERT_FALSE(statusLedInit(TEST_LED_PIN));
    TEST_ASSERT_EQUAL_INT(1, mockGpioLedInitCalls());

    tickAt(0);
    TEST_ASSERT_EQUAL_INT(2, mockGpioLedInitCalls());
    TEST_ASSERT_EQUAL_INT(0, mockGpioLedWriteCalls());

    statusLedSetState(STATUS_LED_ARMED);
    mockGpioLedSetInitResult(true);
    tickAt(100);

    TEST_ASSERT_EQUAL_INT(3, mockGpioLedInitCalls());
    TEST_ASSERT_EQUAL_INT(1, mockGpioLedWriteCalls());
    TEST_ASSERT_TRUE(mockGpioLedLevel());
}

void test_pattern_boot_200ms_then_off(void)
{
    TEST_ASSERT_TRUE(statusLedInit(TEST_LED_PIN));
    statusLedSetState(STATUS_LED_BOOT);

    tickAt(0);
    TEST_ASSERT_TRUE(mockGpioLedLevel());

    tickAt(100);
    TEST_ASSERT_TRUE(mockGpioLedLevel());

    tickAt(200);
    TEST_ASSERT_FALSE(mockGpioLedLevel());

    tickAt(5000);
    TEST_ASSERT_FALSE(mockGpioLedLevel());
    TEST_ASSERT_EQUAL_INT(2, mockGpioLedWriteCalls());
}

void test_pattern_disarmed_is_off(void)
{
    TEST_ASSERT_TRUE(statusLedInit(TEST_LED_PIN));
    statusLedSetState(STATUS_LED_DISARMED);

    tickAt(0);
    tickAt(100);
    tickAt(5000);

    TEST_ASSERT_FALSE(mockGpioLedLevel());
    TEST_ASSERT_EQUAL_INT(1, mockGpioLedWriteCalls());
}

void test_pattern_armed_is_steady_on(void)
{
    TEST_ASSERT_TRUE(statusLedInit(TEST_LED_PIN));
    statusLedSetState(STATUS_LED_ARMED);

    tickAt(0);
    tickAt(1000);
    tickAt(9000);

    TEST_ASSERT_TRUE(mockGpioLedLevel());
    TEST_ASSERT_EQUAL_INT(1, mockGpioLedWriteCalls());
}

void test_pattern_failsafe_100ms_blink(void)
{
    TEST_ASSERT_TRUE(statusLedInit(TEST_LED_PIN));
    statusLedSetState(STATUS_LED_FAILSAFE);

    tickAt(0);
    TEST_ASSERT_TRUE(mockGpioLedLevel());
    tickAt(100);
    TEST_ASSERT_FALSE(mockGpioLedLevel());
    tickAt(200);
    TEST_ASSERT_TRUE(mockGpioLedLevel());
    tickAt(300);
    TEST_ASSERT_FALSE(mockGpioLedLevel());
}

void test_pattern_calibrating_500ms_blink(void)
{
    TEST_ASSERT_TRUE(statusLedInit(TEST_LED_PIN));
    statusLedSetState(STATUS_LED_CALIBRATING);

    tickAt(0);
    TEST_ASSERT_TRUE(mockGpioLedLevel());
    tickAt(499);
    TEST_ASSERT_TRUE(mockGpioLedLevel());
    tickAt(500);
    TEST_ASSERT_FALSE(mockGpioLedLevel());
    tickAt(999);
    TEST_ASSERT_FALSE(mockGpioLedLevel());
    tickAt(1000);
    TEST_ASSERT_TRUE(mockGpioLedLevel());
}

void test_pattern_no_fix_two_pulses(void)
{
    TEST_ASSERT_TRUE(statusLedInit(TEST_LED_PIN));
    statusLedSetState(STATUS_LED_NO_FIX);

    tickAt(0);
    TEST_ASSERT_TRUE(mockGpioLedLevel());
    tickAt(100);
    TEST_ASSERT_FALSE(mockGpioLedLevel());
    tickAt(599);
    TEST_ASSERT_FALSE(mockGpioLedLevel());
    tickAt(600);
    TEST_ASSERT_TRUE(mockGpioLedLevel());
    tickAt(700);
    TEST_ASSERT_FALSE(mockGpioLedLevel());
    tickAt(1199);
    TEST_ASSERT_FALSE(mockGpioLedLevel());
    tickAt(1200);
    TEST_ASSERT_TRUE(mockGpioLedLevel());
}

void test_pattern_error_three_pulses(void)
{
    TEST_ASSERT_TRUE(statusLedInit(TEST_LED_PIN));
    statusLedSetState(STATUS_LED_ERROR);

    tickAt(0);
    TEST_ASSERT_TRUE(mockGpioLedLevel());
    tickAt(100);
    TEST_ASSERT_FALSE(mockGpioLedLevel());
    tickAt(600);
    TEST_ASSERT_TRUE(mockGpioLedLevel());
    tickAt(700);
    TEST_ASSERT_FALSE(mockGpioLedLevel());
    tickAt(1200);
    TEST_ASSERT_TRUE(mockGpioLedLevel());
    tickAt(1300);
    TEST_ASSERT_FALSE(mockGpioLedLevel());
    tickAt(1799);
    TEST_ASSERT_FALSE(mockGpioLedLevel());
    tickAt(1800);
    TEST_ASSERT_TRUE(mockGpioLedLevel());
}

void test_pattern_restarts_on_state_change(void)
{
    TEST_ASSERT_TRUE(statusLedInit(TEST_LED_PIN));

    statusLedSetState(STATUS_LED_CALIBRATING);
    tickAt(0);
    TEST_ASSERT_TRUE(mockGpioLedLevel());
    tickAt(900);
    TEST_ASSERT_FALSE(mockGpioLedLevel());

    statusLedSetState(STATUS_LED_FAILSAFE);
    tickAt(1000);
    TEST_ASSERT_TRUE(mockGpioLedLevel());
    tickAt(1100);
    TEST_ASSERT_FALSE(mockGpioLedLevel());
}

void test_candidate_feature_enable_disable_unarmed(void)
{
#if TARGET_OUTPUT_MODEL_CANDIDATE_S && defined(TARGET_STATUS_LED_GPIO)
    int deinitCalls;

    statusLedDeinit();
    deinitCalls = mockGpioLedDeinitCalls();
    statusLedSetEnabled(true);
    statusLedSetBrightness(255);
    outputConfigMarkBootFrozen();

    TEST_ASSERT_TRUE(statusLedApplyCandidateFeature());
    TEST_ASSERT_EQUAL_INT(1, mockGpioLedInitCalls());
    TEST_ASSERT_EQUAL_INT(TARGET_STATUS_LED_GPIO, mockGpioLedInitPin());

    TEST_ASSERT_TRUE(statusLedSetFeatureEnabled(false));
    TEST_ASSERT_EQUAL_INT(deinitCalls + 1, mockGpioLedDeinitCalls());

    TEST_ASSERT_TRUE(statusLedSetFeatureEnabled(true));
    TEST_ASSERT_EQUAL_INT(2, mockGpioLedInitCalls());
    TEST_ASSERT_EQUAL_INT(TARGET_STATUS_LED_GPIO, mockGpioLedInitPin());
    outputConfigTestSetBootFrozen(false);
#else
    TEST_IGNORE_MESSAGE("target has no candidate status LED");
#endif
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_init_passes_status_led_gpio_to_hal);
    RUN_TEST(test_init_without_pin_disables);
    RUN_TEST(test_init_failure_disables_writes);
    RUN_TEST(test_brightness_is_boolean_threshold);
    RUN_TEST(test_disabled_forces_led_off);
    RUN_TEST(test_unchanged_tick_does_not_rewrite);
    RUN_TEST(test_changed_state_rewrites);
    RUN_TEST(test_invalid_state_is_ignored);
    RUN_TEST(test_tick_before_init_is_noop);
    RUN_TEST(test_failed_init_is_retried);
    RUN_TEST(test_pattern_boot_200ms_then_off);
    RUN_TEST(test_pattern_disarmed_is_off);
    RUN_TEST(test_pattern_armed_is_steady_on);
    RUN_TEST(test_pattern_failsafe_100ms_blink);
    RUN_TEST(test_pattern_calibrating_500ms_blink);
    RUN_TEST(test_pattern_no_fix_two_pulses);
    RUN_TEST(test_pattern_error_three_pulses);
    RUN_TEST(test_pattern_restarts_on_state_change);
    RUN_TEST(test_candidate_feature_enable_disable_unarmed);
    return UNITY_END();
}
