/*
 * Host tests for the H6 status LED state -> GRB mapping.
 *
 * The WS2812 HAL is mocked by test/spec/mocks/mock_ws2812.c so this binary
 * links only main/led/status_led.c; the ESP-IDF RMT backend is not part of it.
 */

#include "unity.h"

#include "hal_ws2812.h"
#include "mock_ws2812.h"
#include "status_led.h"

#include <stdbool.h>
#include <stdint.h>

void setUp(void)
{
    mockWs2812Reset();
}

void tearDown(void)
{
}

static void initWithDefaults(void)
{
    TEST_ASSERT_TRUE(statusLedInit());
    statusLedSetBrightness(255);
    statusLedSetEnabled(true);
    statusLedSetState(STATUS_LED_BOOT);
}

static void assertGrb(uint8_t r, uint8_t g, uint8_t b)
{
    uint8_t grb[3];

    mockWs2812LastGrb(grb);
    TEST_ASSERT_EQUAL_UINT8(r, grb[0]);
    TEST_ASSERT_EQUAL_UINT8(g, grb[1]);
    TEST_ASSERT_EQUAL_UINT8(b, grb[2]);
}

void test_init_passes_status_led_gpio_to_hal(void)
{
    TEST_ASSERT_TRUE(statusLedInit());
    TEST_ASSERT_EQUAL_INT(1, mockWs2812InitCalls());
    TEST_ASSERT_EQUAL_UINT8(STATUS_LED_GPIO, mockWs2812InitGpio());
    TEST_ASSERT_EQUAL_INT(0, mockWs2812WriteCalls());
}

void test_init_failure_disables_writes(void)
{
    mockWs2812SetInitResult(false);

    TEST_ASSERT_FALSE(statusLedInit());
    TEST_ASSERT_EQUAL_INT(1, mockWs2812InitCalls());

    statusLedSetState(STATUS_LED_ARMED);
    statusLedSetBrightness(255);
    statusLedSetEnabled(true);
    statusLedUpdate();

    TEST_ASSERT_EQUAL_INT(0, mockWs2812WriteCalls());
}

void test_state_colour_table(void)
{
    static const uint8_t expected[STATUS_LED_STATE_COUNT][3] = {
        [STATUS_LED_BOOT] = {0, 0, 255},
        [STATUS_LED_DISARMED] = {0, 255, 0},
        [STATUS_LED_ARMED] = {255, 0, 0},
        [STATUS_LED_FAILSAFE] = {255, 255, 0},
        [STATUS_LED_CALIBRATING] = {0, 255, 255},
        [STATUS_LED_NO_FIX] = {255, 0, 255},
        [STATUS_LED_ERROR] = {255, 255, 255},
    };

    initWithDefaults();

    for (int state = 0; state < STATUS_LED_STATE_COUNT; state++) {
        statusLedSetState((statusLedState_t)state);
        statusLedUpdate();
        assertGrb(expected[state][0], expected[state][1],
                  expected[state][2]);
    }

    TEST_ASSERT_EQUAL_INT(STATUS_LED_STATE_COUNT, mockWs2812WriteCalls());
}

void test_brightness_scales_rgb(void)
{
    initWithDefaults();
    statusLedSetState(STATUS_LED_ERROR);

    statusLedSetBrightness(255);
    statusLedUpdate();
    assertGrb(255, 255, 255);

    statusLedSetBrightness(128);
    statusLedUpdate();
    assertGrb(128, 128, 128);

    statusLedSetBrightness(0);
    statusLedUpdate();
    assertGrb(0, 0, 0);

    TEST_ASSERT_EQUAL_INT(3, mockWs2812WriteCalls());
}

void test_brightness_255_saturates_without_overflow(void)
{
    initWithDefaults();
    statusLedSetState(STATUS_LED_ERROR);
    statusLedSetBrightness(255);
    statusLedUpdate();

    assertGrb(255, 255, 255);
}

void test_disabled_forces_led_off(void)
{
    initWithDefaults();
    statusLedSetState(STATUS_LED_ARMED);

    statusLedUpdate();
    assertGrb(255, 0, 0);

    statusLedSetEnabled(false);
    statusLedUpdate();
    assertGrb(0, 0, 0);

    TEST_ASSERT_EQUAL_INT(2, mockWs2812WriteCalls());
}

void test_unchanged_colour_is_not_rewritten(void)
{
    initWithDefaults();
    statusLedSetState(STATUS_LED_ARMED);

    statusLedUpdate();
    statusLedUpdate();
    statusLedSetState(STATUS_LED_ARMED);
    statusLedUpdate();
    statusLedSetBrightness(255);
    statusLedSetEnabled(true);
    statusLedUpdate();

    TEST_ASSERT_EQUAL_INT(1, mockWs2812WriteCalls());
}

void test_changed_state_and_brightness_rewrite(void)
{
    initWithDefaults();
    statusLedSetState(STATUS_LED_DISARMED);
    statusLedUpdate();
    assertGrb(0, 255, 0);

    statusLedSetState(STATUS_LED_ARMED);
    statusLedUpdate();
    assertGrb(255, 0, 0);

    statusLedSetBrightness(128);
    statusLedUpdate();
    assertGrb(128, 0, 0);

    TEST_ASSERT_EQUAL_INT(3, mockWs2812WriteCalls());
}

void test_invalid_state_is_ignored(void)
{
    initWithDefaults();
    statusLedSetState(STATUS_LED_ARMED);
    statusLedUpdate();
    assertGrb(255, 0, 0);

    statusLedSetState((statusLedState_t)STATUS_LED_STATE_COUNT);
    statusLedUpdate();
    assertGrb(255, 0, 0);

    statusLedSetState((statusLedState_t)255);
    statusLedUpdate();
    assertGrb(255, 0, 0);

    TEST_ASSERT_EQUAL_INT(1, mockWs2812WriteCalls());
}

void test_update_before_init_is_noop(void)
{
    statusLedSetState(STATUS_LED_ARMED);
    statusLedUpdate();

    TEST_ASSERT_EQUAL_INT(0, mockWs2812WriteCalls());
}

void test_failed_write_is_retried(void)
{
    initWithDefaults();
    statusLedSetState(STATUS_LED_ARMED);

    mockWs2812SetWriteResult(false);
    statusLedUpdate();
    TEST_ASSERT_EQUAL_INT(1, mockWs2812WriteCalls());

    mockWs2812SetWriteResult(true);
    statusLedUpdate();
    TEST_ASSERT_EQUAL_INT(2, mockWs2812WriteCalls());
    assertGrb(255, 0, 0);

    statusLedUpdate();
    TEST_ASSERT_EQUAL_INT(2, mockWs2812WriteCalls());
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_init_passes_status_led_gpio_to_hal);
    RUN_TEST(test_init_failure_disables_writes);
    RUN_TEST(test_state_colour_table);
    RUN_TEST(test_brightness_scales_rgb);
    RUN_TEST(test_brightness_255_saturates_without_overflow);
    RUN_TEST(test_disabled_forces_led_off);
    RUN_TEST(test_unchanged_colour_is_not_rewritten);
    RUN_TEST(test_changed_state_and_brightness_rewrite);
    RUN_TEST(test_invalid_state_is_ignored);
    RUN_TEST(test_update_before_init_is_noop);
    RUN_TEST(test_failed_write_is_retried);
    return UNITY_END();
}
