/*
 * Host tests for the WS2812 strip driver.
 *
 * test/spec/mocks/mock_ws2812.c replaces the ESP-IDF HAL so the frame
 * payload, pixel count and reset contract can be observed without hardware.
 */

#include "unity.h"

#include "config/param.h"
#include "led_config.h"
#include "led_effect.h"
#include "led_strip.h"
#include "mock_ws2812.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

/* Frame-capture mock API implemented in mocks/mock_ws2812.c. The shared mock
 * header is outside this task's claim list, so the prototypes live here. */
void mockWs2812SetFrameResult(bool result);
int mockWs2812FrameCalls(void);
uint16_t mockWs2812FrameCount(void);
bool mockWs2812FramePixel(uint16_t index, uint8_t grb[3]);
bool mockWs2812LastFrameReset(void);


bool paramGet(const char *name, int32_t *out)
{
    if (strcmp(name, "feature_led_strip") == 0) {
        *out = 1;
        return true;
    }
    if (strcmp(name, "ledstrip_length") == 0) {
        *out = 4;
        return true;
    }
    if (strcmp(name, "ledstrip_visual_beeper") == 0) {
        *out = 0;
        return true;
    }
    return false;
}

bool paramSet(const char *name, int32_t in, int32_t *applied)
{
    (void)name;
    if (applied != NULL) {
        *applied = in;
    }
    return true;
}

void setUp(void)
{
    mockWs2812Reset();
}

void tearDown(void)
{
}

static void assertPixel(uint16_t index, uint8_t g, uint8_t r, uint8_t b)
{
    uint8_t grb[3];

    TEST_ASSERT_TRUE(mockWs2812FramePixel(index, grb));
    TEST_ASSERT_EQUAL_UINT8(g, grb[0]);
    TEST_ASSERT_EQUAL_UINT8(r, grb[1]);
    TEST_ASSERT_EQUAL_UINT8(b, grb[2]);
}

void test_default_length_is_one_and_write_needs_init(void)
{
    TEST_ASSERT_EQUAL_UINT16(1, ledStripLength());
    TEST_ASSERT_FALSE(ledStripWrite());
    TEST_ASSERT_EQUAL_INT(0, mockWs2812FrameCalls());
}

void test_init_forwards_gpio_and_length(void)
{
    TEST_ASSERT_TRUE(ledStripInit(8, 8));

    TEST_ASSERT_EQUAL_UINT16(8, ledStripLength());
    TEST_ASSERT_EQUAL_INT(1, mockWs2812InitCalls());
    TEST_ASSERT_EQUAL_UINT8(8, mockWs2812InitGpio());
    TEST_ASSERT_EQUAL_INT(0, mockWs2812FrameCalls());
}

void test_init_rejects_length_zero_and_above_max(void)
{
    uint16_t before = ledStripLength();

    TEST_ASSERT_FALSE(ledStripInit(8, 0));
    TEST_ASSERT_FALSE(ledStripInit(8, LED_STRIP_MAX_PIXELS + 1));

    TEST_ASSERT_EQUAL_UINT16(before, ledStripLength());
    TEST_ASSERT_EQUAL_INT(0, mockWs2812InitCalls());
}

void test_init_hal_failure_disables_write(void)
{
    mockWs2812SetInitResult(false);

    TEST_ASSERT_FALSE(ledStripInit(8, 8));
    ledStripSetAll(1, 2, 3);
    TEST_ASSERT_FALSE(ledStripWrite());
    TEST_ASSERT_EQUAL_INT(0, mockWs2812FrameCalls());
}

void test_one_pixel_frame_gbr_order_and_reset(void)
{
    TEST_ASSERT_TRUE(ledStripInit(8, 1));
    TEST_ASSERT_TRUE(ledStripSetPixel(0, 10, 20, 30));

    TEST_ASSERT_TRUE(ledStripWrite());
    TEST_ASSERT_EQUAL_INT(1, mockWs2812FrameCalls());
    TEST_ASSERT_EQUAL_UINT16(1, mockWs2812FrameCount());
    assertPixel(0, 20, 10, 30);
    TEST_ASSERT_TRUE(mockWs2812LastFrameReset());
}

void test_eight_pixel_frame_keeps_input_order(void)
{
    TEST_ASSERT_TRUE(ledStripInit(8, 8));

    for (uint16_t i = 0; i < 8; i++) {
        uint8_t r = (uint8_t)i;
        uint8_t g = (uint8_t)(100u + i);
        uint8_t b = (uint8_t)(200u + i);

        TEST_ASSERT_TRUE(ledStripSetPixel(i, r, g, b));
    }

    TEST_ASSERT_TRUE(ledStripWrite());
    TEST_ASSERT_EQUAL_INT(1, mockWs2812FrameCalls());
    TEST_ASSERT_EQUAL_UINT16(8, mockWs2812FrameCount());

    for (uint16_t i = 0; i < 8; i++) {
        assertPixel(i, (uint8_t)(100u + i), (uint8_t)i,
                    (uint8_t)(200u + i));
    }
    TEST_ASSERT_TRUE(mockWs2812LastFrameReset());
}

void test_128_pixel_frame_single_transfer(void)
{
    TEST_ASSERT_TRUE(ledStripInit(8, LED_STRIP_MAX_PIXELS));
    ledStripSetAll(1, 2, 3);

    TEST_ASSERT_TRUE(ledStripWrite());
    TEST_ASSERT_EQUAL_INT(1, mockWs2812FrameCalls());
    TEST_ASSERT_EQUAL_UINT16(LED_STRIP_MAX_PIXELS, mockWs2812FrameCount());
    assertPixel(0, 2, 1, 3);
    assertPixel(LED_STRIP_MAX_PIXELS - 1u, 2, 1, 3);
    TEST_ASSERT_TRUE(mockWs2812LastFrameReset());
}

void test_set_all_covers_active_length_only(void)
{
    TEST_ASSERT_TRUE(ledStripInit(8, 4));
    ledStripSetAll(7, 8, 9);

    TEST_ASSERT_FALSE(ledStripSetPixel(4, 1, 1, 1));
    TEST_ASSERT_FALSE(ledStripSetPixel(5, 1, 1, 1));

    TEST_ASSERT_TRUE(ledStripWrite());
    TEST_ASSERT_EQUAL_UINT16(4, mockWs2812FrameCount());
    for (uint16_t i = 0; i < 4; i++) {
        assertPixel(i, 8, 7, 9);
    }
}

void test_pixel_index_bounds(void)
{
    TEST_ASSERT_TRUE(ledStripInit(8, 3));

    TEST_ASSERT_TRUE(ledStripSetPixel(2, 1, 2, 3));
    TEST_ASSERT_FALSE(ledStripSetPixel(3, 1, 2, 3));
    TEST_ASSERT_FALSE(ledStripSetPixel(65535, 1, 2, 3));
}

void test_write_failure_is_reported(void)
{
    TEST_ASSERT_TRUE(ledStripInit(8, 2));
    ledStripSetAll(4, 5, 6);
    mockWs2812SetFrameResult(false);

    TEST_ASSERT_FALSE(ledStripWrite());
    TEST_ASSERT_EQUAL_INT(1, mockWs2812FrameCalls());
    TEST_ASSERT_FALSE(mockWs2812LastFrameReset());
}

void test_reinit_updates_active_length(void)
{
    TEST_ASSERT_TRUE(ledStripInit(8, 4));
    ledStripSetAll(1, 1, 1);
    TEST_ASSERT_TRUE(ledStripWrite());
    TEST_ASSERT_EQUAL_UINT16(4, mockWs2812FrameCount());

    TEST_ASSERT_TRUE(ledStripInit(8, 2));
    TEST_ASSERT_TRUE(ledStripWrite());
    TEST_ASSERT_EQUAL_UINT16(2, mockWs2812FrameCount());
    TEST_ASSERT_EQUAL_INT(2, mockWs2812FrameCalls());
}

void test_invalid_reinit_keeps_previous_length(void)
{
    TEST_ASSERT_TRUE(ledStripInit(8, 4));

    TEST_ASSERT_FALSE(ledStripInit(8, 0));
    TEST_ASSERT_FALSE(ledStripInit(8, LED_STRIP_MAX_PIXELS + 1));

    TEST_ASSERT_EQUAL_UINT16(4, ledStripLength());
    TEST_ASSERT_TRUE(ledStripWrite());
    TEST_ASSERT_EQUAL_UINT16(4, mockWs2812FrameCount());
}


static void configureSolid(uint8_t colorIndex)
{
    ledConfigInit();
    for (uint16_t i = 0; i < 4; i++) {
        ledConfig_t config;
        memset(&config, 0, sizeof(config));
        config.color = colorIndex;
        TEST_ASSERT_TRUE(ledConfigSet(i, &config));
    }
}

static void test_effect_repaints_at_5hz_and_skips_identical_frames(void)
{
    ledHsv_t white;

    mockWs2812Reset();
    ledEffectInit();
    configureSolid(0);
    white.h = 0;
    white.s = 0;
    white.v = 255;
    TEST_ASSERT_TRUE(ledConfigSetColor(0, &white));
    TEST_ASSERT_TRUE(ledStripInit(8, 4));

    /* iNav inverts saturation: s == 0 is fully saturated red. */
    ledEffectTick(0);
    TEST_ASSERT_EQUAL_INT(1, mockWs2812FrameCalls());
    assertPixel(0, 0, 255, 0);

    ledEffectTick(100);
    TEST_ASSERT_EQUAL_INT(1, mockWs2812FrameCalls());

    ledEffectTick(200);
    TEST_ASSERT_EQUAL_INT(1, mockWs2812FrameCalls());

    white.h = 0;
    white.s = 255;
    white.v = 255;
    TEST_ASSERT_TRUE(ledConfigSetColor(0, &white));

    ledEffectTick(300);
    TEST_ASSERT_EQUAL_INT(1, mockWs2812FrameCalls());

    /* s == 255 is grey/white. */
    ledEffectTick(400);
    TEST_ASSERT_EQUAL_INT(2, mockWs2812FrameCalls());
    assertPixel(0, 255, 255, 255);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_default_length_is_one_and_write_needs_init);
    RUN_TEST(test_init_forwards_gpio_and_length);
    RUN_TEST(test_init_rejects_length_zero_and_above_max);
    RUN_TEST(test_init_hal_failure_disables_write);
    RUN_TEST(test_one_pixel_frame_gbr_order_and_reset);
    RUN_TEST(test_eight_pixel_frame_keeps_input_order);
    RUN_TEST(test_128_pixel_frame_single_transfer);
    RUN_TEST(test_set_all_covers_active_length_only);
    RUN_TEST(test_pixel_index_bounds);
    RUN_TEST(test_write_failure_is_reported);
    RUN_TEST(test_reinit_updates_active_length);
    RUN_TEST(test_invalid_reinit_keeps_previous_length);
    RUN_TEST(test_effect_repaints_at_5hz_and_skips_identical_frames);
    return UNITY_END();
}
