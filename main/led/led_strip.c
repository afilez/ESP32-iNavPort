#include "led_strip.h"

#include "hal_ws2812.h"

#define LED_STRIP_FRAME_BYTES (LED_STRIP_MAX_PIXELS * 3u)

static uint8_t s_frame[LED_STRIP_FRAME_BYTES];
static uint16_t s_length = 1u;
static bool s_initialized;
static bool s_rgbOrder;

bool ledStripInit(uint8_t gpio, uint16_t length)
{
    if (length == 0u || length > LED_STRIP_MAX_PIXELS) {
        return false;
    }
    if (!halWs2812Init(gpio)) {
        s_initialized = false;
        return false;
    }

    s_length = length;
    s_initialized = true;
    return true;
}

uint16_t ledStripLength(void)
{
    return s_length;
}

bool ledStripReady(void)
{
    return s_initialized;
}

bool ledStripSetPixel(uint16_t index, uint8_t r, uint8_t g, uint8_t b)
{
    if (index >= s_length) {
        return false;
    }

    if (s_rgbOrder) {
        s_frame[index * 3u] = r;
        s_frame[index * 3u + 1u] = g;
        s_frame[index * 3u + 2u] = b;
    } else {
        s_frame[index * 3u] = g;
        s_frame[index * 3u + 1u] = r;
        s_frame[index * 3u + 2u] = b;
    }
    return true;
}

void ledStripSetAll(uint8_t r, uint8_t g, uint8_t b)
{
    for (uint16_t i = 0; i < s_length; i++) {
        (void)ledStripSetPixel(i, r, g, b);
    }
}

bool ledStripWrite(void)
{
    if (!s_initialized) {
        return false;
    }

    return halWs2812WriteFrame(s_frame, s_length);
}

void ledStripDeinit(void)
{
    halWs2812Deinit();
    s_initialized = false;
}

void ledStripSetColorOrder(bool rgb)
{
    s_rgbOrder = rgb;
}
