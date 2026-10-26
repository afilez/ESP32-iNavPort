#include "status_led.h"

#include "hal_ws2812.h"

typedef struct {
    uint8_t r;
    uint8_t g;
    uint8_t b;
} statusLedRgb_t;

static const statusLedRgb_t s_stateColours[STATUS_LED_STATE_COUNT] = {
    [STATUS_LED_BOOT] = {0, 0, 255},
    [STATUS_LED_DISARMED] = {0, 255, 0},
    [STATUS_LED_ARMED] = {255, 0, 0},
    [STATUS_LED_FAILSAFE] = {255, 255, 0},
    [STATUS_LED_CALIBRATING] = {0, 255, 255},
    [STATUS_LED_NO_FIX] = {255, 0, 255},
    [STATUS_LED_ERROR] = {255, 255, 255},
};

static statusLedState_t s_state = STATUS_LED_BOOT;
static uint8_t s_brightness = 255;
static bool s_enabled = true;
static bool s_initialized = false;
static bool s_writtenValid = false;
static uint8_t s_writtenGrb[3];

static uint8_t scaleChannel(uint8_t channel, uint8_t brightness)
{
    uint16_t scaled = (uint16_t)channel * (uint16_t)brightness;

    return (uint8_t)((scaled + 127u) / 255u);
}

bool statusLedInit(void)
{
    if (!halWs2812Init(STATUS_LED_GPIO)) {
        s_initialized = false;
        return false;
    }

    s_initialized = true;
    s_writtenValid = false;
    return true;
}

void statusLedSetState(statusLedState_t state)
{
    if ((unsigned)state >= (unsigned)STATUS_LED_STATE_COUNT) {
        return;
    }

    s_state = state;
}

void statusLedSetBrightness(uint8_t brightness)
{
    s_brightness = brightness;
}

void statusLedSetEnabled(bool enabled)
{
    s_enabled = enabled;
}

void statusLedUpdate(void)
{
    uint8_t r = 0;
    uint8_t g = 0;
    uint8_t b = 0;

    if (!s_initialized) {
        return;
    }

    if (s_enabled) {
        const statusLedRgb_t *colour = &s_stateColours[s_state];

        r = scaleChannel(colour->r, s_brightness);
        g = scaleChannel(colour->g, s_brightness);
        b = scaleChannel(colour->b, s_brightness);
    }

    if (s_writtenValid && s_writtenGrb[0] == r && s_writtenGrb[1] == g &&
        s_writtenGrb[2] == b) {
        return;
    }

    if (!halWs2812WriteGrb(r, g, b)) {
        return;
    }

    s_writtenGrb[0] = r;
    s_writtenGrb[1] = g;
    s_writtenGrb[2] = b;
    s_writtenValid = true;
}
