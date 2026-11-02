#include "led_config.h"

#include "config/param.h"

#include <string.h>

/*
 * Driver hooks are weak so host tests that only exercise the configuration
 * and MSP layers do not need the WS2812 backend.  The firmware links
 * led/led_strip.c and resolves them.
 */
extern bool ledStripInit(uint8_t gpio, uint16_t length)
    __attribute__((weak));
extern uint16_t ledStripLength(void) __attribute__((weak));
extern bool ledStripWrite(void) __attribute__((weak));
extern bool ledStripSetPixel(uint16_t index, uint8_t r, uint8_t g, uint8_t b)
    __attribute__((weak));
extern bool rcOutputIsArmed(void) __attribute__((weak));

static const ledHsv_t s_defaultColors[LED_CONFIG_COLOR_COUNT] = {
    {0, 0, 0},     {0, 255, 255}, {0, 0, 255},   {30, 0, 255},
    {60, 0, 255},  {90, 0, 255},  {120, 0, 255}, {150, 0, 255},
    {180, 0, 255}, {210, 0, 255}, {240, 0, 255}, {270, 0, 255},
    {300, 0, 255}, {330, 0, 255}, {0, 0, 0},     {0, 0, 0},
};

static const uint8_t
    s_defaultModeColors[LED_CONFIG_MODE_COUNT][LED_CONFIG_DIRECTION_COUNT] = {
        {1, 11, 2, 13, 10, 3},
        {5, 11, 3, 13, 10, 3},
        {10, 11, 4, 13, 10, 3},
        {8, 11, 4, 13, 10, 3},
        {7, 11, 3, 13, 10, 3},
        {9, 11, 2, 13, 10, 3},
};

static const uint8_t
    s_defaultSpecialColors[LED_CONFIG_SPECIAL_COLOR_COUNT] = {
        6, 10, 1, 0, 0, 2, 3, 6, 1,
};

#define LED_CONFIG_DEFAULT_STRIP_GPIO 8

static ledConfig_t s_configs[LED_CONFIG_MAX_STRIP_LENGTH];
static ledHsv_t s_colors[LED_CONFIG_COLOR_COUNT];
static uint8_t s_modeColors[LED_CONFIG_MODE_COUNT][LED_CONFIG_DIRECTION_COUNT];
static uint8_t s_specialColors[LED_CONFIG_SPECIAL_COLOR_COUNT];
static int8_t s_stripPin = LED_CONFIG_DEFAULT_STRIP_GPIO;

static int32_t paramValue(const char *name, int32_t fallback)
{
    int32_t value = fallback;

    return paramGet(name, &value) ? value : fallback;
}

void ledConfigInit(void)
{
    memset(s_configs, 0, sizeof(s_configs));
    memcpy(s_colors, s_defaultColors, sizeof(s_colors));
    memcpy(s_modeColors, s_defaultModeColors, sizeof(s_modeColors));
    memcpy(s_specialColors, s_defaultSpecialColors, sizeof(s_specialColors));
}

void ledConfigSetStripPin(int8_t pin)
{
    s_stripPin = pin;
}

uint16_t ledConfigStripLength(void)
{
    int32_t length = paramValue("ledstrip_length", 1);

    if (length < 1) {
        return 1;
    }
    if (length > (int32_t)LED_CONFIG_MAX_STRIP_LENGTH) {
        return LED_CONFIG_MAX_STRIP_LENGTH;
    }
    return (uint16_t)length;
}

bool ledConfigFeatureEnabled(void)
{
    return paramValue("feature_led_strip", 1) != 0;
}

static bool stripIsArmed(void)
{
    return rcOutputIsArmed != NULL && rcOutputIsArmed();
}

bool ledConfigApplyStrip(void)
{
    uint16_t length = ledConfigStripLength();

    if (!ledConfigFeatureEnabled() || ledStripInit == NULL ||
        ledStripLength == NULL) {
        return false;
    }
    if (stripIsArmed()) {
        return true;
    }
    if (ledStripLength() == length) {
        return true;
    }
    return ledStripInit((uint8_t)s_stripPin, length);
}

bool ledConfigSetStripLength(uint16_t length)
{
    if (length < 1u || length > LED_CONFIG_MAX_STRIP_LENGTH) {
        return false;
    }
    if (!paramSet("ledstrip_length", (int32_t)length, NULL)) {
        return false;
    }
    return ledConfigApplyStrip();
}

bool ledConfigSetFeatureEnabled(bool enabled)
{
    if (!paramSet("feature_led_strip", enabled ? 1 : 0, NULL)) {
        return false;
    }
    return enabled ? ledConfigApplyStrip() : true;
}

bool ledConfigVisualBeeper(void)
{
    return paramValue("ledstrip_visual_beeper", 0) != 0;
}

bool ledConfigSetVisualBeeper(bool enabled)
{
    return paramSet("ledstrip_visual_beeper", enabled ? 1 : 0, NULL);
}

void ledConfigHsvToRgb(const ledHsv_t *hsv, uint8_t *r, uint8_t *g, uint8_t *b)
{
    uint32_t h = hsv->h % 360u;
    uint32_t region = h / 60u;
    uint32_t remainder = h % 60u;
    uint8_t p = (uint8_t)((hsv->v * (255u - hsv->s)) / 255u);
    uint8_t q = (uint8_t)((hsv->v * (255u - ((hsv->s * remainder) / 60u))) / 255u);
    uint8_t t = (uint8_t)((hsv->v * (255u - ((hsv->s * (60u - remainder)) / 60u))) / 255u);

    switch (region) {
    case 0:  *r = hsv->v; *g = t;       *b = p;       break;
    case 1:  *r = q;      *g = hsv->v; *b = p;       break;
    case 2:  *r = p;      *g = hsv->v; *b = t;       break;
    case 3:  *r = p;      *g = q;      *b = hsv->v;  break;
    case 4:  *r = t;      *g = p;      *b = hsv->v;  break;
    default: *r = hsv->v; *g = p;      *b = q;       break;
    }
}

void ledConfigRender(void)
{
    uint16_t length = ledConfigStripLength();
    bool armed = stripIsArmed();

    if (ledStripSetPixel == NULL) {
        return;
    }
    for (uint16_t i = 0; i < length; i++) {
        const ledConfig_t *config = &s_configs[i];
        const ledHsv_t *hsv = ledConfigColor((uint8_t)(config->color & 0x0Fu));
        uint8_t r = 0;
        uint8_t g = 0;
        uint8_t b = 0;

        if (hsv != NULL) {
            ledConfigHsvToRgb(hsv, &r, &g, &b);
        }
        if ((config->function & 0xFFu) == 2u) {      /* ARM_STATE */
            r = armed ? 0 : 255;
            g = armed ? 255 : 0;
            b = 0;
        } else if ((config->function & 0xFFu) == 0u &&
                   (config->color & 0x0Fu) == 0u) {  /* COLOR 0 = off */
            r = 0;
            g = 0;
            b = 0;
        }
        (void)ledStripSetPixel(i, r, g, b);
    }
}

bool ledConfigStripWrite(void)
{
    if (!ledConfigFeatureEnabled() || ledStripWrite == NULL) {
        return false;
    }
    ledConfigRender();
    return ledStripWrite();
}

const ledConfig_t *ledConfigGet(uint16_t index)
{
    if (index >= LED_CONFIG_MAX_STRIP_LENGTH) {
        return NULL;
    }
    return &s_configs[index];
}

static ledConfig_t sanitize(const ledConfig_t *config)
{
    ledConfig_t out;

    out.position = config->position & 0xFFu;
    out.function = config->function & 0xFFu;
    out.overlay = config->overlay & 0xFFu;
    out.color = config->color & 0x0Fu;
    out.direction = config->direction & 0x3Fu;
    out.params = config->params & 0x3Fu;
    return out;
}

bool ledConfigSet(uint16_t index, const ledConfig_t *config)
{
    if (index >= LED_CONFIG_MAX_STRIP_LENGTH || config == NULL) {
        return false;
    }
    s_configs[index] = sanitize(config);
    return true;
}

const ledHsv_t *ledConfigColor(uint8_t index)
{
    if (index >= LED_CONFIG_COLOR_COUNT) {
        return NULL;
    }
    return &s_colors[index];
}

bool ledConfigSetColor(uint8_t index, const ledHsv_t *color)
{
    if (index >= LED_CONFIG_COLOR_COUNT || color == NULL) {
        return false;
    }
    s_colors[index] = *color;
    return true;
}

bool ledConfigSetModeColor(uint8_t mode, uint8_t index, uint8_t color)
{
    if (color >= LED_CONFIG_COLOR_COUNT) {
        return false;
    }
    if (mode < LED_CONFIG_MODE_COUNT) {
        if (index >= LED_CONFIG_DIRECTION_COUNT) {
            return false;
        }
        s_modeColors[mode][index] = color;
        return true;
    }
    if (mode == LED_CONFIG_SPECIAL_MODE) {
        if (index >= LED_CONFIG_SPECIAL_COLOR_COUNT) {
            return false;
        }
        s_specialColors[index] = color;
        return true;
    }
    return false;
}

uint8_t ledConfigModeColor(uint8_t mode, uint8_t index)
{
    if (mode < LED_CONFIG_MODE_COUNT && index < LED_CONFIG_DIRECTION_COUNT) {
        return s_modeColors[mode][index];
    }
    return 0;
}

uint8_t ledConfigSpecialColor(uint8_t index)
{
    return index < LED_CONFIG_SPECIAL_COLOR_COUNT ? s_specialColors[index] : 0;
}

bool ledConfigSetSpecialColor(uint8_t index, uint8_t color)
{
    return ledConfigSetModeColor(LED_CONFIG_SPECIAL_MODE, index, color);
}

uint32_t ledConfigEncodeLegacy(const ledConfig_t *config)
{
    ledConfig_t c;

    if (config == NULL) {
        return 0;
    }
    c = sanitize(config);
    return (uint32_t)c.position | ((uint32_t)c.function << 8) |
           ((uint32_t)(c.overlay & 0x3Fu) << 12) |
           ((uint32_t)(c.color & 0x0Fu) << 18) |
           ((uint32_t)(c.direction & 0x3Fu) << 22) |
           ((uint32_t)(c.params & 0x0Fu) << 28);
}

void ledConfigDecodeLegacy(ledConfig_t *config, uint32_t legacy)
{
    if (config == NULL) {
        return;
    }
    config->position = (uint16_t)(legacy & 0xFFu);
    config->function = (uint16_t)((legacy >> 8) & 0x0Fu);
    config->overlay = (uint16_t)((legacy >> 12) & 0x3Fu);
    config->color = (uint16_t)((legacy >> 18) & 0x0Fu);
    config->direction = (uint16_t)((legacy >> 22) & 0x3Fu);
    config->params = (uint16_t)((legacy >> 28) & 0x0Fu);
}

void ledConfigEncodeEx(const ledConfig_t *config, uint8_t out[LED_CONFIG_EX_SIZE])
{
    ledConfig_t c;

    if (out == NULL) {
        return;
    }
    if (config == NULL) {
        memset(out, 0, LED_CONFIG_EX_SIZE);
        return;
    }
    c = sanitize(config);
    out[0] = (uint8_t)c.position;
    out[1] = (uint8_t)c.function;
    out[2] = (uint8_t)c.overlay;
    out[3] = (uint8_t)(c.color | ((c.direction & 0x0Fu) << 4));
    out[4] = (uint8_t)(((c.direction >> 4) & 0x03u) | (c.params << 2));
}

bool ledConfigDecodeEx(ledConfig_t *config,
                       const uint8_t in[LED_CONFIG_EX_SIZE])
{
    if (config == NULL || in == NULL) {
        return false;
    }
    config->position = in[0];
    config->function = in[1];
    config->overlay = in[2];
    config->color = in[3] & 0x0Fu;
    config->direction = (uint16_t)((in[3] >> 4) | ((in[4] & 0x03u) << 4));
    config->params = (uint16_t)((in[4] >> 2) & 0x3Fu);
    return true;
}

size_t ledConfigStorageBlob(uint8_t *out, size_t capacity)
{
    size_t offset = 0;

    if (out == NULL || capacity < LED_CONFIG_BLOB_SIZE) {
        return 0;
    }
    for (uint16_t i = 0; i < LED_CONFIG_MAX_STRIP_LENGTH; i++) {
        ledConfigEncodeEx(&s_configs[i], &out[offset]);
        offset += LED_CONFIG_EX_SIZE;
    }
    for (uint8_t i = 0; i < LED_CONFIG_COLOR_COUNT; i++) {
        out[offset++] = (uint8_t)(s_colors[i].h & 0xFFu);
        out[offset++] = (uint8_t)(s_colors[i].h >> 8);
        out[offset++] = s_colors[i].s;
        out[offset++] = s_colors[i].v;
    }
    for (uint8_t mode = 0; mode < LED_CONFIG_MODE_COUNT; mode++) {
        for (uint8_t dir = 0; dir < LED_CONFIG_DIRECTION_COUNT; dir++) {
            out[offset++] = s_modeColors[mode][dir];
        }
    }
    for (uint8_t i = 0; i < LED_CONFIG_SPECIAL_COLOR_COUNT; i++) {
        out[offset++] = s_specialColors[i];
    }
    out[offset++] = ledConfigVisualBeeper() ? 1u : 0u;
    return offset;
}

bool ledConfigStorageLoad(const uint8_t *in, size_t length)
{
    size_t offset = 0;
    bool visualBeeper;

    if (in == NULL || length != LED_CONFIG_BLOB_SIZE) {
        ledConfigInit();
        return false;
    }
    for (uint16_t i = 0; i < LED_CONFIG_MAX_STRIP_LENGTH; i++) {
        if (!ledConfigDecodeEx(&s_configs[i], &in[offset])) {
            ledConfigInit();
            return false;
        }
        offset += LED_CONFIG_EX_SIZE;
    }
    for (uint8_t i = 0; i < LED_CONFIG_COLOR_COUNT; i++) {
        s_colors[i].h = (uint16_t)(in[offset] | ((uint16_t)in[offset + 1] << 8));
        s_colors[i].s = in[offset + 2];
        s_colors[i].v = in[offset + 3];
        offset += LED_CONFIG_COLOR_SIZE;
    }
    for (uint8_t mode = 0; mode < LED_CONFIG_MODE_COUNT; mode++) {
        for (uint8_t dir = 0; dir < LED_CONFIG_DIRECTION_COUNT; dir++) {
            s_modeColors[mode][dir] = in[offset++];
        }
    }
    for (uint8_t i = 0; i < LED_CONFIG_SPECIAL_COLOR_COUNT; i++) {
        s_specialColors[i] = in[offset++];
    }
    visualBeeper = in[offset] != 0;
    if (!ledConfigSetVisualBeeper(visualBeeper)) {
        ledConfigInit();
        return false;
    }
    return true;
}
