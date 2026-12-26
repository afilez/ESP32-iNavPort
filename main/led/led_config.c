#include "led_config.h"

#include "config/output_config_guard.h"
#include "config/param.h"
#include "target_config.h"

#include <stdio.h>
#include <string.h>

#ifndef TARGET_FEATURE_LED_STRIP_DEFAULT
#define TARGET_FEATURE_LED_STRIP_DEFAULT 1
#endif

/*
 * Driver hooks are weak so host tests that only exercise the configuration
 * and MSP layers do not need the WS2812 backend.  The firmware links
 * led/led_strip.c and resolves them.
 */
extern bool ledStripInit(uint8_t gpio, uint16_t length)
    __attribute__((weak));
extern uint16_t ledStripLength(void) __attribute__((weak));
extern bool ledStripReady(void) __attribute__((weak));
extern bool ledStripWrite(void) __attribute__((weak));
extern bool ledStripSetPixel(uint16_t index, uint8_t r, uint8_t g, uint8_t b)
    __attribute__((weak));
extern void ledStripDeinit(void) __attribute__((weak));
extern bool rcOutputIsArmed(void) __attribute__((weak));
extern void fcLogPrintf(const char *fmt, ...) __attribute__((weak));

#if TARGET_OUTPUT_MODEL_CANDIDATE_S
#include "pwm/output_candidate.h"
extern bool outputModelCandidatePinClaimedBy(int8_t pin, uint8_t claim)
    __attribute__((weak));
extern bool outputModelCandidatePinInTable(int8_t pin)
    __attribute__((weak));
#endif
/*
 * Reduced host targets (test_led_strip) do not link param.c and provide their
 * own parameter stubs.  The firmware links param.c and resolves paramBind.
 */
#pragma weak paramBind

#define LED_CONFIG_FEATURE_PARAM       "feature_led_strip"
#define LED_CONFIG_VISUAL_BEEPER_PARAM "ledstrip_visual_beeper"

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
/* Live typed mirrors of the two LED scalar parameters. */
static uint8_t s_featureLedStrip = TARGET_FEATURE_LED_STRIP_DEFAULT;
static uint8_t s_visualBeeper;
static bool s_bootLedStripEnabled;
static int8_t s_bootLedStripPin = LED_CONFIG_DEFAULT_STRIP_GPIO;
static bool s_bootLedSnapshotCaptured;

#if TARGET_OUTPUT_MODEL_CANDIDATE_S
static bool ledConfigMappingAffected(bool enabled, int8_t pin);
#endif

static void ledConfigBindParams(void)
{
    if (paramBind == NULL) {
        return;
    }
    (void)paramBind(LED_CONFIG_FEATURE_PARAM, &s_featureLedStrip);
    (void)paramBind(LED_CONFIG_VISUAL_BEEPER_PARAM, &s_visualBeeper);
}

void ledConfigInit(void)
{
    /*
     * The LED arrays reset to their defaults, but the bound scalar fields are
     * owned by the parameter table and keep their live values.
     */
    ledConfigBindParams();
    s_bootLedSnapshotCaptured = false;
    s_bootLedStripEnabled = s_featureLedStrip != 0u;
    s_bootLedStripPin = s_stripPin;
    memset(s_configs, 0, sizeof(s_configs));
    memcpy(s_colors, s_defaultColors, sizeof(s_colors));
    memcpy(s_modeColors, s_defaultModeColors, sizeof(s_modeColors));
    memcpy(s_specialColors, s_defaultSpecialColors, sizeof(s_specialColors));
}

void ledConfigSetStripPin(int8_t pin)
{
#if TARGET_OUTPUT_MODEL_CANDIDATE_S
    bool enabled = s_featureLedStrip != 0u;
    bool affects;
    const char *reason = NULL;

    if (!s_bootLedSnapshotCaptured) {
        s_stripPin = pin;
        return;
    }
    affects = ledConfigMappingAffected(enabled, pin);
    if (!outputConfigRuntimeAllowed(affects, outputConfigIsArmed(), &reason)) {
        return;
    }
    s_stripPin = pin;
    if (affects && outputConfigIsBootFrozen()) {
        return;
    }
    s_bootLedStripPin = pin;
#else
    s_stripPin = pin;
#endif
}

uint16_t ledConfigStripLength(void)
{
    const ledConfig_t empty = {0};
    uint16_t count = 0;

    /*
     * iNav io/ledstrip.c updateLedCount(): the strip ends at the first all-zero
     * ledConfig_t.  The length is a property of the configuration, not a
     * separate setting.
     */
    while (count < LED_CONFIG_MAX_STRIP_LENGTH &&
           memcmp(&s_configs[count], &empty, sizeof(empty)) != 0) {
        count++;
    }
    return count == 0u ? 1u : count;
}

bool ledConfigFeatureEnabled(void)
{
#if TARGET_OUTPUT_MODEL_CANDIDATE_S
    return s_bootLedSnapshotCaptured ? s_bootLedStripEnabled
                                     : (s_featureLedStrip != 0u);
#else
    return s_featureLedStrip != 0u;
#endif
}

int8_t ledConfigActiveStripPin(void)
{
    return s_bootLedSnapshotCaptured ? s_bootLedStripPin : s_stripPin;
}

void ledConfigBootSnapshotCapture(void)
{
    ledConfigBindParams();
    s_bootLedStripEnabled = s_featureLedStrip != 0u;
    s_bootLedStripPin = s_stripPin;
    s_bootLedSnapshotCaptured = true;
}

static bool stripIsArmed(void)
{
    return rcOutputIsArmed != NULL && rcOutputIsArmed();
}

#if TARGET_OUTPUT_MODEL_CANDIDATE_S
static bool ledPinIsCandidate(int8_t pin)
{
    return outputModelCandidatePinInTable != NULL &&
           outputModelCandidatePinInTable(pin);
}

static bool ledConfigMappingAffected(bool enabled, int8_t pin)
{
    bool oldEnabled = s_bootLedSnapshotCaptured ? s_bootLedStripEnabled
                                                : (s_featureLedStrip != 0u);
    int8_t oldPin = s_bootLedSnapshotCaptured ? s_bootLedStripPin : s_stripPin;
    bool oldClaim = oldEnabled && ledPinIsCandidate(oldPin);
    bool newClaim = enabled && ledPinIsCandidate(pin);

    if (oldClaim != newClaim) {
        return true;
    }
    if (pin != oldPin && (ledPinIsCandidate(oldPin) || ledPinIsCandidate(pin))) {
        return true;
    }
    return false;
}

static bool candidateLedStripApply(uint16_t length)
{
    bool enabled = ledConfigFeatureEnabled();
    bool armed = stripIsArmed();

    if (!enabled) {
        if (ledStripReady != NULL && ledStripReady()) {
            if (armed) {
                return false;
            }
            if (ledStripDeinit != NULL) {
                ledStripDeinit();
            }
        }
        return true;
    }
    if (ledStripReady != NULL && ledStripReady() &&
        ledStripLength != NULL && ledStripLength() == length) {
        return true;
    }
    if (armed) {
        return false;
    }
    if (s_stripPin < 0 || ledStripInit == NULL || ledStripLength == NULL ||
        !ledStripInit((uint8_t)s_stripPin, length)) {
        return false;
    }
    return true;
}
#endif

bool ledConfigApplyStrip(void)
{
    static bool s_logged;
    uint16_t length = ledConfigStripLength();
#if TARGET_OUTPUT_MODEL_CANDIDATE_S
    bool ok;
    bool enabled;
    bool affects;
    const char *reason = NULL;

    ledConfigBindParams();
    (void)paramSet("ledstrip_length", (int32_t)length, NULL);
    if (!s_logged) {
        s_logged = true;
        printf("led: apply len=%u feat=%d pin=%d armed=%d ready=%d initfn=%d lenfn=%d\n",
               (unsigned)length, (int)ledConfigFeatureEnabled(),
               (int)s_stripPin, (int)stripIsArmed(),
               (int)(ledStripReady != NULL && ledStripReady()),
               (int)(ledStripInit != NULL), (int)(ledStripLength != NULL));
    }
    enabled = s_featureLedStrip != 0u;
    affects = ledConfigMappingAffected(enabled, s_stripPin);
    if (!outputConfigRuntimeAllowed(affects, outputConfigIsArmed(), &reason)) {
        return false;
    }
    if (outputConfigIsBootFrozen() && affects) {
        return true;
    }
    if (s_bootLedSnapshotCaptured) {
        s_bootLedStripEnabled = enabled;
        s_bootLedStripPin = s_stripPin;
    }
    ok = candidateLedStripApply(length);
    if (!ok && enabled) {
        (void)paramSet(LED_CONFIG_FEATURE_PARAM, 0, NULL);
        s_featureLedStrip = 0u;
        if (s_bootLedSnapshotCaptured) {
            s_bootLedStripEnabled = false;
        }
    }
    return ok;
#else
    bool ok;

    ledConfigBindParams();
    (void)paramSet("ledstrip_length", (int32_t)length, NULL);
    if (!s_logged) {
        s_logged = true;
        printf("led: apply len=%u feat=%d pin=%d armed=%d ready=%d initfn=%d lenfn=%d\n",
               (unsigned)length, (int)ledConfigFeatureEnabled(),
               (int)s_stripPin, (int)stripIsArmed(),
               (int)(ledStripReady != NULL && ledStripReady()),
               (int)(ledStripInit != NULL), (int)(ledStripLength != NULL));
    }
    if (!ledConfigFeatureEnabled() || ledStripInit == NULL ||
        ledStripLength == NULL) {
        return false;
    }
    if (stripIsArmed()) {
        return true;
    }
    if (ledStripReady != NULL && ledStripReady() &&
        ledStripLength() == length) {
        return true;
    }
    ok = ledStripInit((uint8_t)s_stripPin, length);
    printf("led: strip init -> %d\n", ok ? 1 : 0);
    return ok;
#endif
}

bool ledConfigSetFeatureEnabled(bool enabled)
{
#if TARGET_OUTPUT_MODEL_CANDIDATE_S
    bool current = s_featureLedStrip != 0u;
    bool affects = s_bootLedSnapshotCaptured
                       ? ledConfigMappingAffected(enabled, s_stripPin)
                       : false;
    const char *reason = NULL;

    if (!outputConfigRuntimeAllowed(affects, outputConfigIsArmed(), &reason)) {
        return false;
    }
    if (current == enabled) {
        return ledConfigApplyStrip();
    }
    if (stripIsArmed()) {
        return false;
    }
    if (outputConfigIsBootFrozen() && affects) {
        if (!paramSet(LED_CONFIG_FEATURE_PARAM, enabled ? 1 : 0, NULL)) {
            return false;
        }
        s_featureLedStrip = enabled ? 1u : 0u;
        return true;
    }
    if (!paramSet(LED_CONFIG_FEATURE_PARAM, enabled ? 1 : 0, NULL)) {
        return false;
    }
    s_featureLedStrip = enabled ? 1u : 0u;
    if (s_bootLedSnapshotCaptured) {
        s_bootLedStripEnabled = enabled;
        s_bootLedStripPin = s_stripPin;
    }
    if (ledConfigApplyStrip()) {
        return true;
    }
    (void)paramSet(LED_CONFIG_FEATURE_PARAM, current ? 1 : 0, NULL);
    s_featureLedStrip = current ? 1u : 0u;
    if (s_bootLedSnapshotCaptured) {
        s_bootLedStripEnabled = current;
    }
    return false;
#else
    if (!paramSet(LED_CONFIG_FEATURE_PARAM, enabled ? 1 : 0, NULL)) {
        return false;
    }
    /* Keep the live mirror in step even when paramSet is a test stub. */
    s_featureLedStrip = enabled ? 1u : 0u;
    return enabled ? ledConfigApplyStrip() : true;
#endif
}

bool ledConfigVisualBeeper(void)
{
    return s_visualBeeper != 0u;
}

bool ledConfigSetVisualBeeper(bool enabled)
{
    if (!paramSet(LED_CONFIG_VISUAL_BEEPER_PARAM, enabled ? 1 : 0, NULL)) {
        return false;
    }
    /* Keep the live mirror in step even when paramSet is a test stub. */
    s_visualBeeper = enabled ? 1u : 0u;
    return true;
}

void ledConfigHsvToRgb(const ledHsv_t *hsv, uint8_t *r, uint8_t *g, uint8_t *b)
{
    /*
     * iNav common/colorconversion.c hsvToRgb24(): `s` is inverted saturation
     * (sat = 255 - s), so s == 0 is fully saturated and s == 255 is grey/white.
     * Using the usual HSV convention swapped green and white.
     */
    uint16_t val;
    uint16_t sat;
    uint32_t base;
    uint16_t hue;

    if (hsv == NULL || r == NULL || g == NULL || b == NULL) {
        return;
    }

    val = hsv->v;
    sat = (uint16_t)(255u - hsv->s);
    hue = (uint16_t)(hsv->h % 360u);

    if (sat == 0u) {
        *r = (uint8_t)val;
        *g = (uint8_t)val;
        *b = (uint8_t)val;
        return;
    }

    base = ((255u - sat) * val) >> 8;

    switch (hue / 60u) {
    case 0:
        *r = (uint8_t)val;
        *g = (uint8_t)((((val - base) * hue) / 60u) + base);
        *b = (uint8_t)base;
        break;
    case 1:
        *r = (uint8_t)((((val - base) * (60u - (hue % 60u))) / 60u) + base);
        *g = (uint8_t)val;
        *b = (uint8_t)base;
        break;
    case 2:
        *r = (uint8_t)base;
        *g = (uint8_t)val;
        *b = (uint8_t)((((val - base) * (hue % 60u)) / 60u) + base);
        break;
    case 3:
        *r = (uint8_t)base;
        *g = (uint8_t)((((val - base) * (60u - (hue % 60u))) / 60u) + base);
        *b = (uint8_t)val;
        break;
    case 4:
        *r = (uint8_t)((((val - base) * (hue % 60u)) / 60u) + base);
        *g = (uint8_t)base;
        *b = (uint8_t)val;
        break;
    default:
        *r = (uint8_t)val;
        *g = (uint8_t)base;
        *b = (uint8_t)((((val - base) * (60u - (hue % 60u))) / 60u) + base);
        break;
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
    /* Keep the legacy parameter in step; the configuration is the only source
     * of the length (iNav updateLedCount). */
    (void)paramSet("ledstrip_length", (int32_t)ledConfigStripLength(), NULL);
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
    /* Saving may happen before the first ledConfigInit(); bind once so the
     * parameter table remains the authoritative source for the block byte. */
    ledConfigBindParams();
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
