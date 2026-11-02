#include "led_effect.h"

#include "fc/rc_modes.h"
#include "led_strip.h"
#include "nav/nmea.h"
#include "rc/failsafe.h"
#include "rc/rc_channels.h"
#include "sensors/battery.h"
#include "target_config.h"

#include <stdio.h>
#include <string.h>

#ifndef TARGET_THROTTLE_CHANNEL
#define TARGET_THROTTLE_CHANNEL 3
#endif

/*
 * Host targets that do not link the platform driver, the RC bridge, the
 * failsafe service, the GNSS parser or the battery runtime keep the engine
 * linkable: every external source is optional and an absent one is treated as
 * "no data", never as a fabricated value.
 */
extern bool ledStripSetPixel(uint16_t index, uint8_t r, uint8_t g, uint8_t b)
    __attribute__((weak));
extern bool ledStripWrite(void) __attribute__((weak));
extern uint16_t ledStripLength(void) __attribute__((weak));
extern bool rcOutputIsArmed(void) __attribute__((weak));
extern uint32_t rcModesGetBoxMask(void) __attribute__((weak));
extern const rcChannels_t *fcBridgeGetChannels(void) __attribute__((weak));
extern failsafeState_t failsafeGetState(void) __attribute__((weak));
extern bool gnssGetFix(gnssFix_t *out) __attribute__((weak));
extern bool isBatteryVoltageConfigured(void) __attribute__((weak));
extern void fcLogPrintf(const char *fmt, ...) __attribute__((weak));

/*
 * Battery runtime hook.  No module in this tree provides a measured pack
 * voltage (main/sensors/battery.h exposes configuration predicates only), so
 * the battery layer stays inactive until a provider exists.  The signature is
 * a value in iNav's batteryState_e order: 0 OK, 1 WARNING, 2 CRITICAL,
 * 3 NOT_PRESENT.
 */
extern bool ledEffectBatteryState(uint8_t *state) __attribute__((weak));

#define LED_EFFECT_HUE_MAX        359
#define LED_EFFECT_FRAME_BYTES    (LED_CONFIG_MAX_STRIP_LENGTH * 3u)
#define LED_EFFECT_BASE_FUNCTIONS 8u
#define LED_EFFECT_OVERLAYS       7u
#define LED_EFFECT_GPS_LAYER_ACTIVE 0

/* iNav ledstrip.c:225-227 order; the CLI codec depends on it. */
static const char s_directionCodes[LED_CONFIG_DIRECTION_COUNT] = {
    'N', 'E', 'S', 'W', 'U', 'D'
};
static const char s_baseFunctionCodes[LED_EFFECT_BASE_FUNCTIONS] = {
    'C', 'F', 'A', 'L', 'S', 'G', 'R', 'H'
};
static const char s_overlayCodes[LED_EFFECT_OVERLAYS] = {
    'T', 'O', 'B', 'N', 'I', 'W', 'E'
};

typedef enum {
    LED_FN_COLOR = 0,
    LED_FN_FLIGHT_MODE,
    LED_FN_ARM_STATE,
    LED_FN_BATTERY,
    LED_FN_RSSI,
    LED_FN_GPS,
    LED_FN_THRUST_RING,
    LED_FN_CHANNEL
} ledBaseFunction_e;

typedef enum {
    LED_OL_THROTTLE = 0,
    LED_OL_LARSON_SCANNER,
    LED_OL_BLINK,
    LED_OL_LANDING_FLASH,
    LED_OL_INDICATOR,
    LED_OL_WARNING,
    LED_OL_STROBE
} ledOverlay_e;

typedef enum {
    LED_SC_DISARMED = 0,
    LED_SC_ARMED,
    LED_SC_ANIMATION,
    LED_SC_BACKGROUND,
    LED_SC_BLINKBACKGROUND,
    LED_SC_GPSNOSATS,
    LED_SC_GPSNOLOCK,
    LED_SC_GPSLOCKED,
    LED_SC_STROBE
} ledSpecialColor_e;

typedef enum {
    LED_DIR_NORTH = 0,
    LED_DIR_EAST,
    LED_DIR_SOUTH,
    LED_DIR_WEST,
    LED_DIR_UP,
    LED_DIR_DOWN
} ledDirection_e;

/* iNav ledModeIndex_e row order (ledstrip.h:78-86); HEADFREE/MAG keep their
 * row numbers even though this board has no matching box. */
typedef enum {
    LED_MODE_ORIENTATION = 0,
    LED_MODE_HEADFREE,
    LED_MODE_HORIZON,
    LED_MODE_ANGLE,
    LED_MODE_MAG,
    LED_MODE_BARO
} ledModeRow_e;

/* iNav timId_e order without USE_LED_ANIMATION (ledstrip.c:891-905). */
typedef enum {
    LED_TIM_BLINK = 0,
    LED_TIM_LARSON,
    LED_TIM_BATTERY,
    LED_TIM_RSSI,
    LED_TIM_GPS,
    LED_TIM_WARNING,
    LED_TIM_INDICATOR,
    LED_TIM_RING,
    LED_TIM_COUNT
} ledTimer_e;

typedef enum {
    LED_WARN_ARMING_DISABLED = 0,
    LED_WARN_LOW_BATTERY,
    LED_WARN_FAILSAFE,
    LED_WARN_HW_ERROR
} ledWarning_e;

enum {
    QUADRANT_NORTH = 1u << 0,
    QUADRANT_SOUTH = 1u << 1,
    QUADRANT_EAST = 1u << 2,
    QUADRANT_WEST = 1u << 3,
    QUADRANT_NORTH_EAST = 1u << 4,
    QUADRANT_SOUTH_EAST = 1u << 5,
    QUADRANT_NORTH_WEST = 1u << 6,
    QUADRANT_SOUTH_WEST = 1u << 7,
    QUADRANT_NONE = 1u << 8,
    QUADRANT_NOTDIAG = 1u << 9
};

typedef struct {
    uint8_t currentBrightness;
    int8_t currentIndex;
    int8_t direction;
} larsonParameters_t;

static ledHsv_t s_hsv[LED_CONFIG_MAX_STRIP_LENGTH];
static uint8_t s_pending[LED_EFFECT_FRAME_BYTES];
static uint8_t s_sent[LED_EFFECT_FRAME_BYTES];
static uint16_t s_sentLength;
static bool s_haveSent;
static uint16_t s_count;
static uint8_t s_gridWidth;
static uint8_t s_gridHeight;
static int s_northLimit;
static int s_southLimit;
static int s_westLimit;
static int s_eastLimit;
static int s_scaledThrottle;
static uint32_t s_tickCount;
static uint32_t s_nextMs[LED_TIM_COUNT];
static uint16_t s_blinkMask;
static larsonParameters_t s_larson;
static bool s_batteryFlash;
static bool s_rssiFlash;
static uint8_t s_gpsFlashCounter;
static uint8_t s_gpsPauseCounter;
static bool s_gpsNoticeDone;
static uint8_t s_warningFlashCounter;
static uint8_t s_warningFlags;
static bool s_indicatorFlash;
static uint8_t s_rotationPhase;
static uint8_t s_ringSeqLen;
static uint8_t s_larsonCount;

static int scaleRange(int x, int srcMin, int srcMax, int destMin, int destMax)
{
    long a = ((long)destMax - (long)destMin) * ((long)x - (long)srcMin);
    long b = (long)srcMax - (long)srcMin;

    return (int)((a / b) + destMin);
}

static int clampInt(int value, int low, int high)
{
    if (value < low) {
        return low;
    }
    if (value > high) {
        return high;
    }
    return value;
}

static uint8_t configX(const ledConfig_t *config)
{
    return (uint8_t)((config->position >> 4) & 0x0Fu);
}

static uint8_t configY(const ledConfig_t *config)
{
    return (uint8_t)(config->position & 0x0Fu);
}

static ledHsv_t specialColor(uint8_t index)
{
    const ledHsv_t *color = ledConfigColor(ledConfigSpecialColor(index));
    ledHsv_t black = {0u, 0u, 0u};

    return color != NULL ? *color : black;
}

static bool armedState(void)
{
    return rcOutputIsArmed != NULL && rcOutputIsArmed();
}

static uint16_t activeCount(void)
{
    uint16_t count = ledConfigStripLength();
    uint16_t strip = ledStripLength != NULL ? ledStripLength()
                                            : LED_CONFIG_MAX_STRIP_LENGTH;

    if (count > strip) {
        count = strip;
    }
    if (count > LED_CONFIG_MAX_STRIP_LENGTH) {
        count = LED_CONFIG_MAX_STRIP_LENGTH;
    }
    return count;
}

static void scheduleNext(ledTimer_e timer, uint32_t nowMs, uint32_t intervalMs)
{
    if (intervalMs == 0u) {
        intervalMs = 1u;
    }
    s_nextMs[timer] = nowMs + intervalMs;
}

static bool updateDue(ledTimer_e timer, uint32_t nowMs)
{
    return nowMs >= s_nextMs[timer];
}

static void updateDimensions(void)
{
    int maxX = 0;
    int maxY = 0;

    for (uint16_t i = 0; i < s_count; i++) {
        const ledConfig_t *config = ledConfigGet(i);
        int x;
        int y;

        if (config == NULL) {
            continue;
        }
        x = (int)configX(config);
        y = (int)configY(config);
        if (x > maxX) {
            maxX = x;
        }
        if (y > maxY) {
            maxY = y;
        }
    }
    s_gridWidth = (uint8_t)(maxX + 1);
    s_gridHeight = (uint8_t)(maxY + 1);
    s_northLimit = ((int)s_gridHeight / 2) - 1;
    if (s_northLimit > 0) {
        s_northLimit = 0;
    }
    s_southLimit = ((int)s_gridHeight + 1) / 2;
    s_westLimit = ((int)s_gridWidth / 2) - 1;
    if (s_westLimit > 0) {
        s_westLimit = 0;
    }
    s_eastLimit = ((int)s_gridWidth + 1) / 2;
}

static uint16_t ledQuadrant(uint16_t index)
{
    const ledConfig_t *config = ledConfigGet(index);
    uint16_t quad = 0;
    int x;
    int y;

    if (config == NULL) {
        return QUADRANT_NONE;
    }
    x = (int)configX(config);
    y = (int)configY(config);

    if (y <= s_northLimit) {
        quad |= QUADRANT_NORTH;
    } else if (y >= s_southLimit) {
        quad |= QUADRANT_SOUTH;
    }
    if (x >= s_eastLimit) {
        quad |= QUADRANT_EAST;
    } else if (x <= s_westLimit) {
        quad |= QUADRANT_WEST;
    }

    if ((quad & (QUADRANT_NORTH | QUADRANT_SOUTH)) != 0u &&
        (quad & (QUADRANT_EAST | QUADRANT_WEST)) != 0u) {
        quad |= (uint16_t)(1u << (4u +
                                  ((quad & QUADRANT_SOUTH) != 0u ? 1u : 0u) +
                                  ((quad & QUADRANT_WEST) != 0u ? 2u : 0u)));
    } else {
        quad |= QUADRANT_NOTDIAG;
    }

    if ((quad & (QUADRANT_NORTH | QUADRANT_SOUTH | QUADRANT_EAST |
                 QUADRANT_WEST)) == 0u) {
        quad |= QUADRANT_NONE;
    }
    return quad;
}

static const struct {
    uint8_t direction;
    uint16_t quadrantMask;
} s_directionQuadrantMap[] = {
    {LED_DIR_SOUTH, QUADRANT_SOUTH},
    {LED_DIR_NORTH, QUADRANT_NORTH},
    {LED_DIR_EAST, QUADRANT_EAST},
    {LED_DIR_WEST, QUADRANT_WEST},
    {LED_DIR_DOWN, QUADRANT_NORTH | QUADRANT_SOUTH | QUADRANT_EAST |
                       QUADRANT_WEST | QUADRANT_NONE},
    {LED_DIR_UP, QUADRANT_NORTH | QUADRANT_SOUTH | QUADRANT_EAST |
                     QUADRANT_WEST | QUADRANT_NONE},
};

static bool directionalModeColor(uint16_t index, uint8_t mode, ledHsv_t *out)
{
    const ledConfig_t *config = ledConfigGet(index);
    uint16_t quad;

    if (config == NULL) {
        return false;
    }
    quad = ledQuadrant(index);
    for (size_t i = 0; i < sizeof(s_directionQuadrantMap) /
                               sizeof(s_directionQuadrantMap[0]); i++) {
        uint8_t direction = s_directionQuadrantMap[i].direction;
        uint16_t quadMask = s_directionQuadrantMap[i].quadrantMask;

        if ((config->direction & (uint16_t)(1u << direction)) != 0u &&
            (quad & quadMask) != 0u) {
            const ledHsv_t *color =
                ledConfigColor(ledConfigModeColor(mode, direction));

            if (color != NULL) {
                *out = *color;
                return true;
            }
        }
    }
    return false;
}

/*
 * Local mode rows.  iNav's HEADFREE and MAG rows have no box here; the
 * remaining rows keep iNav's priority order (NAV alt-hold, horizon, angle,
 * then the orientation fallback).
 */
static const struct {
    uint32_t boxMask;
    uint8_t modeRow;
} s_flightModeToLed[] = {
    {(uint32_t)1u << BOXNAVALTHOLD, LED_MODE_BARO},
    {(uint32_t)1u << BOXHORIZON, LED_MODE_HORIZON},
    {(uint32_t)1u << BOXANGLE, LED_MODE_ANGLE},
    {0u, LED_MODE_ORIENTATION},
};

static uint32_t boxMask(void)
{
    return rcModesGetBoxMask != NULL ? rcModesGetBoxMask() : 0u;
}

static int channelUs(uint8_t channel)
{
    const rcChannels_t *rc = fcBridgeGetChannels != NULL
                                 ? fcBridgeGetChannels()
                                 : NULL;

    if (rc == NULL || !rc->valid || channel >= rc->count ||
        channel >= RC_CHANNEL_COUNT) {
        return RC_CHANNEL_MIN_US;
    }
    return (int)rc->us[channel];
}

static uint8_t linkQualityPercent(void)
{
    const rcChannels_t *rc = fcBridgeGetChannels != NULL
                                 ? fcBridgeGetChannels()
                                 : NULL;

    return rc != NULL ? rc->linkQuality : 0u;
}

static int computeScaledThrottle(void)
{
    int us;

    if (!armedState()) {
        return 10;
    }
    us = clampInt(channelUs((uint8_t)(TARGET_THROTTLE_CHANNEL - 1)),
                  RC_CHANNEL_MIN_US, RC_CHANNEL_MAX_US);
    return scaleRange(us, RC_CHANNEL_MIN_US, RC_CHANNEL_MAX_US, 10, 100);
}

static uint16_t wrapHue(int hue)
{
    int wrapped = hue % (LED_EFFECT_HUE_MAX + 1);

    if (wrapped < 0) {
        wrapped += LED_EFFECT_HUE_MAX + 1;
    }
    return (uint16_t)wrapped;
}

static void setPixelHsv(uint16_t index, const ledHsv_t *color)
{
    if (index < s_count) {
        s_hsv[index] = *color;
    }
}

static void applyFunctionHsv(uint8_t function, const ledHsv_t *color)
{
    for (uint16_t i = 0; i < s_count; i++) {
        const ledConfig_t *config = ledConfigGet(i);

        if (config != NULL && (config->function & 0xFFu) == function) {
            setPixelHsv(i, color);
        }
    }
}

static void applyOverlayExact(uint8_t overlay, const ledHsv_t *color)
{
    for (uint16_t i = 0; i < s_count; i++) {
        const ledConfig_t *config = ledConfigGet(i);

        if (config != NULL && (config->overlay & (1u << overlay)) != 0u) {
            setPixelHsv(i, color);
        }
    }
}

static void applyFixedLayers(void)
{
    uint32_t mask = boxMask();

    for (uint16_t i = 0; i < s_count; i++) {
        const ledConfig_t *config = ledConfigGet(i);
        ledHsv_t color;
        uint8_t function;
        int hueOffset = LED_EFFECT_HUE_MAX + 1;

        if (config == NULL) {
            continue;
        }
        color = specialColor(LED_SC_BACKGROUND);
        function = (uint8_t)(config->function & 0xFFu);

        switch (function) {
        case LED_FN_COLOR: {
            const ledHsv_t *configured =
                ledConfigColor((uint8_t)(config->color & 0x0Fu));

            if (configured != NULL) {
                color = *configured;
            }
            break;
        }
        case LED_FN_FLIGHT_MODE:
            for (size_t m = 0; m < sizeof(s_flightModeToLed) /
                                       sizeof(s_flightModeToLed[0]); m++) {
                if (s_flightModeToLed[m].boxMask == 0u ||
                    (mask & s_flightModeToLed[m].boxMask) != 0u) {
                    ledHsv_t directional;

                    if (directionalModeColor(i, s_flightModeToLed[m].modeRow,
                                             &directional)) {
                        color = directional;
                    }
                    break;
                }
            }
            break;
        case LED_FN_ARM_STATE:
            color = specialColor(armedState() ? LED_SC_ARMED
                                              : LED_SC_DISARMED);
            break;
        case LED_FN_BATTERY:
            color.h = 0u;
            color.s = 0u;
            color.v = 255u;
            break;
        case LED_FN_RSSI:
            color.h = 0u;
            color.s = 0u;
            color.v = 255u;
            hueOffset += scaleRange((int)linkQualityPercent(), 0, 100, -30,
                                    120);
            break;
        case LED_FN_CHANNEL: {
            uint8_t channel = (uint8_t)(config->color & 0x0Fu);
            int us;

            color.h = 0u;
            color.s = 0u;
            color.v = 255u;
            us = channel == 0u ? 0 : channelUs((uint8_t)(channel - 1u));
            hueOffset = scaleRange(us, RC_CHANNEL_MIN_US, RC_CHANNEL_MAX_US,
                                   -1, LED_EFFECT_HUE_MAX + 1);
            if (hueOffset < 0) {
                color.h = 0u;
                color.s = 0u;
                color.v = 0u;
            } else if (hueOffset > LED_EFFECT_HUE_MAX) {
                color.h = 0u;
                color.s = 0u;
                color.v = 255u;
            }
            break;
        }
        default:
            break;
        }

        if ((config->overlay & (uint16_t)(1u << LED_OL_THROTTLE)) != 0u) {
            hueOffset += ((s_scaledThrottle - 10) * 4) / 3;
        }
        color.h = wrapHue((int)color.h + hueOffset);
        setPixelHsv(i, &color);
    }
}

static void applyBlinkLayer(bool updateNow, uint32_t nowMs)
{
    static const uint16_t blinkPattern = 0x8005u;
    bool ledOn;

    if (updateNow) {
        s_blinkMask >>= 1;
        if (s_blinkMask <= 1u) {
            s_blinkMask = blinkPattern;
        }
        scheduleNext(LED_TIM_BLINK, nowMs, 100u);
    }

    ledOn = (s_blinkMask & 1u) != 0u;
    for (uint16_t i = 0; i < s_count; i++) {
        const ledConfig_t *config = ledConfigGet(i);
        uint16_t overlay;
        ledHsv_t color;

        if (config == NULL) {
            continue;
        }
        overlay = (uint16_t)(config->overlay & 0xFFu);
        if (ledOn) {
            if ((overlay & (1u << LED_OL_STROBE)) != 0u) {
                color = specialColor(LED_SC_STROBE);
                setPixelHsv(i, &color);
            }
        } else if ((overlay & (1u << LED_OL_BLINK)) != 0u ||
                   ((overlay & (1u << LED_OL_LANDING_FLASH)) != 0u &&
                    s_scaledThrottle < 55 && s_scaledThrottle > 10)) {
            color = specialColor(LED_SC_BLINKBACKGROUND);
            setPixelHsv(i, &color);
        }
    }
}

static int brightnessForLarsonIndex(uint8_t larsonIndex)
{
    static const int larsonLowValue = 8;
    int offset = (int)larsonIndex - (int)s_larson.currentIndex;

    if (offset > 1 || offset < -1) {
        return larsonLowValue;
    }
    if (offset == 0) {
        return s_larson.currentBrightness;
    }
    if (s_larson.direction == offset) {
        return (int)s_larson.currentBrightness - 127;
    }
    return 255 - (int)s_larson.currentBrightness;
}

static void larsonScannerNextStep(int delta)
{
    if (s_larson.currentBrightness > (255 - delta)) {
        s_larson.currentBrightness = 127;
        if (s_larson.currentIndex >= (int8_t)s_larsonCount ||
            s_larson.currentIndex < 0) {
            s_larson.direction = (int8_t)-s_larson.direction;
        }
        s_larson.currentIndex += s_larson.direction;
    } else {
        s_larson.currentBrightness += (uint8_t)delta;
    }
}

static void applyLarsonScannerLayer(bool updateNow, uint32_t nowMs)
{
    uint8_t scannerIndex = 0;

    if (updateNow) {
        larsonScannerNextStep(15);
        scheduleNext(LED_TIM_LARSON, nowMs, 16u);
    }

    for (uint16_t i = 0; i < s_count; i++) {
        const ledConfig_t *config = ledConfigGet(i);

        if (config != NULL &&
            (config->overlay & (uint16_t)(1u << LED_OL_LARSON_SCANNER)) != 0u) {
            ledHsv_t color = s_hsv[i];

            color.v = (uint8_t)brightnessForLarsonIndex(scannerIndex);
            setPixelHsv(i, &color);
            scannerIndex++;
        }
    }
}

static bool batteryState(int *state)
{
    uint8_t value = 0;

    if (isBatteryVoltageConfigured == NULL || !isBatteryVoltageConfigured()) {
        return false;
    }
    if (ledEffectBatteryState == NULL || !ledEffectBatteryState(&value)) {
        return false;
    }
    *state = (int)value;
    return true;
}

static void applyBatteryLayer(bool updateNow, uint32_t nowMs)
{
    int state = 0;
    int timeOffset = 1;

    if (updateNow) {
        if (!batteryState(&state)) {
            scheduleNext(LED_TIM_BATTERY, nowMs, 1000u);
            return;
        }
        switch (state) {
        case 0:
            s_batteryFlash = false;
            timeOffset = 1;
            break;
        case 1:
            timeOffset = 2;
            break;
        default:
            timeOffset = 8;
            break;
        }
        s_batteryFlash = !s_batteryFlash;
        scheduleNext(LED_TIM_BATTERY, nowMs,
                     (uint32_t)(1000 / timeOffset));
    }

    if (!s_batteryFlash) {
        ledHsv_t background = specialColor(LED_SC_BACKGROUND);

        applyFunctionHsv(LED_FN_BATTERY, &background);
    }
}

static void applyRssiLayer(bool updateNow, uint32_t nowMs)
{
    int state;
    int timeOffset = 1;

    if (updateNow) {
        state = (int)linkQualityPercent();

        if (state > 50) {
            s_rssiFlash = false;
            timeOffset = 1;
        } else if (state > 20) {
            timeOffset = 2;
        } else {
            timeOffset = 8;
        }
        s_rssiFlash = !s_rssiFlash;
        scheduleNext(LED_TIM_RSSI, nowMs, (uint32_t)(1000 / timeOffset));
    }

    if (!s_rssiFlash) {
        ledHsv_t background = specialColor(LED_SC_BACKGROUND);

        applyFunctionHsv(LED_FN_RSSI, &background);
    }
}

static bool gpsFunctionPresent(void)
{
    for (uint16_t i = 0; i < s_count; i++) {
        const ledConfig_t *config = ledConfigGet(i);

        if (config != NULL && (config->function & 0xFFu) == LED_FN_GPS) {
            return true;
        }
    }
    return false;
}

static void gpsInactiveNotice(void)
{
    if (s_gpsNoticeDone || !gpsFunctionPresent()) {
        return;
    }
    s_gpsNoticeDone = true;
    if (fcLogPrintf != NULL) {
        fcLogPrintf("led: GPS layer inactive until the GNSS consumers land "
                    "(I5)\n");
    }
}

static void applyGpsLayer(bool updateNow, uint32_t nowMs)
{
    static const uint8_t blinkPauseLength = 4;
    gnssFix_t fix;
    bool haveFix;
    ledHsv_t color;

    if (!LED_EFFECT_GPS_LAYER_ACTIVE) {
        gpsInactiveNotice();
        return;
    }

    haveFix = gnssGetFix != NULL && gnssGetFix(&fix);

    if (updateNow) {
        uint8_t satellites = haveFix ? fix.satellites : 0u;

        if (s_gpsPauseCounter > 0u) {
            s_gpsPauseCounter--;
        } else if (s_gpsFlashCounter >= (uint8_t)(satellites - 1u)) {
            s_gpsFlashCounter = 0;
            s_gpsPauseCounter = blinkPauseLength;
        } else {
            s_gpsFlashCounter++;
            s_gpsPauseCounter = 1;
        }
        scheduleNext(LED_TIM_GPS, nowMs, 400u);
    }

    if (!haveFix || fix.satellites == 0u) {
        color = specialColor(LED_SC_GPSNOSATS);
    } else {
        bool colorOn = s_gpsPauseCounter == 0u;

        if (fix.valid) {
            color = colorOn ? specialColor(LED_SC_GPSLOCKED)
                            : specialColor(LED_SC_BACKGROUND);
        } else {
            color = colorOn ? specialColor(LED_SC_GPSNOLOCK)
                            : specialColor(LED_SC_GPSNOSATS);
        }
    }
    applyFunctionHsv(LED_FN_GPS, &color);
}

static ledHsv_t hsvLiteral(uint16_t h, uint8_t s, uint8_t v)
{
    ledHsv_t color;

    color.h = h;
    color.s = s;
    color.v = v;
    return color;
}

static void applyWarningLayer(bool updateNow, uint32_t nowMs)
{
    if (updateNow) {
        s_warningFlashCounter++;
        s_warningFlashCounter &= 0x0Fu;

        if (s_warningFlashCounter == 0u) {
            s_warningFlags = 0;
            if (failsafeGetState != NULL &&
                failsafeGetState() != FAILSAFE_STATE_OK) {
                s_warningFlags |= (uint8_t)(1u << LED_WARN_FAILSAFE);
            }
        }
        scheduleNext(LED_TIM_WARNING, nowMs, 100u);
    }

    if (s_warningFlags != 0u) {
        bool colorOn = (s_warningFlashCounter % 2u) == 0u;
        uint8_t warningId = (uint8_t)(s_warningFlashCounter / 4u);
        ledHsv_t warning = hsvLiteral(0u, 0u, 0u);
        bool haveColor = false;

        if ((s_warningFlags & (1u << warningId)) != 0u) {
            switch (warningId) {
            case LED_WARN_ARMING_DISABLED:
                warning = colorOn ? hsvLiteral(120u, 0u, 255u)
                                  : hsvLiteral(0u, 0u, 0u);
                haveColor = true;
                break;
            case LED_WARN_LOW_BATTERY:
                warning = colorOn ? hsvLiteral(0u, 0u, 255u)
                                  : hsvLiteral(0u, 0u, 0u);
                haveColor = true;
                break;
            case LED_WARN_FAILSAFE:
                warning = colorOn ? hsvLiteral(60u, 0u, 255u)
                                  : hsvLiteral(240u, 0u, 255u);
                haveColor = true;
                break;
            case LED_WARN_HW_ERROR:
                warning = colorOn ? hsvLiteral(240u, 0u, 255u)
                                  : hsvLiteral(0u, 0u, 0u);
                haveColor = true;
                break;
            default:
                break;
            }
        }
        if (haveColor) {
            applyOverlayExact(LED_OL_WARNING, &warning);
        }
    }
}

static void applyIndicatorLayer(bool updateNow, uint32_t nowMs)
{
    static bool s_flash;
    static const ledHsv_t orange = {30u, 0u, 255u};
    const rcChannels_t *rc = fcBridgeGetChannels != NULL
                                 ? fcBridgeGetChannels()
                                 : NULL;
    bool receiving = rc != NULL && rc->valid;

    /*
     * iNav io/ledstrip.c:674-704: the indicator flashes whenever a receiver
     * signal is present (faster with roll input) and, on airplanes, lights the
     * half of the strip the roll command points at.
     */
    if (updateNow) {
        if (receiving) {
            int roll = rc->count > 0 ? (int)rc->us[0] - 1500 : 0;
            int scale = (roll < 0 ? -roll : roll) + 50;

            if (scale < 50) {
                scale = 50;
            }
            scheduleNext(LED_TIM_INDICATOR, nowMs,
                         (uint32_t)(2500 / scale));
            s_flash = !s_flash;
        } else {
            scheduleNext(LED_TIM_INDICATOR, nowMs, 200u);
            s_flash = false;
        }
    }

    if (!s_flash) {
        return;
    }

    applyOverlayExact(LED_OL_INDICATOR, &orange);
}

static void updateLedCounts(void)
{
    int ringCount = 0;
    int larsonCount = 0;
    int seqLen;

    for (uint16_t i = 0; i < s_count; i++) {
        const ledConfig_t *config = ledConfigGet(i);

        if (config == NULL) {
            continue;
        }
        if ((config->function & 0xFFu) == LED_FN_THRUST_RING) {
            ringCount++;
        }
        if ((config->overlay & (uint16_t)(1u << LED_OL_LARSON_SCANNER)) != 0u) {
            larsonCount++;
        }
    }
    if ((ringCount % 6) == 0) {
        seqLen = 6;
    } else {
        seqLen = ringCount;
        while (seqLen > 6 && (seqLen % 2) == 0) {
            seqLen /= 2;
        }
    }
    s_ringSeqLen = (uint8_t)seqLen;
    s_larsonCount = (uint8_t)larsonCount;
}

static void applyThrustRingLayer(bool updateNow, uint32_t nowMs)
{
    int ledRingIndex = 0;

    if (updateNow) {
        s_rotationPhase = s_rotationPhase > 0u
                              ? (uint8_t)(s_rotationPhase - 1u)
                              : (uint8_t)(s_ringSeqLen - 1u);
        scheduleNext(LED_TIM_RING, nowMs,
                     (uint32_t)(2000 / clampInt(s_scaledThrottle, 10, 100)));
    }

    for (uint16_t i = 0; i < s_count; i++) {
        const ledConfig_t *config = ledConfigGet(i);

        if (config == NULL ||
            (config->function & 0xFFu) != LED_FN_THRUST_RING) {
            continue;
        }

        bool applyColor;
        if (armedState()) {
            applyColor = (uint8_t)((ledRingIndex + (int)s_rotationPhase) %
                                   (int)s_ringSeqLen) < 2u;
        } else {
            applyColor = (ledRingIndex % 2) == 0;
        }
        if (applyColor) {
            const ledHsv_t *ringColor =
                ledConfigColor((uint8_t)(config->color & 0x0Fu));

            if (ringColor != NULL) {
                setPixelHsv(i, ringColor);
            }
        }
        ledRingIndex++;
    }
}

static void applyTimedLayers(uint32_t nowMs)
{
    static void (*const layerTable[LED_TIM_COUNT])(bool, uint32_t) = {
        applyBlinkLayer,
        applyLarsonScannerLayer,
        applyBatteryLayer,
        applyRssiLayer,
        applyGpsLayer,
        applyWarningLayer,
        applyIndicatorLayer,
        applyThrustRingLayer,
    };

    for (size_t timer = 0; timer < LED_TIM_COUNT; timer++) {
        bool updateNow = updateDue((ledTimer_e)timer, nowMs);

        layerTable[timer](updateNow, nowMs);
    }
}

void ledEffectInit(void)
{
    memset(s_hsv, 0, sizeof(s_hsv));
    memset(s_pending, 0, sizeof(s_pending));
    memset(s_sent, 0, sizeof(s_sent));
    memset(s_nextMs, 0, sizeof(s_nextMs));
    s_sentLength = 0;
    s_haveSent = false;
    s_count = 0;
    s_gridWidth = 0;
    s_gridHeight = 0;
    s_northLimit = 0;
    s_southLimit = 0;
    s_westLimit = 0;
    s_eastLimit = 0;
    s_scaledThrottle = 10;
    s_tickCount = 0;
    s_blinkMask = 0;
    s_larson.currentBrightness = 0;
    s_larson.currentIndex = 0;
    s_larson.direction = 1;
    s_batteryFlash = false;
    s_rssiFlash = false;
    s_gpsFlashCounter = 0;
    s_gpsPauseCounter = 0;
    s_gpsNoticeDone = false;
    s_warningFlashCounter = 0;
    s_warningFlags = 0;
    s_indicatorFlash = false;
    s_rotationPhase = 0;
    s_ringSeqLen = 1;
    s_larsonCount = 0;
}

void ledEffectTick(uint32_t nowMs)
{
    uint16_t count;
    bool repaint = (s_tickCount & 1u) == 0u;

    s_tickCount++;

    if (!ledConfigFeatureEnabled() || !repaint) {
        return;
    }

    count = activeCount();
    if (count == 0u || ledStripSetPixel == NULL || ledStripWrite == NULL) {
        return;
    }

    s_count = count;
    updateDimensions();
    updateLedCounts();
    s_scaledThrottle = computeScaledThrottle();

    applyFixedLayers();
    applyTimedLayers(nowMs);

    for (uint16_t i = 0; i < count; i++) {
        ledConfigHsvToRgb(&s_hsv[i], &s_pending[i * 3u],
                          &s_pending[i * 3u + 1u], &s_pending[i * 3u + 2u]);
    }

    if (s_haveSent && s_sentLength == count &&
        memcmp(s_sent, s_pending, (size_t)count * 3u) == 0) {
        return;
    }

    for (uint16_t i = 0; i < count; i++) {
        (void)ledStripSetPixel(i, s_pending[i * 3u],
                               s_pending[i * 3u + 1u],
                               s_pending[i * 3u + 2u]);
    }
    if (!ledStripWrite()) {
        return;
    }
    memcpy(s_sent, s_pending, (size_t)count * 3u);
    s_sentLength = count;
    s_haveSent = true;
}

static int fastA2I(const char *text)
{
    int value = 0;

    while (*text >= '0' && *text <= '9') {
        value = value * 10 + (*text - '0');
        text++;
    }
    return value;
}

static bool parseChunk(const char **cursor, char separator, char *out,
                       size_t outSize)
{
    size_t written = 0;

    while (**cursor != '\0' && **cursor != separator &&
           written + 1u < outSize) {
        out[written++] = **cursor;
        (*cursor)++;
    }
    out[written] = '\0';

    if (**cursor != separator) {
        return false;
    }
    if (separator != '\0') {
        (*cursor)++;
    }
    return true;
}

bool ledEffectParseConfig(uint16_t ledIndex, const char *config)
{
    static const char separators[5] = {',', ':', ':', ':', '\0'};
    char chunk[11];
    const char *cursor = config;
    ledConfig_t parsed;
    int x = 0;
    int y = 0;
    int color = 0;
    int baseFunction = 0;
    int overlayFlags = 0;
    int directionFlags = 0;

    if (config == NULL || ledIndex >= LED_CONFIG_MAX_STRIP_LENGTH) {
        return false;
    }
    memset(&parsed, 0, sizeof(parsed));

    for (size_t state = 0; state < 5u; state++) {
        if (!parseChunk(&cursor, separators[state], chunk, sizeof(chunk))) {
            return false;
        }
        switch (state) {
        case 0:
            x = fastA2I(chunk);
            break;
        case 1:
            y = fastA2I(chunk);
            break;
        case 2:
            for (const char *p = chunk; *p != '\0'; p++) {
                for (uint8_t dir = 0; dir < LED_CONFIG_DIRECTION_COUNT;
                     dir++) {
                    if (s_directionCodes[dir] == *p) {
                        directionFlags |= 1 << dir;
                        break;
                    }
                }
            }
            break;
        case 3:
            for (const char *p = chunk; *p != '\0'; p++) {
                for (uint8_t fn = 0; fn < LED_EFFECT_BASE_FUNCTIONS; fn++) {
                    if (s_baseFunctionCodes[fn] == *p) {
                        baseFunction = (int)fn;
                        break;
                    }
                }
                for (uint8_t ol = 0; ol < LED_EFFECT_OVERLAYS; ol++) {
                    if (s_overlayCodes[ol] == *p) {
                        overlayFlags |= 1 << ol;
                        break;
                    }
                }
            }
            break;
        default:
            color = fastA2I(chunk);
            if (color >= (int)LED_CONFIG_COLOR_COUNT) {
                color = 0;
            }
            break;
        }
    }

    parsed.position = (uint16_t)((((unsigned)x & 0x0Fu) << 4) |
                                 ((unsigned)y & 0x0Fu));
    parsed.function = (uint16_t)baseFunction;
    parsed.overlay = (uint16_t)overlayFlags;
    parsed.color = (uint16_t)color;
    parsed.direction = (uint16_t)directionFlags;
    parsed.params = 0u;
    return ledConfigSet(ledIndex, &parsed);
}

void ledEffectGenerateConfig(const ledConfig_t *config, char *out,
                             size_t outSize)
{
    char directions[LED_CONFIG_DIRECTION_COUNT + 1u];
    char functions[LED_EFFECT_OVERLAYS + 2u];
    size_t directionCount = 0;
    size_t functionCount = 0;
    uint8_t function;

    if (out == NULL || outSize == 0u) {
        return;
    }
    if (config == NULL) {
        out[0] = '\0';
        return;
    }

    for (uint8_t dir = 0; dir < LED_CONFIG_DIRECTION_COUNT; dir++) {
        if ((config->direction & (uint16_t)(1u << dir)) != 0u) {
            directions[directionCount++] = s_directionCodes[dir];
        }
    }
    directions[directionCount] = '\0';

    function = (uint8_t)(config->function & 0xFFu);
    functions[functionCount++] =
        function < LED_EFFECT_BASE_FUNCTIONS ? s_baseFunctionCodes[function]
                                             : s_baseFunctionCodes[0];
    for (uint8_t ol = 0; ol < LED_EFFECT_OVERLAYS; ol++) {
        if ((config->overlay & (uint16_t)(1u << ol)) != 0u) {
            functions[functionCount++] = s_overlayCodes[ol];
        }
    }
    functions[functionCount] = '\0';

    (void)snprintf(out, outSize, "%u,%u:%s:%s:%u", (unsigned)configX(config),
                   (unsigned)configY(config), directions, functions,
                   (unsigned)(config->color & 0x0Fu));
}

static bool parseDecimal(const char *text, int *out)
{
    int value = 0;
    bool any = false;

    for (; *text != '\0'; text++) {
        if (*text < '0' || *text > '9') {
            return false;
        }
        value = value * 10 + (*text - '0');
        any = true;
        if (value > 100000) {
            return false;
        }
    }
    if (!any) {
        return false;
    }
    *out = value;
    return true;
}

bool ledEffectParseColor(uint8_t index, const char *config)
{
    static const int limits[3] = {LED_EFFECT_HUE_MAX, 255, 255};
    char chunk[11];
    const char *cursor = config;
    int values[3];
    ledHsv_t color;

    if (config == NULL) {
        return false;
    }
    for (size_t component = 0; component < 3u; component++) {
        char separator = component < 2u ? ',' : '\0';

        if (!parseChunk(&cursor, separator, chunk, sizeof(chunk)) ||
            !parseDecimal(chunk, &values[component]) ||
            values[component] > limits[component]) {
            return false;
        }
    }
    if (*cursor != '\0') {
        return false;
    }

    color.h = (uint16_t)values[0];
    color.s = (uint8_t)values[1];
    color.v = (uint8_t)values[2];
    return ledConfigSetColor(index, &color);
}
