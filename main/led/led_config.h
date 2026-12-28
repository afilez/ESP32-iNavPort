/*
 * iNav-compatible LED strip configuration.
 *
 * Mirrors PG_LED_STRIP_CONFIG (tools/reference/inav-7.1.0-rc1/src/main/io/ledstrip.h:135-157,
 * PG id 27, version 1) in RAM: 128 ledConfig_t records, 16 HSV colours,
 * six mode-colour rows, nine special-colour indexes and the visual-beeper
 * flag.  The flag and the project strip length live in the C1 parameter
 * table; the arrays are persisted as their own C2 block.
 *
 * The effect engine lives in led_effect.c; this module stays the
 * configuration model and the HSV->RGB conversion both use.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* tools/reference/inav-7.1.0-rc1/src/main/io/ledstrip.h:24-30, 35-40. */
#define LED_CONFIG_MAX_STRIP_LENGTH    128u
#define LED_CONFIG_COLOR_COUNT          16u
#define LED_CONFIG_MODE_COUNT            6u
#define LED_CONFIG_DIRECTION_COUNT       6u
#define LED_CONFIG_SPECIAL_COLOR_COUNT   9u
/* ledModeIndex_e LED_SPECIAL follows the six modes (ledstrip.h:78-82). */
#define LED_CONFIG_SPECIAL_MODE LED_CONFIG_MODE_COUNT

/* Bit widths of the packed ledConfig_t (ledstrip.h:35-40). */
#define LED_CONFIG_POSITION_BITS     8u
#define LED_CONFIG_FUNCTION_BITS     8u
#define LED_CONFIG_OVERLAY_BITS      8u
#define LED_CONFIG_COLOR_BITS        4u
#define LED_CONFIG_DIRECTION_BITS    6u
#define LED_CONFIG_PARAMS_BITS       6u

/* MSP wire sizes: legacy uint32 and iNav's 5-byte packed struct. */
#define LED_CONFIG_LEGACY_SIZE  4u
#define LED_CONFIG_EX_SIZE      5u
#define LED_CONFIG_COLOR_SIZE   4u

/* One hsvColor_t: {h u16, s u8, v u8}, little endian on the wire. */
typedef struct {
    uint16_t h;
    uint8_t s;
    uint8_t v;
} ledHsv_t;

/*
 * One ledConfig_t.  Fields are stored unpacked; encode/decode converts to the
 * 40-bit iNav layout, so no compiler bitfield rules leak out.
 */
typedef struct {
    uint16_t position;
    uint16_t function;
    uint16_t overlay;
    uint16_t color;
    uint16_t direction;
    uint16_t params;
} ledConfig_t;

/*
 * Persisted block, iNav PG order:
 *   128 x 5-byte packed config, 16 x 4-byte HSV, 6 x 6 mode indexes,
 *   9 special indexes, 1 visual-beeper byte.
 */
#define LED_CONFIG_BLOB_SIZE                                                  \
    (LED_CONFIG_MAX_STRIP_LENGTH * LED_CONFIG_EX_SIZE +                        \
     LED_CONFIG_COLOR_COUNT * LED_CONFIG_COLOR_SIZE +                          \
     LED_CONFIG_MODE_COUNT * LED_CONFIG_DIRECTION_COUNT +                      \
     LED_CONFIG_SPECIAL_COLOR_COUNT + 1u)

/* Reset every array to pgResetFn_ledStripConfig() (io/ledstrip.c:145-158). */
void ledConfigInit(void);

/*
 * C1-backed scalar accessors.  ledstrip_length is a read-only mirror derived from the configuration
 * (Betaflight name, iNav 7.1.0-RC1 keeps the length compile-time); feature_led_strip
 * replaces iNav's featureConfig bit 16; ledstrip_visual_beeper is the only
 * PG_LED_STRIP_CONFIG setting iNav 7.1.0-RC1 still exposes
 * (src/main/fc/settings.yaml:3101-3108).
 */
uint16_t ledConfigStripLength(void);
bool ledConfigFeatureEnabled(void);
int8_t ledConfigActiveStripPin(void);
void ledConfigBootSnapshotCapture(void);
bool ledConfigSetFeatureEnabled(bool enabled);
bool ledConfigVisualBeeper(void);
bool ledConfigSetVisualBeeper(bool enabled);

/*
 * Select the WS2812 data pin. The target owns the pin; the default is GPIO8,
 * so a host or a target that never calls this keeps the pre-H1 behaviour.
 * Must be called before ledConfigApplyStrip() runs.
 */
void ledConfigSetStripPin(int8_t pin);


/*
 * Re-init the driver to the stored length when the feature is enabled.  Does
 * nothing while armed; returns true when the strip already matches or the
 * re-init succeeded.
 */
bool ledConfigApplyStrip(void);
/*
 * Paint every configured pixel from its base function and colour, then send
 * the frame.  This is the minimal iNav LED engine subset: fixed colour,
 * arm-state and mode-colour selection; overlays are not animated.
 */
void ledConfigRender(void);
bool ledConfigStripWrite(void);

/*
 * iNav hsvColor_t -> WS2812 RGB, integer-only (common/color.c
 * hsv2rgbToRGB).  Shared with the effect engine so there is exactly one
 * conversion in the tree.
 */
void ledConfigHsvToRgb(const ledHsv_t *hsv, uint8_t *r, uint8_t *g, uint8_t *b);

/* Index-checked array accessors. */
const ledConfig_t *ledConfigGet(uint16_t index);
bool ledConfigSet(uint16_t index, const ledConfig_t *config);
const ledHsv_t *ledConfigColor(uint8_t index);
bool ledConfigSetColor(uint8_t index, const ledHsv_t *color);
uint8_t ledConfigModeColor(uint8_t mode, uint8_t index);
bool ledConfigSetModeColor(uint8_t mode, uint8_t index, uint8_t color);
uint8_t ledConfigSpecialColor(uint8_t index);
bool ledConfigSetSpecialColor(uint8_t index, uint8_t color);

/* iNav legacy uint32 view used by MSP 48/49 (fc_msp.c:1079-1097, 2898-2919). */
uint32_t ledConfigEncodeLegacy(const ledConfig_t *config);
void ledConfigDecodeLegacy(ledConfig_t *config, uint32_t legacy);

/* iNav packed 5-byte view used by MSP 0x2048/0x2049 (fc_msp.c:1099-1105). */
void ledConfigEncodeEx(const ledConfig_t *config, uint8_t out[LED_CONFIG_EX_SIZE]);
bool ledConfigDecodeEx(ledConfig_t *config, const uint8_t in[LED_CONFIG_EX_SIZE]);

/*
 * Storage block.  Blob writes LED_CONFIG_BLOB_SIZE bytes and returns that
 * count, or 0 when the buffer is too small.  Load accepts exactly that size,
 * otherwise resets every array to its default and returns false.
 */
size_t ledConfigStorageBlob(uint8_t *out, size_t capacity);
bool ledConfigStorageLoad(const uint8_t *in, size_t length);
