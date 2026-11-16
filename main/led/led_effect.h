/*
 * iNav LED effect engine and LED CLI codec.
 *
 * Provenance: iNav 7.1.0-RC1 src/main/io/ledstrip.c (code tables and their order,
 * applyLed*Layer, parseLedStripConfig, generateLedConfig, parseColor).
 * led_strip.c owns the 128-pixel frame buffer and the WS2812 output;
 * led_config.c owns the stored configuration.  This module renders the iNav
 * layer set into that frame and implements the CLI codec.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "led_config.h"

/* Clear render-time state; call once before the first tick. */
void ledEffectInit(void);

/*
 * Render one frame from the 10 Hz housekeeping slot.  Repaints on every other
 * call (5 Hz, the WS2812 write takes ~3.8 ms for 128 pixels) and skips the
 * transfer when the computed frame is byte-identical to the last one sent.
 */
void ledEffectTick(uint32_t nowMs);

/* iNav parseLedStripConfig(): five chunks, separators {',', ':', ':', ':', 0}. */
bool ledEffectParseConfig(uint16_t ledIndex, const char *config);

/* iNav generateLedConfig(): "<x>,<y>:<directions>:<function>:<color>". */
void ledEffectGenerateConfig(const ledConfig_t *config, char *out,
                             size_t outSize);

/* iNav parseColor(): "<h>,<s>,<v>", h<=359, s<=255, v<=255. */
bool ledEffectParseColor(uint8_t index, const char *config);
