/*
 * WS2812 strip driver.
 *
 * Owns a 128-pixel static frame buffer, encodes it as GRB or RGB at the
 * configured order and forwards it to the platform HAL as one RMT frame. The onboard status LED is pixel 0 of the same DIN
 * net, so length 1 is a valid strip. Integer-only, no heap allocation.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#define LED_STRIP_MAX_PIXELS 128

/* Initialise the data pin and set the active strip length (1..128).
 * Length 0 or above LED_STRIP_MAX_PIXELS returns false and leaves the
 * previous state untouched. A HAL init failure also returns false. */
bool ledStripInit(uint8_t gpio, uint16_t length);

/* Active strip length; 1 before the first successful init. */
uint16_t ledStripLength(void);

/* True after a successful ledStripInit(). */
bool ledStripReady(void);

/* Store one pixel in the frame buffer. `index` must be below the active
 * length; out-of-range indexes return false. */
bool ledStripSetPixel(uint16_t index, uint8_t r, uint8_t g, uint8_t b);

/* Set every active pixel to one colour. */
void ledStripSetAll(uint8_t r, uint8_t g, uint8_t b);

/* Send the frame buffer as a single frame. Returns false before a
 * successful init or when the HAL rejects or times out the transfer. */
bool ledStripWrite(void);

/* Release the data pin and mark the strip inactive. Safe to call twice. */
void ledStripDeinit(void);

/*
 * Select the wire colour order. false (the reset default) emits GRB, true
 * emits RGB, matching the Cleanflight/iNav LED format lookup
 * (cleanflight cli/settings.c:358-360). The buffer stores logical R, G, B
 * either way.
 */
void ledStripSetColorOrder(bool rgb);
