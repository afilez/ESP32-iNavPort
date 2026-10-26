/*
 * Onboard WS2812 status LED.
 *
 * Maps a runtime flight-controller state to one RGB colour, scaled by a
 * brightness setting. Exactly one LED on the board's LED DIN pin; there is
 * no strip length, chaining or animation support.
 *
 * Colour table (full brightness):
 *   BOOT         blue      0,   0, 255
 *   DISARMED     green     0, 255,   0
 *   ARMED        red     255,   0,   0
 *   FAILSAFE     yellow  255, 255,   0
 *   CALIBRATING  cyan      0, 255, 255
 *   NO_FIX       magenta 255,   0, 255
 *   ERROR        white   255, 255, 255
 *
 * Integer arithmetic only, no heap allocation. `statusLedUpdate()` is meant
 * to be called from a low-rate task and only writes when the GRB value
 * changes.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifndef STATUS_LED_GPIO
#define STATUS_LED_GPIO 8
#endif

typedef enum {
    STATUS_LED_BOOT = 0,
    STATUS_LED_DISARMED,
    STATUS_LED_ARMED,
    STATUS_LED_FAILSAFE,
    STATUS_LED_CALIBRATING,
    STATUS_LED_NO_FIX,
    STATUS_LED_ERROR,
    STATUS_LED_STATE_COUNT
} statusLedState_t;

/* Initialise the LED backend. On failure every later call is a no-op until
 * a successful retry. The LED is not written here; call statusLedUpdate(). */
bool statusLedInit(void);

/* Select the state whose colour is shown at the next update. Out-of-range
 * values are ignored. */
void statusLedSetState(statusLedState_t state);

/* Global brightness 0..255; scales each RGB channel. */
void statusLedSetBrightness(uint8_t brightness);

/* Disabled forces the LED off (0,0,0) at the next update. */
void statusLedSetEnabled(bool enabled);

/* Push the current colour to the LED when it differs from the last written
 * value. No-op before a successful init. */
void statusLedUpdate(void);
