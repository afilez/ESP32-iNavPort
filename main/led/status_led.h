/*
 * Discrete single-colour status LED.
 *
 * One plain GPIO output, on or off; there is no colour and no dimming. A
 * runtime flight-controller state selects one of seven time patterns, driven
 * by a caller-supplied millisecond clock:
 *
 *   BOOT         200 ms on, then off
 *   DISARMED     off
 *   ARMED        steady on
 *   FAILSAFE     100 ms on / 100 ms off
 *   CALIBRATING  500 ms on / 500 ms off
 *   NO_FIX       two 100 ms pulses, 500 ms off between pulses
 *   ERROR        three 100 ms pulses, 500 ms off between pulses
 *
 * The caller owns the time base so the host tests can inject milliseconds.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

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

/* Initialise the GPIO backend for `pin`. A negative pin means the target has
 * no status LED: the call returns false and permanently disables every write.
 * A backend failure for a non-negative pin leaves the LED dark but is retried
 * by statusLedTick(), so a transient init error is not sticky. The LED is not
 * written here; the first statusLedTick() drives it. */
bool statusLedInit(int8_t pin);

/* Release the GPIO backend and clear the initialised/write state so ticks are
 * a no-op until the next successful init. Safe to call repeatedly. */
void statusLedDeinit(void);

/* Candidate output-model feature gate for the status LED resource. */
bool statusLedApplyCandidateFeature(void);
bool statusLedSetFeatureEnabled(bool enabled);

/* Select the pattern. Out-of-range values are ignored. */
void statusLedSetState(statusLedState_t state);

/* Boolean threshold for a single-colour part: 0 turns the LED off, any
 * non-zero value restores the pattern. */
void statusLedSetBrightness(uint8_t brightness);

/* Disabled forces the LED off regardless of the pattern. */
void statusLedSetEnabled(bool enabled);

/* Advance the pattern to `nowMs` on the caller's millisecond clock. Writes the
 * GPIO only when the desired on/off level differs from the last one written,
 * so a 10 Hz call site does not rewrite the pin. No-op before a successful
 * init. */
void statusLedTick(uint32_t nowMs);
