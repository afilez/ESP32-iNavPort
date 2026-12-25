/*
 * Plain GPIO LED Hardware Abstraction Layer.
 *
 * A single-colour discrete LED driven by one push-pull GPIO: no WS2812
 * coding, no PWM, no dimming. Only the on/off level is controllable.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Configure `pin` as a push-pull output, initially off. A negative pin means
 * "no status LED on this target": the call returns false and the caller
 * disables its writes. Returns false on any backend failure. */
bool halGpioLedInit(int8_t pin);

/* Drive the configured output. No-op when init has not succeeded. */
void halGpioLedWrite(bool on);

/* Release the configured output and reset the pin so PWM can claim it.
 * Safe to call repeatedly and when init never succeeded. */
void halGpioLedDeinit(void);
