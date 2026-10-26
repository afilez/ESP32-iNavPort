/*
 * M1 - attitude math helpers built on F1.
 *
 * Centidegree wrapping, a one-pole low pass and a slew-rate limiter. All
 * state is caller-owned; no libm, no floating point.
 */
#pragma once

#include <stdint.h>

#include "fixed.h"

/* Result in [-18000, 18000). Total for any int32 input. */
int32_t cdegWrap180(int32_t cdeg);

/* Result in [0, 35999]. Total for any int32 input. */
int32_t cdegWrap360(int32_t cdeg);

/*
 * One-pole low pass: state + alpha * (input - state). alpha is a Q15 ratio,
 * clamped to [0, 32767]; 32767 passes the input through. The result
 * saturates to the q15 range.
 */
q15_t q15Lpf(q15_t state, q15_t input, q15_t alpha);

/*
 * Slew-rate limiter: move prev towards target by at most maxDelta, preserving
 * direction. A negative maxDelta is treated as zero; the result saturates to
 * the q15 range.
 */
q15_t q15RateLimit(q15_t prev, q15_t target, q15_t maxDelta);
