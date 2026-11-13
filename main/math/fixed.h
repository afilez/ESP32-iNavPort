/*
 * Fixed-point core: the single numerical entry point of the flight
 * controller.
 *
 * Types:
 *   q15_t   normalized ratio, [-1, 1)
 *   q16_t   Q16.16
 *   q30_t   Q1.30
 *   rad_t   Q16.16 radians
 *
 * No other module implements fixed-point arithmetic and no caller includes
 * libfixmath directly.
 */
#pragma once

#include <stdint.h>

#include "units.h"

typedef int16_t q15_t;
typedef int32_t q16_t;
typedef int32_t q30_t;
typedef int32_t rad_t;

/* Same-format arithmetic. */
q15_t q15Mul(q15_t a, q15_t b);
q15_t q15Mac(q15_t acc, q15_t a, q15_t b);
q15_t q15Div(q15_t a, q15_t b);
q16_t q16Mul(q16_t a, q16_t b);
q16_t q16Div(q16_t a, q16_t b);
q30_t q30Mul(q30_t a, q30_t b);
q30_t q30Div(q30_t a, q30_t b);

/* Mixed format, explicit names, no implicit promotion. */
q30_t q30MulQ16(q30_t a, q16_t b);
q30_t q30MulQ15(q30_t a, q15_t b);
q16_t q16MulQ15(q16_t a, q15_t b);
q15_t q15FromRat(int32_t num, int32_t den);

/* Clamp and magnitude. */
q15_t q15Clamp(q15_t v, q15_t lo, q15_t hi);
q16_t q16Clamp(q16_t v, q16_t lo, q16_t hi);
q30_t q30Clamp(q30_t v, q30_t lo, q30_t hi);
q15_t q15Abs(q15_t v);
q30_t q30Abs(q30_t v);

/* Roots, one per domain. */
q15_t q15Sqrt(q15_t x);
q16_t q16Sqrt(q16_t x);
q30_t q30SqrtFromSq(uint64_t sq);
int32_t sqrtI64(int64_t x);

/* Radian boundary. */
void radSinCos(rad_t angle, q15_t *s, q15_t *c);
/* Same angle, full Q1.30 result for coefficient construction. */
void radSinCosQ30(rad_t angle, int32_t *s, int32_t *c);
rad_t radAtan2(q15_t y, q15_t x);
rad_t radWrapPi(rad_t angle);
rad_t cdegToRad(int32_t cdeg);
int32_t radToCdeg(rad_t angle);

/* Composition. */
void q30Normalize(q30_t *w, q30_t *x, q30_t *y, q30_t *z);
int32_t q30ToRollCdeg(q30_t w, q30_t x, q30_t y, q30_t z);
int32_t q30ToPitchCdeg(q30_t w, q30_t x, q30_t y, q30_t z);
int32_t q30ToYawCdeg(q30_t w, q30_t x, q30_t y, q30_t z);
