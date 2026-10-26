/*
 * T4 - floating-point reference helpers.
 *
 * Test-only. This file and float_ref.c must never be linked into firmware.
 * All arithmetic is IEEE-754 binary64 so fixed-point results can be compared
 * against an implementation that never saturates.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Fixed-point <-> double conversions. The FromDouble variants round to the
 * nearest representable value and saturate at the destination range. */
double floatRefQ15(int16_t v);
double floatRefQ16(int32_t v);
double floatRefQ30(int32_t v);
int16_t floatRefQ15FromDouble(double v);
int32_t floatRefQ16FromDouble(double v);
int32_t floatRefQ30FromDouble(double v);

double floatRefRound(double v);
double floatRefClamp(double v, double lo, double hi);

/* Angle conversions. */
double floatRefDegToRad(double deg);
double floatRefRadToDeg(double rad);
double floatRefCdegToRad(int32_t cdeg);
double floatRefRadToCdeg(double rad);

/* Wrap to [-pi, pi) and [-180, 180); difference helpers return the shortest
 * absolute distance across the seam. */
double floatRefWrapPi(double rad);
double floatRefWrapDeg(double deg);
double floatRefWrapDiffRad(double a, double b);
double floatRefWrapDiffDeg(double a, double b);
double floatRefWrapDiffCdeg(double a, double b);

/* Tolerance comparison. */
double floatRefDiff(double got, double want);
bool floatRefNear(double got, double want, double tol);

/* First-order low pass: state + alpha * (input - state), alpha in [0, 1].
 * Matches the M1 q15Lpf update rule without fixed-point rounding. */
double floatRefLpf(double state, double input, double alpha);

/* Quaternion reference, q = (w, x, y, z), body -> earth, identity level. */
void quatRefIdentity(double q[4]);
void quatRefNormalize(double q[4]);
void quatRefFromEulerDeg(double q[4], double rollDeg, double pitchDeg,
                         double yawDeg);
void quatRefIntegrate(double q[4], const double gyroDps[3], double dt);
void quatRefToEulerDeg(const double q[4], double *rollDeg, double *pitchDeg,
                       double *yawDeg);

/* Equirectangular position projection in metres relative to an origin.
 * Earth radius is the N3 mean radius 6371000 m. */
double floatRefNorthM(double latE7, double originLatE7);
double floatRefEastM(double lonE7, double originLonE7, double originLatE7);
