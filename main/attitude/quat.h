/*
 * M2 - Q30 unit quaternion attitude.
 *
 * q = (w, x, y, z) rotates a body-frame vector into the earth frame.
 * Identity is level, nose north; body axes are x forward, y right, z down.
 *
 * All arithmetic goes through F1 (main/math/fixed.h); this module owns no
 * fixed-point operator.
 */
#pragma once

#include <stdint.h>

#include "fixed.h"

typedef struct {
    q30_t w, x, y, z;
} quat_t;

void quatIdentity(quat_t *q);
void quatNormalize(quat_t *q);
void quatRotate(const quat_t *q, const q15_t v[3], q15_t out[3]);
/* Earth frame -> body frame: R(q)^-1 v, the inverse of quatRotate(). */
void quatRotateInverse(const quat_t *q, const q15_t v[3], q15_t out[3]);

/* int32 counterparts used by the normalized MAG path.  The rotation matrix is
 * built in Q30 and applied with int64 accumulation; the Q30->int32 shift
 * rounds half up and the result saturates to int32. */
void quatRotateI32(const quat_t *q, const int32_t v[3], int32_t out[3]);
void quatRotateInverseI32(const quat_t *q, const int32_t v[3], int32_t out[3]);
void quatIntegrate(const quat_t *q, const q15_t gyroDps[3], uint32_t dtUs,
                   quat_t *out);
void quatFromEuler(int32_t rollCdeg, int32_t pitchCdeg, int32_t yawCdeg,
                   quat_t *q);
void quatToEuler(const quat_t *q, int32_t *rollCdeg, int32_t *pitchCdeg,
                 int32_t *yawCdeg);
