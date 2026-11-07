/*
 * M2 - Q30 quaternion implementation.
 *
 * The rotation and integration formulas are the standard unit-quaternion
 * forms; every product goes through F1 so the single fixed-point
 * implementation rule holds.
 *
 * Integration follows q' = q + 0.5 * q (x) (0, omega) * dt. The 0.5 * dt
 * scale is kept in Q16 and applied after the q15 gyro ratio, so the per-step
 * rounding does not accumulate.
 */
#include "quat.h"

#include <limits.h>

#include "units.h"

static int32_t satQ30(int64_t v)
{
    if (v > INT32_MAX) {
        return INT32_MAX;
    }
    if (v < INT32_MIN) {
        return INT32_MIN;
    }
    return (int32_t)v;
}

static q15_t satQ15(int64_t v)
{
    if (v > INT16_MAX) {
        return INT16_MAX;
    }
    if (v < INT16_MIN) {
        return INT16_MIN;
    }
    return (q15_t)v;
}

void quatIdentity(quat_t *q)
{
    q->w = Q30_ONE;
    q->x = 0;
    q->y = 0;
    q->z = 0;
}

void quatNormalize(quat_t *q)
{
    q30Normalize(&q->w, &q->x, &q->y, &q->z);
}

void quatRotate(const quat_t *q, const q15_t v[3], q15_t out[3])
{
    q30_t w = q->w;
    q30_t x = q->x;
    q30_t y = q->y;
    q30_t z = q->z;
    q30_t vx = v[0] * Q15_ONE;
    q30_t vy = v[1] * Q15_ONE;
    q30_t vz = v[2] * Q15_ONE;
    q30_t tx;
    q30_t ty;
    q30_t tz;
    int64_t rx;
    int64_t ry;
    int64_t rz;

    tx = satQ30(2 * ((int64_t)q30MulQ15(y, v[2]) - q30MulQ15(z, v[1])));
    ty = satQ30(2 * ((int64_t)q30MulQ15(z, v[0]) - q30MulQ15(x, v[2])));
    tz = satQ30(2 * ((int64_t)q30MulQ15(x, v[1]) - q30MulQ15(y, v[0])));

    rx = (int64_t)vx + q30Mul(w, tx) + q30Mul(y, tz) - q30Mul(z, ty);
    ry = (int64_t)vy + q30Mul(w, ty) + q30Mul(z, tx) - q30Mul(x, tz);
    rz = (int64_t)vz + q30Mul(w, tz) + q30Mul(x, ty) - q30Mul(y, tx);

    out[0] = satQ15((rx + (1 << 14)) >> 15);
    out[1] = satQ15((ry + (1 << 14)) >> 15);
    out[2] = satQ15((rz + (1 << 14)) >> 15);
}

void quatIntegrate(const quat_t *q, const q15_t gyroDps[3], uint32_t dtUs,
                   quat_t *out)
{
    int64_t scaleNum;
    q16_t m;
    q30_t px;
    q30_t py;
    q30_t pz;
    q30_t wx;
    q30_t wy;
    q30_t wz;
    int64_t dw;
    int64_t dx;
    int64_t dy;
    int64_t dz;

    if (dtUs == 0 || dtUs > 50000) {
        *out = *q;
        return;
    }

    scaleNum = (int64_t)GYRO_FS_DPS * (int64_t)DEG_TO_RAD_Q16 * (int64_t)dtUs;
    m = (q16_t)((scaleNum + 1000000) / 2000000);

    px = q30MulQ15(q->x, gyroDps[0]);
    py = q30MulQ15(q->y, gyroDps[1]);
    pz = q30MulQ15(q->z, gyroDps[2]);
    wx = q30MulQ15(q->w, gyroDps[0]);
    wy = q30MulQ15(q->w, gyroDps[1]);
    wz = q30MulQ15(q->w, gyroDps[2]);

    dw = -((int64_t)q30MulQ16(px, m) + q30MulQ16(py, m) +
           q30MulQ16(pz, m));
    dx = (int64_t)q30MulQ16(wx, m) +
         q30MulQ16(q30MulQ15(q->y, gyroDps[2]), m) -
         q30MulQ16(q30MulQ15(q->z, gyroDps[1]), m);
    dy = (int64_t)q30MulQ16(wy, m) +
         q30MulQ16(q30MulQ15(q->z, gyroDps[0]), m) -
         q30MulQ16(q30MulQ15(q->x, gyroDps[2]), m);
    dz = (int64_t)q30MulQ16(wz, m) +
         q30MulQ16(q30MulQ15(q->x, gyroDps[1]), m) -
         q30MulQ16(q30MulQ15(q->y, gyroDps[0]), m);

    out->w = satQ30((int64_t)q->w + dw);
    out->x = satQ30((int64_t)q->x + dx);
    out->y = satQ30((int64_t)q->y + dy);
    out->z = satQ30((int64_t)q->z + dz);
}

void quatFromEuler(int32_t rollCdeg, int32_t pitchCdeg, int32_t yawCdeg,
                   quat_t *q)
{
    q15_t sr, cr, sp, cp, sy, cy;
    q30_t qsr, qcr, qsp, qcp, qsy, qcy;

    radSinCos(cdegToRad(rollCdeg / 2), &sr, &cr);
    radSinCos(cdegToRad(pitchCdeg / 2), &sp, &cp);
    radSinCos(cdegToRad(yawCdeg / 2), &sy, &cy);

    qsr = (q30_t)((int64_t)sr << 15);
    qcr = (q30_t)((int64_t)cr << 15);
    qsp = (q30_t)((int64_t)sp << 15);
    qcp = (q30_t)((int64_t)cp << 15);
    qsy = (q30_t)((int64_t)sy << 15);
    qcy = (q30_t)((int64_t)cy << 15);

    q->w = satQ30((int64_t)q30Mul(q30Mul(qcr, qcp), qcy) +
                  q30Mul(q30Mul(qsr, qsp), qsy));
    q->x = satQ30((int64_t)q30Mul(q30Mul(qsr, qcp), qcy) -
                  q30Mul(q30Mul(qcr, qsp), qsy));
    q->y = satQ30((int64_t)q30Mul(q30Mul(qcr, qsp), qcy) +
                  q30Mul(q30Mul(qsr, qcp), qsy));
    q->z = satQ30((int64_t)q30Mul(q30Mul(qcr, qcp), qsy) -
                  q30Mul(q30Mul(qsr, qsp), qcy));

    quatNormalize(q);
}

void quatToEuler(const quat_t *q, int32_t *rollCdeg, int32_t *pitchCdeg,
                 int32_t *yawCdeg)
{
    int32_t roll = q30ToRollCdeg(q->w, q->x, q->y, q->z);
    int32_t pitch = q30ToPitchCdeg(q->w, q->x, q->y, q->z);
    int32_t yaw = q30ToYawCdeg(q->w, q->x, q->y, q->z);

    if (roll > 18000) {
        roll -= 36000;
    } else if (roll < -18000) {
        roll += 36000;
    }

    if (pitch > 8999) {
        pitch = 8999;
    } else if (pitch < -8999) {
        pitch = -8999;
    }

    yaw %= 36000;
    if (yaw < 0) {
        yaw += 36000;
    }

    *rollCdeg = roll;
    *pitchCdeg = pitch;
    *yawCdeg = yaw;
}
