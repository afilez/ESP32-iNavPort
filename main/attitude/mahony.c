/*
 * M3 - Mahony complementary filter implementation.
 *
 * One update: reject an untrustworthy sample, low pass the unit gravity
 * direction, build the gravity error a x v, feed the proportional and integral
 * terms into the gyro and integrate the quaternion. Every product and clamp
 * uses F1; the one-pole filter comes from M1 attitude_math.
 */
#include "mahony.h"

#include <limits.h>
#include <stdbool.h>
#include <stddef.h>

#include "attitude_math.h"
#include "units.h"

#define DT_MAX_US 50000U
#define INTEGRAL_LIMIT ((int64_t)MAHONY_INTEGRAL_LIMIT_DPS * Q16_ONE)
#define MAG_INTEGRAL_LIMIT ((int64_t)MAHONY_MAG_INTEGRAL_LIMIT_Q16)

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

static q30_t satQ30(int64_t v)
{
    if (v > INT32_MAX) {
        return INT32_MAX;
    }
    if (v < INT32_MIN) {
        return INT32_MIN;
    }
    return (q30_t)v;
}

static void gravityBody(const quat_t *q, q30_t v[3])
{
    v[0] = satQ30(2 * ((int64_t)q30Mul(q->x, q->z) -
                       q30Mul(q->w, q->y)));
    v[1] = satQ30(2 * ((int64_t)q30Mul(q->w, q->x) +
                       q30Mul(q->y, q->z)));
    v[2] = satQ30((int64_t)q30Mul(q->w, q->w) -
                  q30Mul(q->x, q->x) -
                  q30Mul(q->y, q->y) +
                  q30Mul(q->z, q->z));
}

static q15_t proportionalCorrection(q30_t error, q16_t kp)
{
    q30_t scaled = q30MulQ16(error, kp);

    return satQ15(((int64_t)scaled + (1 << 14)) >> 15);
}

static q15_t magProportional(q15_t error, q16_t kp)
{
    return satQ15(((int64_t)error * kp + (1 << 15)) >> 16);
}

static void addIntegral(q16_t *integral, q16_t term, int64_t limit)
{
    int64_t next = (int64_t)*integral + term;

    if (next > limit) {
        next = limit;
    } else if (next < -limit) {
        next = -limit;
    }
    *integral = (q16_t)next;
}

/*
 * iNav flight/imu.c:378-399.  Rotate the body-field sample into the earth
 * frame with the current orientation, drop the vertical component, normalize
 * and cross it with the corrected magnetic north reference.  The resulting
 * earth-frame error is rotated back into the body frame for the gyro
 * correction.
 */
static bool magBodyError(const mahonyState_t *s, const quat_t *q,
                         const int32_t mag[3], q15_t err[3])
{
    int32_t ef[3];
    q15_t unit[3];
    q15_t errEf[3];
    int64_t horizontalSq;
    int64_t cross;
    int32_t norm;

    quatRotateI32(q, mag, ef);
    horizontalSq = (int64_t)ef[0] * ef[0] + (int64_t)ef[1] * ef[1];
    if (horizontalSq == 0) {
        return false;
    }

    /* Normalize the horizontal direction in int64; no per-axis int16 clamp is
     * applied to the incoming normalized sample. */
    norm = sqrtI64(horizontalSq);
    unit[0] = q15FromRat(ef[0], norm);
    unit[1] = q15FromRat(ef[1], norm);
    unit[2] = 0;

    errEf[0] = 0;
    errEf[1] = 0;
    if (s->magNorthX == INT16_MAX && s->magNorthY == 0) {
        /* The Q15 unity reference saturates at 32767.  Keep the zero-
         * declination path exactly equal to the old fixed -unit.y error. */
        errEf[2] = satQ15(-(int64_t)unit[1]);
    } else {
        cross = (int64_t)unit[0] * s->magNorthY -
                (int64_t)unit[1] * s->magNorthX;
        if (cross >= 0) {
            errEf[2] = satQ15((cross + (1 << 14)) >> 15);
        } else {
            errEf[2] = satQ15(-(((-cross) + (1 << 14)) >> 15));
        }
    }

    quatRotateInverse(q, errEf, err);
    return true;
}

void mahonySetMagDeclination(mahonyState_t *s, int32_t declinationCdeg)
{
    int32_t deg;
    int32_t min;
    int64_t milliDeg;
    int64_t milliRad;
    q15_t northSin;
    q15_t northCos;

    if (s == NULL) {
        return;
    }

    /* iNav flight/imu.c:182-193: deg + min/60, then imuSetMagneticDeclination
     * negates it before building (cos, sin, 0). */
    deg = declinationCdeg / 100;
    min = declinationCdeg % 100;
    milliDeg = (int64_t)deg * 1000 + ((int64_t)min * 1000) / 60;
    milliRad = -milliDeg * DEG_TO_RAD_Q16;
    if (milliRad >= 0) {
        milliRad = (milliRad + 500) / 1000;
    } else {
        milliRad = (milliRad - 500) / 1000;
    }
    radSinCos((rad_t)milliRad, &northSin, &northCos);
    s->magNorthX = northCos;
    s->magNorthY = northSin;
}

void mahonyInit(mahonyState_t *s, q16_t kp, q16_t ki, q15_t accelLpf)
{
    int i;

    s->kp = kp;
    s->ki = ki;
    s->accelLpf = q15Clamp(accelLpf, 0, INT16_MAX);
    for (i = 0; i < 3; i++) {
        s->integral[i] = 0;
        s->magIntegral[i] = 0;
        s->accelFilt[i] = 0;
    }
    mahonySetMagDeclination(s, 0);
}

void mahonyReset(mahonyState_t *s)
{
    int i;

    for (i = 0; i < 3; i++) {
        s->integral[i] = 0;
        s->magIntegral[i] = 0;
        s->accelFilt[i] = 0;
    }
}

void mahonyUpdateWithMag(mahonyState_t *s, const q15_t gyro[3],
                         const q15_t accel[3], const int32_t magVec[3],
                         uint32_t dtUs, quat_t *q)
{
    q15_t corrected[3];
    q15_t dtQ15;
    q30_t v[3];
    q30_t ex;
    q30_t ey;
    q15_t eQ15;
    q16_t term;
    int64_t oneG;
    int64_t sumSq;
    int32_t accelMag;
    q15_t unit[3];
    quat_t next;
    bool accelValid = false;
    bool magValid = false;
    int i;

    if (s == NULL || gyro == NULL || accel == NULL || q == NULL) {
        return;
    }
    if (dtUs == 0 || dtUs > DT_MAX_US) {
        return;
    }

    corrected[0] = gyro[0];
    corrected[1] = gyro[1];
    corrected[2] = gyro[2];

    dtQ15 = (q15_t)(((int64_t)dtUs * Q15_ONE + 500000) / 1000000);

    if (magVec != NULL) {
        q15_t err[3];

        if (magBodyError(s, q, magVec, err)) {
            for (i = 0; i < 3; i++) {
                term = q16MulQ15(MAHONY_MAG_KI_Q16, err[i]);
                addIntegral(&s->magIntegral[i], q16MulQ15(term, dtQ15),
                            MAG_INTEGRAL_LIMIT);
                corrected[i] = satQ15((int64_t)corrected[i] +
                                      magProportional(err[i],
                                                      MAHONY_MAG_KP_Q16));
            }
            magValid = true;
        }
    }

    oneG = Q15_ONE / ACCEL_FS_G;
    sumSq = (int64_t)accel[0] * accel[0] +
            (int64_t)accel[1] * accel[1] +
            (int64_t)accel[2] * accel[2];

    if (sumSq != 0 &&
        sumSq * 4 >= oneG * oneG &&
        sumSq * 4 <= 9 * oneG * oneG) {
        accelMag = sqrtI64(sumSq);
        for (i = 0; i < 3; i++) {
            unit[i] = q15FromRat(accel[i], accelMag);
            s->accelFilt[i] = q15Lpf(s->accelFilt[i], unit[i],
                                      s->accelLpf);
        }

        gravityBody(q, v);
        ex = satQ30((int64_t)q30MulQ15(v[2], s->accelFilt[1]) -
                    q30MulQ15(v[1], s->accelFilt[2]));
        ey = satQ30((int64_t)q30MulQ15(v[0], s->accelFilt[2]) -
                    q30MulQ15(v[2], s->accelFilt[0]));

        eQ15 = satQ15(((int64_t)ex + (1 << 14)) >> 15);
        term = q16MulQ15(s->ki, eQ15);
        addIntegral(&s->integral[0], q16MulQ15(term, dtQ15), INTEGRAL_LIMIT);

        eQ15 = satQ15(((int64_t)ey + (1 << 14)) >> 15);
        term = q16MulQ15(s->ki, eQ15);
        addIntegral(&s->integral[1], q16MulQ15(term, dtQ15), INTEGRAL_LIMIT);

        corrected[0] = satQ15((int64_t)corrected[0] +
                              proportionalCorrection(ex, s->kp));
        corrected[1] = satQ15((int64_t)corrected[1] +
                              proportionalCorrection(ey, s->kp));
        accelValid = true;
    }

    if (accelValid) {
        for (i = 0; i < 2; i++) {
            corrected[i] = satQ15((int64_t)corrected[i] +
                                  s->integral[i] / (2 * GYRO_FS_DPS));
        }
    }
    if (magValid) {
        for (i = 0; i < 3; i++) {
            corrected[i] = satQ15((int64_t)corrected[i] +
                                  s->magIntegral[i] / (2 * GYRO_FS_DPS));
        }
    }

    quatIntegrate(q, corrected, dtUs, &next);
    quatNormalize(&next);
    *q = next;
}

void mahonyUpdate(mahonyState_t *s, const q15_t gyro[3],
                  const q15_t accel[3], uint32_t dtUs, quat_t *q)
{
    mahonyUpdateWithMag(s, gyro, accel, NULL, dtUs, q);
}
