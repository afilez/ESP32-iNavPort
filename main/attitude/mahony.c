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
#include <stddef.h>

#include "attitude_math.h"
#include "units.h"

#define DT_MAX_US 50000U
#define INTEGRAL_LIMIT ((int64_t)MAHONY_INTEGRAL_LIMIT_DPS * Q16_ONE)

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

static void addIntegral(q16_t *integral, q16_t term)
{
    int64_t next = (int64_t)*integral + term;

    if (next > INTEGRAL_LIMIT) {
        next = INTEGRAL_LIMIT;
    } else if (next < -INTEGRAL_LIMIT) {
        next = -INTEGRAL_LIMIT;
    }
    *integral = (q16_t)next;
}

void mahonyInit(mahonyState_t *s, q16_t kp, q16_t ki, q15_t accelLpf)
{
    int i;

    s->kp = kp;
    s->ki = ki;
    s->accelLpf = q15Clamp(accelLpf, 0, INT16_MAX);
    for (i = 0; i < 3; i++) {
        s->integral[i] = 0;
        s->accelFilt[i] = 0;
    }
}

void mahonyReset(mahonyState_t *s)
{
    int i;

    for (i = 0; i < 3; i++) {
        s->integral[i] = 0;
        s->accelFilt[i] = 0;
    }
}

void mahonyUpdate(mahonyState_t *s, const q15_t gyro[3],
                  const q15_t accel[3], uint32_t dtUs, quat_t *q)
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
    int32_t mag;
    q15_t unit[3];
    quat_t next;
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

    oneG = Q15_ONE / ACCEL_FS_G;
    sumSq = (int64_t)accel[0] * accel[0] +
            (int64_t)accel[1] * accel[1] +
            (int64_t)accel[2] * accel[2];

    if (sumSq != 0 &&
        sumSq * 4 >= oneG * oneG &&
        sumSq * 4 <= 9 * oneG * oneG) {
        mag = sqrtI64(sumSq);
        for (i = 0; i < 3; i++) {
            unit[i] = q15FromRat(accel[i], mag);
            s->accelFilt[i] = q15Lpf(s->accelFilt[i], unit[i],
                                      s->accelLpf);
        }

        gravityBody(q, v);
        ex = satQ30((int64_t)q30MulQ15(v[2], s->accelFilt[1]) -
                    q30MulQ15(v[1], s->accelFilt[2]));
        ey = satQ30((int64_t)q30MulQ15(v[0], s->accelFilt[2]) -
                    q30MulQ15(v[2], s->accelFilt[0]));

        dtQ15 = (q15_t)(((int64_t)dtUs * Q15_ONE + 500000) / 1000000);

        eQ15 = satQ15(((int64_t)ex + (1 << 14)) >> 15);
        term = q16MulQ15(s->ki, eQ15);
        addIntegral(&s->integral[0], q16MulQ15(term, dtQ15));

        eQ15 = satQ15(((int64_t)ey + (1 << 14)) >> 15);
        term = q16MulQ15(s->ki, eQ15);
        addIntegral(&s->integral[1], q16MulQ15(term, dtQ15));

        corrected[0] = satQ15((int64_t)gyro[0] +
                              proportionalCorrection(ex, s->kp) +
                              s->integral[0] / (2 * GYRO_FS_DPS));
        corrected[1] = satQ15((int64_t)gyro[1] +
                              proportionalCorrection(ey, s->kp) +
                              s->integral[1] / (2 * GYRO_FS_DPS));
    }

    quatIntegrate(q, corrected, dtUs, &next);
    quatNormalize(&next);
    *q = next;
}
