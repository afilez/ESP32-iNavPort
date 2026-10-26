/*
 * T4 - attitude and position reference (host tests only).
 *
 * The Mahony update mirrors M3: normalise the accelerometer, low pass the
 * unit gravity direction, build the gravity error and feed proportional and
 * integral terms into the gyro before integrating the quaternion. The
 * fixed-point defaults are used so differences are arithmetic only.
 */
#include "attitude_ref.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "units.h"

#define REF_KP (32768.0 / 65536.0)
#define REF_KI (1311.0 / 65536.0)
#define REF_ACCEL_LPF (7282.0 / 32768.0)
#define REF_INTEGRAL_LIMIT_DPS 5.0
#define REF_Q15_SCALE 32768.0

static double s_originLatE7;
static double s_originLonE7;
static bool s_originSet;

static void refRequire(bool condition, const char *what)
{
    if (!condition) {
        fprintf(stderr, "T4 reference assertion: %s\n", what);
        abort();
    }
}

static void refRequireValue(bool condition, const char *what, double value)
{
    if (!condition) {
        fprintf(stderr, "T4 reference assertion: %s (%.17g)\n", what, value);
        abort();
    }
}

void attitudeRefInit(attitudeRef_t *r)
{
    int i;

    refRequire(r != NULL, "attitudeRefInit NULL");
    quatRefIdentity(r->q);
    for (i = 0; i < 3; i++) {
        r->integral[i] = 0.0;
        r->accelFilt[i] = 0.0;
    }
}

void attitudeRefUpdate(attitudeRef_t *r, const imuSample_t *imu, double dt)
{
    double gyroDps[3];
    double accelG[3];
    double corrected[3];
    double sumSq;
    int i;

    refRequire(r != NULL && imu != NULL, "attitudeRefUpdate NULL");
    refRequireValue(dt >= 1e-6 && dt <= 1e-2,
                    "dt outside 1e-6..1e-2 s", dt);

    for (i = 0; i < 3; i++) {
        gyroDps[i] = 0.0;
        accelG[i] = 0.0;
        corrected[i] = 0.0;
    }

    gyroDps[0] = (double)imu->gx * (double)GYRO_FS_DPS / REF_Q15_SCALE;
    gyroDps[1] = (double)imu->gy * (double)GYRO_FS_DPS / REF_Q15_SCALE;
    gyroDps[2] = (double)imu->gz * (double)GYRO_FS_DPS / REF_Q15_SCALE;
    accelG[0] = (double)imu->ax * (double)ACCEL_FS_G / REF_Q15_SCALE;
    accelG[1] = (double)imu->ay * (double)ACCEL_FS_G / REF_Q15_SCALE;
    accelG[2] = (double)imu->az * (double)ACCEL_FS_G / REF_Q15_SCALE;

    refRequire(isfinite(gyroDps[0]) && isfinite(gyroDps[1]) &&
                   isfinite(gyroDps[2]) && isfinite(accelG[0]) &&
                   isfinite(accelG[1]) && isfinite(accelG[2]),
               "non-finite IMU sample");

    corrected[0] = gyroDps[0];
    corrected[1] = gyroDps[1];
    corrected[2] = gyroDps[2];

    sumSq = accelG[0] * accelG[0] + accelG[1] * accelG[1] +
            accelG[2] * accelG[2];

    if (sumSq != 0.0 && sumSq >= 0.25 && sumSq <= 2.25) {
        double mag = sqrt(sumSq);
        double unit[3];
        double v[3];
        double ex;
        double ey;

        for (i = 0; i < 3; i++) {
            unit[i] = accelG[i] / mag;
            r->accelFilt[i] =
                floatRefLpf(r->accelFilt[i], unit[i], REF_ACCEL_LPF);
        }

        v[0] = 2.0 * (r->q[1] * r->q[3] - r->q[0] * r->q[2]);
        v[1] = 2.0 * (r->q[0] * r->q[1] + r->q[2] * r->q[3]);
        v[2] = r->q[0] * r->q[0] - r->q[1] * r->q[1] -
               r->q[2] * r->q[2] + r->q[3] * r->q[3];

        ex = v[2] * r->accelFilt[1] - v[1] * r->accelFilt[2];
        ey = v[0] * r->accelFilt[2] - v[2] * r->accelFilt[0];

        r->integral[0] = floatRefClamp(
            r->integral[0] + REF_KI * ex * dt, -REF_INTEGRAL_LIMIT_DPS,
            REF_INTEGRAL_LIMIT_DPS);
        r->integral[1] = floatRefClamp(
            r->integral[1] + REF_KI * ey * dt, -REF_INTEGRAL_LIMIT_DPS,
            REF_INTEGRAL_LIMIT_DPS);

        corrected[0] = floatRefClamp(
            gyroDps[0] + REF_KP * ex * (double)GYRO_FS_DPS + r->integral[0],
            -(double)GYRO_FS_DPS, (double)GYRO_FS_DPS);
        corrected[1] = floatRefClamp(
            gyroDps[1] + REF_KP * ey * (double)GYRO_FS_DPS + r->integral[1],
            -(double)GYRO_FS_DPS, (double)GYRO_FS_DPS);
    }

    quatRefIntegrate(r->q, corrected, dt);

    refRequire(isfinite(r->q[0]) && isfinite(r->q[1]) &&
                   isfinite(r->q[2]) && isfinite(r->q[3]),
               "non-finite reference quaternion");
}

void attitudeRefEuler(const attitudeRef_t *r, double *roll, double *pitch,
                      double *yaw)
{
    refRequire(r != NULL && roll != NULL && pitch != NULL && yaw != NULL,
               "attitudeRefEuler NULL");
    refRequire(isfinite(r->q[0]) && isfinite(r->q[1]) &&
                   isfinite(r->q[2]) && isfinite(r->q[3]),
               "attitudeRefEuler non-finite quaternion");
    quatRefToEulerDeg(r->q, roll, pitch, yaw);
}

void positionRefInit(double originLatE7, double originLonE7)
{
    refRequireValue(originLatE7 >= -900000000.0 &&
                        originLatE7 <= 900000000.0,
                    "origin latE7 out of range", originLatE7);
    refRequireValue(originLonE7 >= -1800000000.0 &&
                        originLonE7 <= 1800000000.0,
                    "origin lonE7 out of range", originLonE7);
    s_originLatE7 = originLatE7;
    s_originLonE7 = originLonE7;
    s_originSet = true;
}

void positionRefReset(void)
{
    s_originLatE7 = 0.0;
    s_originLonE7 = 0.0;
    s_originSet = false;
}

void positionRefUpdate(double latE7, double lonE7, double *northM,
                       double *eastM)
{
    refRequire(northM != NULL && eastM != NULL,
               "positionRefUpdate NULL output");
    refRequireValue(latE7 >= -900000000.0 && latE7 <= 900000000.0,
                    "latE7 out of range", latE7);
    refRequireValue(lonE7 >= -1800000000.0 && lonE7 <= 1800000000.0,
                    "lonE7 out of range", lonE7);

    if (!s_originSet) {
        s_originLatE7 = latE7;
        s_originLonE7 = lonE7;
        s_originSet = true;
        *northM = 0.0;
        *eastM = 0.0;
        return;
    }

    *northM = floatRefNorthM(latE7, s_originLatE7);
    *eastM = floatRefEastM(lonE7, s_originLonE7, s_originLatE7);
}
