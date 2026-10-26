/*
 * T4 - floating-point reference helpers (host tests only).
 */
#include "float_ref.h"

#include <assert.h>
#include <limits.h>
#include <math.h>

#define FLOAT_REF_PI 3.14159265358979323846
#define FLOAT_REF_RAD_PER_DEG (FLOAT_REF_PI / 180.0)
#define FLOAT_REF_DEG_PER_RAD (180.0 / 3.14159265358979323846)
#define FLOAT_REF_EARTH_RADIUS_M 6371000.0
#define FLOAT_REF_E7_PER_DEG 10000000.0

double floatRefQ15(int16_t v)
{
    return (double)v / 32768.0;
}

double floatRefQ16(int32_t v)
{
    return (double)v / 65536.0;
}

double floatRefQ30(int32_t v)
{
    return (double)v / 1073741824.0;
}

double floatRefRound(double v)
{
    return (v >= 0.0) ? floor(v + 0.5) : ceil(v - 0.5);
}

double floatRefClamp(double v, double lo, double hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

int16_t floatRefQ15FromDouble(double v)
{
    return (int16_t)floatRefClamp(floatRefRound(v * 32768.0), INT16_MIN,
                                  INT16_MAX);
}

int32_t floatRefQ16FromDouble(double v)
{
    return (int32_t)floatRefClamp(floatRefRound(v * 65536.0), INT32_MIN,
                                  INT32_MAX);
}

int32_t floatRefQ30FromDouble(double v)
{
    return (int32_t)floatRefClamp(floatRefRound(v * 1073741824.0), INT32_MIN,
                                  INT32_MAX);
}

double floatRefDegToRad(double deg)
{
    return deg * FLOAT_REF_RAD_PER_DEG;
}

double floatRefRadToDeg(double rad)
{
    return rad * FLOAT_REF_DEG_PER_RAD;
}

double floatRefCdegToRad(int32_t cdeg)
{
    return (double)cdeg / 100.0 * FLOAT_REF_RAD_PER_DEG;
}

double floatRefRadToCdeg(double rad)
{
    return rad * FLOAT_REF_DEG_PER_RAD * 100.0;
}

double floatRefWrapPi(double rad)
{
    double r = fmod(rad + FLOAT_REF_PI, 2.0 * FLOAT_REF_PI);

    if (r < 0.0) {
        r += 2.0 * FLOAT_REF_PI;
    }
    return r - FLOAT_REF_PI;
}

double floatRefWrapDeg(double deg)
{
    double r = fmod(deg + 180.0, 360.0);

    if (r < 0.0) {
        r += 360.0;
    }
    return r - 180.0;
}

double floatRefWrapDiffRad(double a, double b)
{
    return fabs(floatRefWrapPi(a - b));
}

double floatRefWrapDiffDeg(double a, double b)
{
    return fabs(floatRefWrapDeg(a - b));
}

double floatRefWrapDiffCdeg(double a, double b)
{
    double r = fmod(a - b + 18000.0, 36000.0);

    if (r < 0.0) {
        r += 36000.0;
    }
    return fabs(r - 18000.0);
}

double floatRefDiff(double got, double want)
{
    return fabs(got - want);
}

bool floatRefNear(double got, double want, double tol)
{
    return floatRefDiff(got, want) <= tol;
}

double floatRefLpf(double state, double input, double alpha)
{
    double a = floatRefClamp(alpha, 0.0, 1.0);

    if (a == 1.0) {
        return input;
    }
    return state + a * (input - state);
}

void quatRefIdentity(double q[4])
{
    q[0] = 1.0;
    q[1] = 0.0;
    q[2] = 0.0;
    q[3] = 0.0;
}

void quatRefNormalize(double q[4])
{
    double norm = sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);

    assert(isfinite(norm));
    if (norm == 0.0) {
        quatRefIdentity(q);
        return;
    }
    q[0] /= norm;
    q[1] /= norm;
    q[2] /= norm;
    q[3] /= norm;
}

void quatRefFromEulerDeg(double q[4], double rollDeg, double pitchDeg,
                         double yawDeg)
{
    double r = floatRefDegToRad(rollDeg) / 2.0;
    double p = floatRefDegToRad(pitchDeg) / 2.0;
    double y = floatRefDegToRad(yawDeg) / 2.0;
    double cr = cos(r);
    double sr = sin(r);
    double cp = cos(p);
    double sp = sin(p);
    double cy = cos(y);
    double sy = sin(y);

    q[0] = cr * cp * cy + sr * sp * sy;
    q[1] = sr * cp * cy - cr * sp * sy;
    q[2] = cr * sp * cy + sr * cp * sy;
    q[3] = cr * cp * sy - sr * sp * cy;
}

void quatRefIntegrate(double q[4], const double gyroDps[3], double dt)
{
    double wx = floatRefDegToRad(gyroDps[0]);
    double wy = floatRefDegToRad(gyroDps[1]);
    double wz = floatRefDegToRad(gyroDps[2]);
    double half = 0.5 * dt;
    double dw = -q[1] * wx - q[2] * wy - q[3] * wz;
    double dx = q[0] * wx + q[2] * wz - q[3] * wy;
    double dy = q[0] * wy + q[3] * wx - q[1] * wz;
    double dz = q[0] * wz + q[1] * wy - q[2] * wx;

    assert(isfinite(dt));
    assert(dt > 0.0);
    q[0] += half * dw;
    q[1] += half * dx;
    q[2] += half * dy;
    q[3] += half * dz;
    quatRefNormalize(q);
}

void quatRefToEulerDeg(const double q[4], double *rollDeg, double *pitchDeg,
                       double *yawDeg)
{
    double w = q[0];
    double x = q[1];
    double y = q[2];
    double z = q[3];
    double roll = atan2(2.0 * (w * x + y * z),
                        w * w - x * x - y * y + z * z) *
                  FLOAT_REF_DEG_PER_RAD;
    double sinPitch = 2.0 * (w * y - z * x);
    double pitch = asin(floatRefClamp(sinPitch, -1.0, 1.0)) *
                   FLOAT_REF_DEG_PER_RAD;
    double yaw = atan2(2.0 * (w * z + x * y),
                       w * w + x * x - y * y - z * z) *
                 FLOAT_REF_DEG_PER_RAD;

    if (roll > 180.0) {
        roll -= 360.0;
    } else if (roll < -180.0) {
        roll += 360.0;
    }
    if (pitch > 90.0) {
        pitch = 90.0;
    } else if (pitch < -90.0) {
        pitch = -90.0;
    }
    yaw = fmod(yaw, 360.0);
    if (yaw < 0.0) {
        yaw += 360.0;
    }

    *rollDeg = roll;
    *pitchDeg = pitch;
    *yawDeg = yaw;
}

double floatRefNorthM(double latE7, double originLatE7)
{
    double deltaDeg = (latE7 - originLatE7) / FLOAT_REF_E7_PER_DEG;

    return deltaDeg * FLOAT_REF_RAD_PER_DEG * FLOAT_REF_EARTH_RADIUS_M;
}

double floatRefEastM(double lonE7, double originLonE7, double originLatE7)
{
    double deltaDeg = (lonE7 - originLonE7) / FLOAT_REF_E7_PER_DEG;
    double latRad = originLatE7 / FLOAT_REF_E7_PER_DEG * FLOAT_REF_RAD_PER_DEG;

    return deltaDeg * FLOAT_REF_RAD_PER_DEG * FLOAT_REF_EARTH_RADIUS_M *
           cos(latRad);
}
