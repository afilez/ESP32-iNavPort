#include "unity.h"
#include "fixed.h"
#include "fixed_ref.h"
#include "float_ref.h"

#include <limits.h>
#include <math.h>
#include <stdio.h>

static uint32_t s_rng = 0xC001D00Du;

static uint32_t rnd(void)
{
    s_rng ^= s_rng << 13;
    s_rng ^= s_rng >> 17;
    s_rng ^= s_rng << 5;
    return s_rng;
}

static int32_t rndI32(void)
{
    return (int32_t)rnd();
}

static void assertNear(double got, double want, double tol, const char *what)
{
    char msg[160];
    if (floatRefDiff(got, want) > tol) {
        snprintf(msg, sizeof(msg), "%s got %.6f want %.6f", what, got, want);
        TEST_FAIL_MESSAGE(msg);
    }
}

static void quatFromEuler(double rollDeg, double pitchDeg, double yawDeg,
                          q30_t *w, q30_t *x, q30_t *y, q30_t *z)
{
    double q[4];

    quatRefFromEulerDeg(q, rollDeg, pitchDeg, yawDeg);
    *w = floatRefQ30FromDouble(q[0]);
    *x = floatRefQ30FromDouble(q[1]);
    *y = floatRefQ30FromDouble(q[2]);
    *z = floatRefQ30FromDouble(q[3]);
}

static void test_normalize_random(void)
{
    for (int i = 0; i < 1000000; i++) {
        q30_t w = rndI32();
        q30_t x = rndI32();
        q30_t y = rndI32();
        q30_t z = rndI32();
        double ow = fixedRefQ30(w), ox = fixedRefQ30(x);
        double oy = fixedRefQ30(y), oz = fixedRefQ30(z);
        double onorm = sqrt(ow * ow + ox * ox + oy * oy + oz * oz);

        q30Normalize(&w, &x, &y, &z);
        double nw = fixedRefQ30(w), nx = fixedRefQ30(x);
        double ny = fixedRefQ30(y), nz = fixedRefQ30(z);
        double norm = sqrt(nw * nw + nx * nx + ny * ny + nz * nz);
        assertNear(norm, 1.0, 1e-4, "normalize norm");

        double dot = (nw * ow + nx * ox + ny * oy + nz * oz) / onorm;
        TEST_ASSERT_TRUE(dot > 0.999);
    }
}

static void test_normalize_zero_and_extremes(void)
{
    q30_t w = 0, x = 0, y = 0, z = 0;
    q30Normalize(&w, &x, &y, &z);
    TEST_ASSERT_EQUAL_INT32(Q30_ONE, w);
    TEST_ASSERT_EQUAL_INT32(0, x);
    TEST_ASSERT_EQUAL_INT32(0, y);
    TEST_ASSERT_EQUAL_INT32(0, z);

    w = INT32_MIN;
    x = INT32_MAX;
    y = INT32_MIN;
    z = INT32_MAX;
    q30Normalize(&w, &x, &y, &z);
    double nw = fixedRefQ30(w), nx = fixedRefQ30(x);
    double ny = fixedRefQ30(y), nz = fixedRefQ30(z);
    assertNear(sqrt(nw * nw + nx * nx + ny * ny + nz * nz), 1.0, 1e-4, "extreme norm");
}

static void test_euler_golden(void)
{
    static const struct {
        double roll, pitch, yaw;
        int32_t wantRoll, wantPitch, wantYaw;
    } cases[] = {
        { 0, 0, 0, 0, 0, 0 },
        { 90, 0, 0, 9000, 0, 0 },
        { -90, 0, 0, -9000, 0, 0 },
        { 0, 45, 0, 0, 4500, 0 },
        { 0, -45, 0, 0, -4500, 0 },
        /* The reference quaternion uses +yaw/2 while q30ToYawCdeg() is iNav's
         * -atan2(R10, R00) (imu.c:568), so the extracted yaw is negated. */
        { 0, 0, 90, 0, 0, -9000 },
        { 0, 0, -90, 0, 0, 9000 },
        { 180, 0, 0, 18000, 0, 0 },
        { 0, 90, 0, 0, 8999, 0 },
    };

    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        q30_t w, x, y, z;
        quatFromEuler(cases[i].roll, cases[i].pitch, cases[i].yaw, &w, &x, &y, &z);
        assertNear((double)q30ToRollCdeg(w, x, y, z), (double)cases[i].wantRoll, 50.0, "roll");
        assertNear((double)q30ToPitchCdeg(w, x, y, z), (double)cases[i].wantPitch, 50.0, "pitch");
        assertNear((double)q30ToYawCdeg(w, x, y, z), (double)cases[i].wantYaw, 50.0, "yaw");
    }
}

static void test_euler_random_against_double(void)
{
    for (int i = 0; i < 100000; i++) {
        double roll = ((double)(rnd() % 16000) - 8000.0) / 100.0;
        double pitch = ((double)(rnd() % 16000) - 8000.0) / 100.0;
        double yaw = ((double)(rnd() % 36000) - 18000.0) / 100.0;
        q30_t w, x, y, z;
        quatFromEuler(roll, pitch, yaw, &w, &x, &y, &z);

        assertNear((double)q30ToRollCdeg(w, x, y, z), roll * 100.0, 50.0, "roll random");
        assertNear((double)q30ToPitchCdeg(w, x, y, z), pitch * 100.0, 50.0, "pitch random");
        /* iNav q30ToYawCdeg() = -atan2(R10, R00); the reference quaternion
         * carries +yaw. */
        double dy = floatRefWrapDiffCdeg((double)q30ToYawCdeg(w, x, y, z),
                                         -yaw * 100.0);
        assertNear(dy, 0.0, 50.0, "yaw random");
    }
}

void setUp(void)
{
}

void tearDown(void)
{
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_normalize_random);
    RUN_TEST(test_normalize_zero_and_extremes);
    RUN_TEST(test_euler_golden);
    RUN_TEST(test_euler_random_against_double);
    return UNITY_END();
}
