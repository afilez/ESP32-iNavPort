#include "unity.h"
#include "quat.h"
#include "float_ref.h"

#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void quatFromEulerDeg(quat_t *q, double rollDeg, double pitchDeg,
                             double yawDeg)
{
    double qd[4];

    quatRefFromEulerDeg(qd, rollDeg, pitchDeg, yawDeg);
    q->w = floatRefQ30FromDouble(qd[0]);
    q->x = floatRefQ30FromDouble(qd[1]);
    q->y = floatRefQ30FromDouble(qd[2]);
    q->z = floatRefQ30FromDouble(qd[3]);
}

static void assertCdegNear(int32_t got, int32_t want, int32_t tol,
                           const char *what)
{
    char msg[160];

    if (labs((long)got - (long)want) > tol) {
        snprintf(msg, sizeof(msg), "%s got %ld want %ld", what, (long)got,
                 (long)want);
        TEST_FAIL_MESSAGE(msg);
    }
}

static void assertComponentNear(double got, double want, double tol,
                                const char *what)
{
    char msg[160];

    if (floatRefDiff(got, want) > tol) {
        snprintf(msg, sizeof(msg), "%s got %.9f want %.9f", what, got, want);
        TEST_FAIL_MESSAGE(msg);
    }
}

void setUp(void)
{
}

void tearDown(void)
{
}

static void test_identity(void)
{
    quat_t q;
    int32_t roll, pitch, yaw;

    quatIdentity(&q);
    TEST_ASSERT_EQUAL_INT32(Q30_ONE, q.w);
    TEST_ASSERT_EQUAL_INT32(0, q.x);
    TEST_ASSERT_EQUAL_INT32(0, q.y);
    TEST_ASSERT_EQUAL_INT32(0, q.z);

    quatToEuler(&q, &roll, &pitch, &yaw);
    TEST_ASSERT_EQUAL_INT32(0, roll);
    TEST_ASSERT_EQUAL_INT32(0, pitch);
    TEST_ASSERT_EQUAL_INT32(0, yaw);
}

static void test_rotate_90_about_each_axis(void)
{
    quat_t q;
    q15_t in[3];
    q15_t out[3];

    quatFromEulerDeg(&q, 90.0, 0.0, 0.0);
    quatNormalize(&q);
    in[0] = 0;
    in[1] = 32767;
    in[2] = 0;
    quatRotate(&q, in, out);
    TEST_ASSERT_INT_WITHIN(100, 0, out[0]);
    TEST_ASSERT_INT_WITHIN(100, 0, out[1]);
    TEST_ASSERT_INT_WITHIN(100, 32767, out[2]);

    quatFromEulerDeg(&q, 0.0, 90.0, 0.0);
    quatNormalize(&q);
    in[0] = 32767;
    in[1] = 0;
    in[2] = 0;
    quatRotate(&q, in, out);
    TEST_ASSERT_INT_WITHIN(100, 0, out[0]);
    TEST_ASSERT_INT_WITHIN(100, 0, out[1]);
    TEST_ASSERT_INT_WITHIN(100, -32767, out[2]);

    quatFromEulerDeg(&q, 0.0, 0.0, 90.0);
    quatNormalize(&q);
    in[0] = 32767;
    in[1] = 0;
    in[2] = 0;
    quatRotate(&q, in, out);
    TEST_ASSERT_INT_WITHIN(100, 0, out[0]);
    TEST_ASSERT_INT_WITHIN(100, 32767, out[1]);
    TEST_ASSERT_INT_WITHIN(100, 0, out[2]);

    quatIdentity(&q);
    in[0] = 0;
    in[1] = 0;
    in[2] = 32767;
    quatRotate(&q, in, out);
    TEST_ASSERT_EQUAL_INT16(0, out[0]);
    TEST_ASSERT_EQUAL_INT16(0, out[1]);
    TEST_ASSERT_EQUAL_INT16(32767, out[2]);
}

static void test_rotate_inverse_round_trip(void)
{
    quat_t q;
    q15_t in[3] = { 12000, -20000, 9000 };
    q15_t ef[3];
    q15_t back[3];

    quatFromEulerDeg(&q, 20.0, -35.0, 70.0);
    quatNormalize(&q);
    quatRotate(&q, in, ef);
    quatRotateInverse(&q, ef, back);

    TEST_ASSERT_INT_WITHIN(5, in[0], back[0]);
    TEST_ASSERT_INT_WITHIN(5, in[1], back[1]);
    TEST_ASSERT_INT_WITHIN(5, in[2], back[2]);
}

static void test_rotate_i32_identity_and_yaw90(void)
{
    quat_t q;
    int32_t in[3] = { 12000000, -20000000, 9000000 };
    int32_t out[3];

    quatIdentity(&q);
    quatRotateI32(&q, in, out);
    TEST_ASSERT_EQUAL_INT32(in[0], out[0]);
    TEST_ASSERT_EQUAL_INT32(in[1], out[1]);
    TEST_ASSERT_EQUAL_INT32(in[2], out[2]);

    quatFromEulerDeg(&q, 0.0, 0.0, 90.0);
    quatNormalize(&q);
    in[0] = 32767000;
    in[1] = 0;
    in[2] = 0;
    quatRotateI32(&q, in, out);
    TEST_ASSERT_INT_WITHIN(2000, 0, out[0]);
    TEST_ASSERT_INT_WITHIN(2000, 32767000, out[1]);
    TEST_ASSERT_INT_WITHIN(2000, 0, out[2]);
}

static void test_rotate_i32_inverse_round_trip(void)
{
    quat_t q;
    int32_t in[3] = { 12000000, -20000000, 9000000 };
    int32_t ef[3];
    int32_t back[3];

    quatFromEulerDeg(&q, 20.0, -35.0, 70.0);
    quatNormalize(&q);
    quatRotateI32(&q, in, ef);
    quatRotateInverseI32(&q, ef, back);

    TEST_ASSERT_INT32_WITHIN(20, in[0], back[0]);
    TEST_ASSERT_INT32_WITHIN(20, in[1], back[1]);
    TEST_ASSERT_INT32_WITHIN(20, in[2], back[2]);
}

static void test_rotate_i32_saturates_instead_of_wrapping(void)
{
    quat_t q;
    int32_t in[3] = { INT32_MAX, 0, 0 };
    int32_t out[3];

    /* A 45-degree yaw with two int32-max input components makes the rotated
     * component exceed int32; it must saturate, not wrap negative. */
    quatFromEulerDeg(&q, 0.0, 0.0, 45.0);
    quatNormalize(&q);
    in[0] = INT32_MAX;
    in[1] = INT32_MAX;
    in[2] = 0;
    quatRotateI32(&q, in, out);
    TEST_ASSERT_INT32_WITHIN(10, 0, out[0]);
    TEST_ASSERT_EQUAL_INT32(INT32_MAX, out[1]);
    TEST_ASSERT_EQUAL_INT32(0, out[2]);
}

static void test_integrate_90dps_for_1s(void)
{
    quat_t q;
    quat_t next;
    const q15_t gyro[3] = {1475, 0, 0};
    int32_t roll, pitch, yaw;

    quatIdentity(&q);
    for (int i = 0; i < 1000; i++) {
        quatIntegrate(&q, gyro, 1000, &next);
        quatNormalize(&next);
        q = next;
    }

    quatToEuler(&q, &roll, &pitch, &yaw);
    assertCdegNear(roll, 9000, 50, "roll 90 dps 1 s");
    assertCdegNear(pitch, 0, 50, "pitch 90 dps 1 s");
    assertCdegNear(yaw, 0, 50, "yaw 90 dps 1 s");
}

static void test_integrate_dt_clamp(void)
{
    quat_t q;
    quat_t out;
    quat_t small;
    const q15_t gyro[3] = {1475, 0, 0};

    quatIdentity(&q);

    memset(&out, 0x5A, sizeof(out));
    quatIntegrate(&q, gyro, 0, &out);
    TEST_ASSERT_EQUAL_INT32(q.w, out.w);
    TEST_ASSERT_EQUAL_INT32(q.x, out.x);
    TEST_ASSERT_EQUAL_INT32(q.y, out.y);
    TEST_ASSERT_EQUAL_INT32(q.z, out.z);

    memset(&out, 0x5A, sizeof(out));
    quatIntegrate(&q, gyro, 50001, &out);
    TEST_ASSERT_EQUAL_INT32(q.w, out.w);
    TEST_ASSERT_EQUAL_INT32(q.x, out.x);
    TEST_ASSERT_EQUAL_INT32(q.y, out.y);
    TEST_ASSERT_EQUAL_INT32(q.z, out.z);

    quatIntegrate(&q, gyro, 1, &small);
    TEST_ASSERT_NOT_EQUAL_INT32(q.x, small.x);
    TEST_ASSERT_TRUE(small.x > 0);

    quatIntegrate(&q, gyro, 10000, &out);
    TEST_ASSERT_NOT_EQUAL_INT32(q.x, out.x);
    TEST_ASSERT_TRUE(out.x > small.x);
}

static void test_integrate_small_angle_double_reference(void)
{
    const q15_t gyro[3] = {164, -82, 49};
    const double rateDps[3] = {10.009765625, -5.0048828125, 2.990234375};
    const double dt = 0.005;
    const int steps = 200;
    quat_t q;
    quat_t next;
    double wx = rateDps[0] * M_PI / 180.0;
    double wy = rateDps[1] * M_PI / 180.0;
    double wz = rateDps[2] * M_PI / 180.0;
    double mag = sqrt(wx * wx + wy * wy + wz * wz);
    double half = 0.5 * mag * dt * steps;
    double rw = cos(half);
    double rx = sin(half) * wx / mag;
    double ry = sin(half) * wy / mag;
    double rz = sin(half) * wz / mag;

    quatIdentity(&q);
    for (int i = 0; i < steps; i++) {
        quatIntegrate(&q, gyro, 5000, &next);
        quatNormalize(&next);
        q = next;
    }

    assertComponentNear(floatRefQ30(q.w), rw, 2e-3, "ref w");
    assertComponentNear(floatRefQ30(q.x), rx, 2e-3, "ref x");
    assertComponentNear(floatRefQ30(q.y), ry, 2e-3, "ref y");
    assertComponentNear(floatRefQ30(q.z), rz, 2e-3, "ref z");
}

static void test_normalize_zero_and_int_min(void)
{
    quat_t q;
    double norm;

    q.w = 0;
    q.x = 0;
    q.y = 0;
    q.z = 0;
    quatNormalize(&q);
    TEST_ASSERT_EQUAL_INT32(Q30_ONE, q.w);
    TEST_ASSERT_EQUAL_INT32(0, q.x);
    TEST_ASSERT_EQUAL_INT32(0, q.y);
    TEST_ASSERT_EQUAL_INT32(0, q.z);

    q.w = INT32_MIN;
    q.x = INT32_MIN;
    q.y = INT32_MIN;
    q.z = INT32_MIN;
    quatNormalize(&q);
    norm = sqrt(floatRefQ30(q.w) * floatRefQ30(q.w) +
                floatRefQ30(q.x) * floatRefQ30(q.x) +
                floatRefQ30(q.y) * floatRefQ30(q.y) +
                floatRefQ30(q.z) * floatRefQ30(q.z));
    assertComponentNear(norm, 1.0, 1e-6, "int min norm");
    TEST_ASSERT_TRUE(q.w < 0);
}

static void test_normalize_idempotent(void)
{
    quat_t q;
    quat_t once;
    double norm;

    q.w = 123456789;
    q.x = -987654321;
    q.y = 456789123;
    q.z = -135792468;
    quatNormalize(&q);
    once = q;
    quatNormalize(&q);

    TEST_ASSERT_INT_WITHIN(4, once.w, q.w);
    TEST_ASSERT_INT_WITHIN(4, once.x, q.x);
    TEST_ASSERT_INT_WITHIN(4, once.y, q.y);
    TEST_ASSERT_INT_WITHIN(4, once.z, q.z);

    norm = sqrt(floatRefQ30(q.w) * floatRefQ30(q.w) +
                floatRefQ30(q.x) * floatRefQ30(q.x) +
                floatRefQ30(q.y) * floatRefQ30(q.y) +
                floatRefQ30(q.z) * floatRefQ30(q.z));
    assertComponentNear(norm, 1.0, 1e-6, "idempotent norm");
}

static void test_euler_90_about_each_axis(void)
{
    quat_t q;
    int32_t roll, pitch, yaw;

    quatFromEulerDeg(&q, 90.0, 0.0, 0.0);
    quatNormalize(&q);
    quatToEuler(&q, &roll, &pitch, &yaw);
    assertCdegNear(roll, 9000, 50, "roll 90");
    assertCdegNear(pitch, 0, 50, "pitch 0");
    assertCdegNear(yaw, 0, 50, "yaw 0");

    quatFromEulerDeg(&q, 0.0, 90.0, 0.0);
    quatNormalize(&q);
    quatToEuler(&q, &roll, &pitch, &yaw);
    assertCdegNear(roll, 0, 50, "roll 0");
    assertCdegNear(pitch, 9000, 50, "pitch 90");
    assertCdegNear(yaw, 0, 50, "yaw 0");

    quatFromEulerDeg(&q, 0.0, 0.0, 90.0);
    quatNormalize(&q);
    quatToEuler(&q, &roll, &pitch, &yaw);
    assertCdegNear(roll, 0, 50, "roll 0");
    assertCdegNear(pitch, 0, 50, "pitch 0");
    /* The reference quaternion uses +yaw/2; iNav extracts
     * yaw = -atan2(R10, R00) (imu.c:568), so +90 reads as -90 wrapped. */
    assertCdegNear(yaw, 27000, 50, "yaw -90 wrapped");
}

static void test_euler_golden_vectors(void)
{
    quat_t q;
    int32_t roll, pitch, yaw;

    quatIdentity(&q);
    quatToEuler(&q, &roll, &pitch, &yaw);
    assertCdegNear(roll, 0, 50, "level roll");
    assertCdegNear(pitch, 0, 50, "level pitch");

    quatFromEulerDeg(&q, 90.0, 0.0, 0.0);
    quatNormalize(&q);
    quatToEuler(&q, &roll, &pitch, &yaw);
    assertCdegNear(roll, 9000, 50, "right roll 90");

    quatFromEulerDeg(&q, 0.0, 90.0, 0.0);
    quatNormalize(&q);
    quatToEuler(&q, &roll, &pitch, &yaw);
    assertCdegNear(roll, 0, 50, "nose up roll");
    assertCdegNear(pitch, 9000, 50, "nose up pitch");

    quatFromEulerDeg(&q, 180.0, 0.0, 0.0);
    quatNormalize(&q);
    quatToEuler(&q, &roll, &pitch, &yaw);
    TEST_ASSERT_EQUAL_INT32(18000, labs((long)roll));
    assertCdegNear(pitch, 0, 50, "inverted pitch");
}

static void test_euler_pitch_clamp(void)
{
    quat_t q;
    int32_t roll, pitch, yaw;

    quatFromEulerDeg(&q, 0.0, 90.0, 0.0);
    quatNormalize(&q);
    quatToEuler(&q, &roll, &pitch, &yaw);
    TEST_ASSERT_EQUAL_INT32(8999, pitch);

    quatFromEulerDeg(&q, 0.0, -90.0, 0.0);
    quatNormalize(&q);
    quatToEuler(&q, &roll, &pitch, &yaw);
    TEST_ASSERT_EQUAL_INT32(-8999, pitch);
}

static void test_euler_yaw_wrap(void)
{
    quat_t q;
    int32_t roll, pitch, yaw;

    /* quatFromEuler() uses iNav's -yaw/2 half-angle (imu.c:244-245) and
     * quatToEuler() extracts -atan2(R10, R00) (imu.c:568), so the iNav Euler
     * round-trips through the 0..35999 compass wrap. */
    quatFromEuler(0, 0, -1000, &q);
    quatToEuler(&q, &roll, &pitch, &yaw);
    assertCdegNear(yaw, 35000, 50, "yaw -10 wraps to 350");

    quatFromEuler(0, 0, 35900, &q);
    quatToEuler(&q, &roll, &pitch, &yaw);
    assertCdegNear(yaw, 35900, 50, "yaw 359");

    quatFromEuler(0, 0, 36000, &q);
    quatToEuler(&q, &roll, &pitch, &yaw);
    assertCdegNear(yaw, 0, 50, "yaw 360 wraps to 0");
}

static void test_from_euler_round_trip(void)
{
    static const int32_t angles[][3] = {
        { 0, 0, 0 },
        { 3000, -2000, 4500 },
        { -4500, 1000, 35000 },
        { 1200, 2500, 18000 },
    };

    for (size_t i = 0; i < sizeof(angles) / sizeof(angles[0]); i++) {
        quat_t q;
        int32_t roll;
        int32_t pitch;
        int32_t yaw;

        quatFromEuler(angles[i][0], angles[i][1], angles[i][2], &q);
        quatToEuler(&q, &roll, &pitch, &yaw);
        assertCdegNear(roll, angles[i][0], 20, "from euler roll");
        assertCdegNear(pitch, angles[i][1], 20, "from euler pitch");
        assertCdegNear(yaw, angles[i][2], 20, "from euler yaw");
    }
}

static void test_normalize_drift_one_million_steps(void)
{
    quat_t q;
    quat_t next;
    const q15_t gyro[3] = {1475, 0, 0};
    double norm;

    quatIdentity(&q);
    for (int i = 0; i < 1000000; i++) {
        quatIntegrate(&q, gyro, 1000, &next);
        quatNormalize(&next);
        q = next;
    }

    norm = sqrt(floatRefQ30(q.w) * floatRefQ30(q.w) +
                floatRefQ30(q.x) * floatRefQ30(q.x) +
                floatRefQ30(q.y) * floatRefQ30(q.y) +
                floatRefQ30(q.z) * floatRefQ30(q.z));
    assertComponentNear(norm, 1.0, 1e-3, "1e6 step norm");
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_identity);
    RUN_TEST(test_rotate_90_about_each_axis);
    RUN_TEST(test_rotate_inverse_round_trip);
    RUN_TEST(test_rotate_i32_identity_and_yaw90);
    RUN_TEST(test_rotate_i32_inverse_round_trip);
    RUN_TEST(test_rotate_i32_saturates_instead_of_wrapping);
    RUN_TEST(test_integrate_90dps_for_1s);
    RUN_TEST(test_integrate_dt_clamp);
    RUN_TEST(test_integrate_small_angle_double_reference);
    RUN_TEST(test_normalize_zero_and_int_min);
    RUN_TEST(test_normalize_idempotent);
    RUN_TEST(test_euler_90_about_each_axis);
    RUN_TEST(test_euler_golden_vectors);
    RUN_TEST(test_euler_pitch_clamp);
    RUN_TEST(test_euler_yaw_wrap);
    RUN_TEST(test_from_euler_round_trip);
    RUN_TEST(test_normalize_drift_one_million_steps);
    return UNITY_END();
}
