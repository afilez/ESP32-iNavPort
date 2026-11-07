#include "unity.h"
#include "mahony.h"
#include "float_ref.h"

#include <math.h>
#include <stdio.h>

#define KP_DEFAULT 32768
#define KI_DEFAULT 1311
#define ACCEL_LPF_DEFAULT 7282
#define DT_US 2000U

static void quatFromEulerDeg(quat_t *q, double rollDeg, double pitchDeg,
                             double yawDeg)
{
    double qd[4];

    quatRefFromEulerDeg(qd, rollDeg, pitchDeg, yawDeg);
    q->w = floatRefQ30FromDouble(qd[0]);
    q->x = floatRefQ30FromDouble(qd[1]);
    q->y = floatRefQ30FromDouble(qd[2]);
    q->z = floatRefQ30FromDouble(qd[3]);
    quatNormalize(q);
}

static q15_t q15FromG(double g)
{
    long v = lround(g * 32768.0 / ACCEL_FS_G);

    if (v > 32767) {
        v = 32767;
    } else if (v < -32768) {
        v = -32768;
    }
    return (q15_t)v;
}

static q15_t q15FromDps(double dps)
{
    long v = lround(dps * 32768.0 / GYRO_FS_DPS);

    if (v > 32767) {
        v = 32767;
    } else if (v < -32768) {
        v = -32768;
    }
    return (q15_t)v;
}

static void eulerDeg(const quat_t *q, double *roll, double *pitch,
                     double *yaw)
{
    int32_t r, p, y;

    quatToEuler(q, &r, &p, &y);
    *roll = (double)r / 100.0;
    *pitch = (double)p / 100.0;
    *yaw = (double)y / 100.0;
}

static void assertNear(double got, double want, double tol, const char *what)
{
    char msg[160];

    if (floatRefDiff(got, want) > tol) {
        snprintf(msg, sizeof(msg), "%s got %.3f want %.3f", what, got, want);
        TEST_FAIL_MESSAGE(msg);
    }
}

static void runSteps(mahonyState_t *s, quat_t *q, const q15_t gyro[3],
                     const q15_t accel[3], uint32_t dtUs, int steps)
{
    int i;

    for (i = 0; i < steps; i++) {
        mahonyUpdate(s, gyro, accel, dtUs, q);
    }
}

void setUp(void)
{
}

void tearDown(void)
{
}

static void test_identity_level_stays_level(void)
{
    mahonyState_t s;
    quat_t q;
    q15_t gyro[3] = { 0, 0, 0 };
    q15_t accel[3] = { 0, 0, q15FromG(1.0) };
    double roll, pitch, yaw;

    mahonyInit(&s, KP_DEFAULT, KI_DEFAULT, ACCEL_LPF_DEFAULT);
    quatIdentity(&q);
    runSteps(&s, &q, gyro, accel, DT_US, 1000);

    eulerDeg(&q, &roll, &pitch, &yaw);
    assertNear(roll, 0.0, 0.5, "level roll");
    assertNear(pitch, 0.0, 0.5, "level pitch");
    assertNear(yaw, 0.0, 0.5, "level yaw");
}

static void test_twenty_degree_error_converges_in_two_seconds(void)
{
    mahonyState_t s;
    quat_t q;
    q15_t gyro[3] = { 0, 0, 0 };
    q15_t accel[3] = { 0, 0, q15FromG(1.0) };
    double roll, pitch, yaw;

    mahonyInit(&s, KP_DEFAULT, KI_DEFAULT, ACCEL_LPF_DEFAULT);
    quatFromEulerDeg(&q, 20.0, 0.0, 0.0);
    runSteps(&s, &q, gyro, accel, DT_US, 1000);

    eulerDeg(&q, &roll, &pitch, &yaw);
    assertNear(roll, 0.0, 2.0, "20 deg convergence");
    assertNear(pitch, 0.0, 0.5, "20 deg pitch");
}

static void test_ninety_degree_roll_converges(void)
{
    mahonyState_t s;
    quat_t q;
    q15_t gyro[3] = { 0, 0, 0 };
    q15_t accel[3] = { 0, q15FromG(1.0), 0 };
    double roll, pitch, yaw;
    double prev = -1000.0;
    int i;
    int step = 0;
    int settleStep = -1;

    mahonyInit(&s, KP_DEFAULT, KI_DEFAULT, ACCEL_LPF_DEFAULT);
    quatIdentity(&q);

    for (i = 0; i < 1000; i++) {
        mahonyUpdate(&s, gyro, accel, DT_US, &q);
        eulerDeg(&q, &roll, &pitch, &yaw);
        TEST_ASSERT_TRUE_MESSAGE(roll >= prev - 0.01, "roll must not reverse");
        if (settleStep < 0 && roll >= 89.0) {
            settleStep = i;
        }
        prev = roll;
    }

    eulerDeg(&q, &roll, &pitch, &yaw);
    assertNear(roll, 90.0, 1.0, "90 deg roll");
    assertNear(pitch, 0.0, 0.5, "90 deg pitch");
    TEST_ASSERT_TRUE_MESSAGE(settleStep >= 0, "roll never reached 89 deg");
}

static void test_gyro_only_yaw_integrates(void)
{
    mahonyState_t s;
    quat_t q;
    q15_t gyro[3] = { 0, 0, q15FromDps(90.0) };
    q15_t accel[3] = { 0, 0, q15FromG(1.0) };
    double roll, pitch, yaw;

    mahonyInit(&s, KP_DEFAULT, KI_DEFAULT, ACCEL_LPF_DEFAULT);
    quatIdentity(&q);
    runSteps(&s, &q, gyro, accel, DT_US, 500);

    eulerDeg(&q, &roll, &pitch, &yaw);
    assertNear(yaw, 90.0, 0.5, "yaw integration");
    assertNear(roll, 0.0, 0.5, "yaw roll");
    assertNear(pitch, 0.0, 0.5, "yaw pitch");
}

static void test_accel_outside_band_ignored(void)
{
    mahonyState_t s;
    quat_t q;
    q15_t gyro[3] = { 0, 0, 0 };
    q15_t high[3] = { q15FromG(2.0), 0, 0 };
    q15_t low[3] = { q15FromG(0.4), 0, 0 };
    q15_t accel[3] = { 0, q15FromG(1.0), 0 };
    double roll, pitch, yaw;

    mahonyInit(&s, KP_DEFAULT, KI_DEFAULT, ACCEL_LPF_DEFAULT);
    quatIdentity(&q);
    runSteps(&s, &q, gyro, high, DT_US, 100);
    runSteps(&s, &q, gyro, low, DT_US, 100);
    eulerDeg(&q, &roll, &pitch, &yaw);
    assertNear(roll, 0.0, 0.1, "band rejection roll");
    assertNear(pitch, 0.0, 0.1, "band rejection pitch");

    runSteps(&s, &q, gyro, accel, DT_US, 1000);
    eulerDeg(&q, &roll, &pitch, &yaw);
    assertNear(roll, 90.0, 1.0, "valid accel after band rejection");
}

static void test_zero_length_accel_ignored(void)
{
    mahonyState_t s;
    quat_t q;
    q15_t zeroGyro[3] = { 0, 0, 0 };
    q15_t gyro[3] = { q15FromDps(90.0), 0, 0 };
    q15_t zeroAccel[3] = { 0, 0, 0 };
    q15_t accel[3] = { 0, q15FromG(1.0), 0 };
    double roll, pitch, yaw;

    mahonyInit(&s, KP_DEFAULT, KI_DEFAULT, ACCEL_LPF_DEFAULT);
    quatIdentity(&q);
    runSteps(&s, &q, zeroGyro, zeroAccel, DT_US, 100);
    eulerDeg(&q, &roll, &pitch, &yaw);
    assertNear(roll, 0.0, 0.1, "zero accel roll");
    TEST_ASSERT_EQUAL_INT16(0, s.accelFilt[0]);
    TEST_ASSERT_EQUAL_INT16(0, s.accelFilt[1]);
    TEST_ASSERT_EQUAL_INT16(0, s.accelFilt[2]);

    runSteps(&s, &q, gyro, zeroAccel, DT_US, 100);
    eulerDeg(&q, &roll, &pitch, &yaw);
    TEST_ASSERT_TRUE_MESSAGE(roll > 5.0, "gyro must still integrate");

    quatIdentity(&q);
    mahonyReset(&s);
    runSteps(&s, &q, zeroGyro, accel, DT_US, 1000);
    eulerDeg(&q, &roll, &pitch, &yaw);
    assertNear(roll, 90.0, 1.0, "valid accel after zero accel");
}

static void test_zero_and_invalid_dt_ignored(void)
{
    mahonyState_t s;
    quat_t q;
    quat_t before;
    q15_t gyro[3] = { q15FromDps(90.0), 0, 0 };
    q15_t accel[3] = { 0, 0, q15FromG(1.0) };

    mahonyInit(&s, KP_DEFAULT, KI_DEFAULT, ACCEL_LPF_DEFAULT);
    quatIdentity(&q);
    before = q;
    runSteps(&s, &q, gyro, accel, 0, 10);
    TEST_ASSERT_EQUAL_INT32(before.w, q.w);
    TEST_ASSERT_EQUAL_INT32(before.x, q.x);
    TEST_ASSERT_EQUAL_INT32(before.y, q.y);
    TEST_ASSERT_EQUAL_INT32(before.z, q.z);

    runSteps(&s, &q, gyro, accel, 50001, 10);
    TEST_ASSERT_EQUAL_INT32(before.w, q.w);
    TEST_ASSERT_EQUAL_INT32(before.x, q.x);
    TEST_ASSERT_EQUAL_INT32(before.y, q.y);
    TEST_ASSERT_EQUAL_INT32(before.z, q.z);
    TEST_ASSERT_EQUAL_INT16(0, s.accelFilt[2]);

    runSteps(&s, &q, gyro, accel, 1, 1);
    TEST_ASSERT_TRUE_MESSAGE(q.x != before.x, "1 us must integrate");
}

static void test_integral_clamped_to_five_dps(void)
{
    mahonyState_t s;
    quat_t q;
    q15_t zeroGyro[3] = { 0, 0, 0 };
    q15_t pos[3] = { 0, q15FromG(1.0), 0 };
    q15_t neg[3] = { 0, q15FromG(-1.0), 0 };
    int32_t limit = MAHONY_INTEGRAL_LIMIT_DPS * Q16_ONE;

    mahonyInit(&s, 0, Q16_ONE, INT16_MAX);
    quatIdentity(&q);
    runSteps(&s, &q, zeroGyro, pos, 10000, 600);
    TEST_ASSERT_EQUAL_INT32(limit, s.integral[0]);
    TEST_ASSERT_EQUAL_INT32(0, s.integral[1]);
    TEST_ASSERT_EQUAL_INT32(0, s.integral[2]);

    mahonyReset(&s);
    quatIdentity(&q);
    runSteps(&s, &q, zeroGyro, neg, 10000, 600);
    TEST_ASSERT_EQUAL_INT32(-limit, s.integral[0]);
    TEST_ASSERT_EQUAL_INT32(0, s.integral[1]);
    TEST_ASSERT_EQUAL_INT32(0, s.integral[2]);
}

static void test_two_dps_bias_rejected(void)
{
    mahonyState_t s;
    quat_t q;
    q15_t gyro[3] = { q15FromDps(2.0), 0, 0 };
    q15_t accel[3] = { 0, 0, q15FromG(1.0) };
    double roll, pitch, yaw;

    mahonyInit(&s, KP_DEFAULT, KI_DEFAULT, ACCEL_LPF_DEFAULT);
    quatIdentity(&q);
    runSteps(&s, &q, gyro, accel, DT_US, 5000);

    eulerDeg(&q, &roll, &pitch, &yaw);
    assertNear(roll, 0.0, 0.5, "bias residual roll");
    assertNear(pitch, 0.0, 0.5, "bias residual pitch");
    assertNear(yaw, 0.0, 0.5, "bias residual yaw");
}

static void test_reset_keeps_gains(void)
{
    mahonyState_t s;
    quat_t q;
    q15_t gyro[3] = { 0, 0, 0 };
    q15_t accel[3] = { 0, q15FromG(1.0), 0 };

    mahonyInit(&s, KP_DEFAULT, KI_DEFAULT, ACCEL_LPF_DEFAULT);
    quatIdentity(&q);
    runSteps(&s, &q, gyro, accel, 10000, 300);
    TEST_ASSERT_TRUE(s.accelFilt[1] != 0);

    mahonyReset(&s);
    TEST_ASSERT_EQUAL_INT32(KP_DEFAULT, s.kp);
    TEST_ASSERT_EQUAL_INT32(KI_DEFAULT, s.ki);
    TEST_ASSERT_EQUAL_INT16(ACCEL_LPF_DEFAULT, s.accelLpf);
    TEST_ASSERT_EQUAL_INT16(0, s.accelFilt[0]);
    TEST_ASSERT_EQUAL_INT16(0, s.accelFilt[1]);
    TEST_ASSERT_EQUAL_INT16(0, s.accelFilt[2]);
    TEST_ASSERT_EQUAL_INT32(0, s.integral[0]);
    TEST_ASSERT_EQUAL_INT32(0, s.integral[1]);
    TEST_ASSERT_EQUAL_INT32(0, s.integral[2]);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_identity_level_stays_level);
    RUN_TEST(test_twenty_degree_error_converges_in_two_seconds);
    RUN_TEST(test_ninety_degree_roll_converges);
    RUN_TEST(test_gyro_only_yaw_integrates);
    RUN_TEST(test_accel_outside_band_ignored);
    RUN_TEST(test_zero_length_accel_ignored);
    RUN_TEST(test_zero_and_invalid_dt_ignored);
    RUN_TEST(test_integral_clamped_to_five_dps);
    RUN_TEST(test_two_dps_bias_rejected);
    RUN_TEST(test_reset_keeps_gains);
    return UNITY_END();
}
