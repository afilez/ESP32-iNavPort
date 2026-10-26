/*
 * T4 - floating-point reference tests (section 7).
 *
 * Covers conversion round trips, wrap boundaries, tolerance, degree/radian
 * conversion, hand-computed reference filters/integration, the attitude and
 * position reference, fixed-point vs reference error, and the failing-input
 * assertion contract.
 */
#include "unity.h"

#include <limits.h>
#include <math.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include "attitude_ref.h"
#include "float_ref.h"
#include "mahony.h"
#include "nav/position.h"
#include "quat.h"

#define REF_M_PI 3.14159265358979323846

static uint32_t s_nowMs;

uint32_t platformMillis(void)
{
    return s_nowMs;
}

void setUp(void)
{
    s_nowMs = 0U;
    positionRefReset();
}

void tearDown(void)
{
}

static void test_fixed_conversion_round_trip(void)
{
    static const int16_t q15Values[] = {
        INT16_MIN, -16384, -1, 0, 1, 16384, INT16_MAX,
    };
    static const int32_t q16Values[] = {
        INT32_MIN, -1, 0, 1, INT32_MAX, 123456789, -987654321,
    };
    static const int32_t q30Values[] = {
        INT32_MIN, -1, 0, 1, INT32_MAX, 123456789, -987654321,
    };

    for (unsigned i = 0; i < sizeof(q15Values) / sizeof(q15Values[0]); i++) {
        TEST_ASSERT_EQUAL_INT16(q15Values[i],
                                floatRefQ15FromDouble(
                                    floatRefQ15(q15Values[i])));
    }
    for (unsigned i = 0; i < sizeof(q16Values) / sizeof(q16Values[0]); i++) {
        TEST_ASSERT_EQUAL_INT32(q16Values[i],
                                floatRefQ16FromDouble(
                                    floatRefQ16(q16Values[i])));
    }
    for (unsigned i = 0; i < sizeof(q30Values) / sizeof(q30Values[0]); i++) {
        TEST_ASSERT_EQUAL_INT32(q30Values[i],
                                floatRefQ30FromDouble(
                                    floatRefQ30(q30Values[i])));
    }

    TEST_ASSERT_EQUAL_INT32(1, floatRefQ30FromDouble(0.5 / 1073741824.0));
    TEST_ASSERT_EQUAL_INT16(INT16_MAX, floatRefQ15FromDouble(2.0));
    TEST_ASSERT_EQUAL_INT16(INT16_MIN, floatRefQ15FromDouble(-2.0));
    TEST_ASSERT_EQUAL_INT32(INT32_MAX, floatRefQ16FromDouble(1e20));
    TEST_ASSERT_EQUAL_INT32(INT32_MIN, floatRefQ30FromDouble(-1e20));
}

static void test_wrap_boundaries(void)
{
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 0.0, floatRefWrapPi(0.0));
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, -REF_M_PI, floatRefWrapPi(REF_M_PI));
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, -REF_M_PI, floatRefWrapPi(-REF_M_PI));
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, -REF_M_PI,
                              floatRefWrapPi(3.0 * REF_M_PI));
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, REF_M_PI - 1e-6,
                              floatRefWrapPi(REF_M_PI - 1e-6));
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, -REF_M_PI + 1e-6,
                              floatRefWrapPi(-REF_M_PI + 1e-6));

    TEST_ASSERT_DOUBLE_WITHIN(1e-12, -180.0, floatRefWrapDeg(180.0));
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, -180.0, floatRefWrapDeg(-180.0));
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, -180.0, floatRefWrapDeg(540.0));
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, -1.0, floatRefWrapDeg(359.0));

    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 0.2,
                              floatRefWrapDiffRad(REF_M_PI - 0.1,
                                                  -REF_M_PI + 0.1));
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 200.0,
                              floatRefWrapDiffCdeg(35900.0, 100.0));
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 0.0,
                              floatRefWrapDiffDeg(180.0, -180.0));
}

static void test_tolerance_compare(void)
{
    TEST_ASSERT_TRUE(floatRefNear(1.0, 1.0 + 1e-9, 1e-6));
    TEST_ASSERT_FALSE(floatRefNear(1.0, 1.1, 1e-6));
    TEST_ASSERT_TRUE(floatRefNear(-1.0, -1.0 - 1e-9, 1e-6));
    TEST_ASSERT_FALSE(floatRefNear(0.0, 0.0, -1.0));
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 0.25, floatRefDiff(1.0, 0.75));
}

static void test_degrees_radians_round_trip(void)
{
    int cdeg;

    TEST_ASSERT_DOUBLE_WITHIN(1e-12, REF_M_PI, floatRefDegToRad(180.0));
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, -REF_M_PI / 2.0,
                              floatRefDegToRad(-90.0));
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 180.0, floatRefRadToDeg(REF_M_PI));
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, REF_M_PI / 2.0,
                              floatRefCdegToRad(9000));
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 18000.0, floatRefRadToCdeg(REF_M_PI));

    for (cdeg = -18000; cdeg <= 18000; cdeg += 7) {
        TEST_ASSERT_DOUBLE_WITHIN(1e-9, (double)cdeg,
                                  floatRefRadToCdeg(
                                      floatRefCdegToRad(cdeg)));
    }
}

static void test_lpf_hand_computed(void)
{
    double state = 0.0;

    state = floatRefLpf(state, 1.0, 0.25);
    TEST_ASSERT_DOUBLE_WITHIN(1e-15, 0.25, state);
    state = floatRefLpf(state, 1.0, 0.25);
    TEST_ASSERT_DOUBLE_WITHIN(1e-15, 0.4375, state);
    TEST_ASSERT_DOUBLE_WITHIN(1e-15, 10.0, floatRefLpf(10.0, 20.0, 0.0));
    TEST_ASSERT_DOUBLE_WITHIN(1e-15, 20.0, floatRefLpf(10.0, 20.0, 1.0));
}

static void test_quat_integration_hand_computed(void)
{
    const double halfSqrt2 = 0.70710678118654752440;
    double q[4];
    double gyro[3];
    double roll;
    double pitch;
    double yaw;

    quatRefIdentity(q);
    gyro[0] = 90.0;
    gyro[1] = 0.0;
    gyro[2] = 0.0;
    for (int i = 0; i < 1000; i++) {
        quatRefIntegrate(q, gyro, 0.001);
    }
    TEST_ASSERT_DOUBLE_WITHIN(1e-4, halfSqrt2, q[0]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-4, halfSqrt2, q[1]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 0.0, q[2]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 0.0, q[3]);
    quatRefToEulerDeg(q, &roll, &pitch, &yaw);
    TEST_ASSERT_DOUBLE_WITHIN(1e-3, 90.0, roll);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.0, pitch);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.0, yaw);

    quatRefIdentity(q);
    gyro[0] = 0.0;
    gyro[1] = 90.0;
    gyro[2] = 0.0;
    for (int i = 0; i < 1000; i++) {
        quatRefIntegrate(q, gyro, 0.001);
    }
    TEST_ASSERT_DOUBLE_WITHIN(1e-4, halfSqrt2, q[0]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 0.0, q[1]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-4, halfSqrt2, q[2]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 0.0, q[3]);
    quatRefToEulerDeg(q, &roll, &pitch, &yaw);
    TEST_ASSERT_DOUBLE_WITHIN(1e-3, 90.0, pitch);

    quatRefIdentity(q);
    gyro[0] = 0.0;
    gyro[1] = 0.0;
    gyro[2] = 90.0;
    for (int i = 0; i < 1000; i++) {
        quatRefIntegrate(q, gyro, 0.001);
    }
    TEST_ASSERT_DOUBLE_WITHIN(1e-4, halfSqrt2, q[0]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 0.0, q[1]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 0.0, q[2]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-4, halfSqrt2, q[3]);
    quatRefToEulerDeg(q, &roll, &pitch, &yaw);
    TEST_ASSERT_DOUBLE_WITHIN(1e-3, 90.0, yaw);
}

static void test_quat_from_euler_golden(void)
{
    double q[4];
    double roll;
    double pitch;
    double yaw;

    quatRefFromEulerDeg(q, 90.0, 0.0, 0.0);
    quatRefToEulerDeg(q, &roll, &pitch, &yaw);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 90.0, roll);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.0, pitch);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.0, yaw);

    quatRefFromEulerDeg(q, 0.0, 90.0, 0.0);
    quatRefToEulerDeg(q, &roll, &pitch, &yaw);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.0, roll);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 90.0, pitch);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.0, yaw);

    quatRefFromEulerDeg(q, 0.0, 0.0, -10.0);
    quatRefToEulerDeg(q, &roll, &pitch, &yaw);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 350.0, yaw);

    quatRefFromEulerDeg(q, 180.0, 0.0, 0.0);
    quatRefToEulerDeg(q, &roll, &pitch, &yaw);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.0, floatRefWrapDiffDeg(roll, 180.0));
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.0, pitch);
}

static void test_attitude_ref_static_gravity(void)
{
    attitudeRef_t r;
    imuSample_t imu;
    double roll;
    double pitch;
    double yaw;

    memset(&imu, 0, sizeof(imu));
    imu.az = 2048;
    attitudeRefInit(&r);
    for (int i = 0; i < 1000; i++) {
        attitudeRefUpdate(&r, &imu, 0.002);
    }
    attitudeRefEuler(&r, &roll, &pitch, &yaw);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 0.0, roll);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 0.0, pitch);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 0.0, yaw);
}

static void run_gyro_attitude(int16_t gx, int16_t gy, int16_t gz, int axis)
{
    const double halfSqrt2 = 0.70710678118654752440;
    double want[4] = { halfSqrt2, 0.0, 0.0, 0.0 };
    attitudeRef_t r;
    imuSample_t imu;

    want[axis + 1] = halfSqrt2;
    memset(&imu, 0, sizeof(imu));
    imu.gx = gx;
    imu.gy = gy;
    imu.gz = gz;
    attitudeRefInit(&r);
    for (int i = 0; i < 500; i++) {
        attitudeRefUpdate(&r, &imu, 0.002);
    }
    for (int i = 0; i < 4; i++) {
        TEST_ASSERT_DOUBLE_WITHIN(2e-3, want[i], r.q[i]);
    }
}

static void test_attitude_ref_ninety_degree_rotations(void)
{
    run_gyro_attitude(1475, 0, 0, 0);
    run_gyro_attitude(0, 1475, 0, 1);
    run_gyro_attitude(0, 0, 1475, 2);
}

static void test_fixed_vs_reference_attitude_peak_rms(void)
{
    mahonyState_t state;
    quat_t q;
    attitudeRef_t ref;
    imuSample_t imu;
    q15_t gyro[3] = { 0, 0, 0 };
    q15_t accel[3];
    double peak = 0.0;
    double sumSq = 0.0;
    int samples = 0;

    memset(&imu, 0, sizeof(imu));
    imu.ax = 0;
    imu.ay = 700;
    imu.az = 1924;
    accel[0] = imu.ax;
    accel[1] = imu.ay;
    accel[2] = imu.az;

    mahonyInit(&state, 32768, 1311, 7282);
    quatIdentity(&q);
    attitudeRefInit(&ref);

    for (int i = 0; i < 1000; i++) {
        int32_t rollCdeg;
        int32_t pitchCdeg;
        int32_t yawCdeg;
        double rollRef;
        double pitchRef;
        double yawRef;
        double rollErr;
        double pitchErr;

        mahonyUpdate(&state, gyro, accel, 2000, &q);
        quatToEuler(&q, &rollCdeg, &pitchCdeg, &yawCdeg);
        attitudeRefUpdate(&ref, &imu, 0.002);
        attitudeRefEuler(&ref, &rollRef, &pitchRef, &yawRef);

        rollErr = floatRefWrapDiffDeg((double)rollCdeg / 100.0, rollRef);
        pitchErr = floatRefWrapDiffDeg((double)pitchCdeg / 100.0, pitchRef);
        if (rollErr > peak) {
            peak = rollErr;
        }
        if (pitchErr > peak) {
            peak = pitchErr;
        }
        sumSq += rollErr * rollErr + pitchErr * pitchErr;
        samples += 2;
    }

    {
        int32_t rollCdeg;
        int32_t pitchCdeg;
        int32_t yawCdeg;
        double rollRef;
        double pitchRef;
        double yawRef;

        quatToEuler(&q, &rollCdeg, &pitchCdeg, &yawCdeg);
        attitudeRefEuler(&ref, &rollRef, &pitchRef, &yawRef);
        TEST_ASSERT_DOUBLE_WITHIN(1.0, 20.0, (double)rollCdeg / 100.0);
        TEST_ASSERT_DOUBLE_WITHIN(1.0, 20.0, rollRef);
    }

    TEST_ASSERT_TRUE(peak <= 0.5);
    TEST_ASSERT_TRUE(sqrt(sumSq / (double)samples) <= 0.25);
}

static void test_position_ref_one_km_track(void)
{
    gnssFix_t fix;
    const position_t *pos;
    double northM = 0.0;
    double eastM = 0.0;
    const double stepE7 = 4500.0;

    memset(&fix, 0, sizeof(fix));
    fix.fixType = 3U;
    fix.valid = true;
    fix.timestampMs = 1000U;
    s_nowMs = 1000U;
    positionInit(NULL);
    positionUpdate(&fix);
    positionRefInit(0.0, 0.0);
    positionRefUpdate(0.0, 0.0, &northM, &eastM);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 0.0, northM);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 0.0, eastM);

    for (int i = 1; i <= 20; i++) {
        fix.latE7 = (int32_t)(stepE7 * (double)i);
        fix.lonE7 = (int32_t)(stepE7 * (double)i);
        fix.timestampMs = 1000U + (uint32_t)i * 100U;
        s_nowMs = fix.timestampMs;
        positionUpdate(&fix);
        positionRefUpdate((double)fix.latE7, (double)fix.lonE7, &northM,
                          &eastM);
    }

    pos = positionGet();
    TEST_ASSERT_DOUBLE_WITHIN(2.0, northM, (double)pos->northCm / 100.0);
    TEST_ASSERT_DOUBLE_WITHIN(2.0, eastM, (double)pos->eastCm / 100.0);
    TEST_ASSERT_TRUE(fabs(northM) > 900.0);
    TEST_ASSERT_TRUE(fabs(eastM) > 900.0);
}

static void test_position_ref_implicit_origin(void)
{
    const double originLat = 480000000.0;
    const double originLon = 110000000.0;
    double northM;
    double eastM;

    positionRefReset();
    positionRefUpdate(originLat, originLon, &northM, &eastM);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 0.0, northM);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 0.0, eastM);

    positionRefUpdate(originLat + 100000.0, originLon + 100000.0, &northM,
                      &eastM);
    TEST_ASSERT_DOUBLE_WITHIN(
        1e-9, floatRefNorthM(originLat + 100000.0, originLat), northM);
    TEST_ASSERT_DOUBLE_WITHIN(
        1e-9, floatRefEastM(originLon + 100000.0, originLon, originLat),
        eastM);
}

static bool childAborts(void (*fn)(void))
{
    pid_t pid = fork();
    int status;

    if (pid < 0) {
        return false;
    }
    if (pid == 0) {
        fn();
        _exit(0);
    }
    if (waitpid(pid, &status, 0) != pid) {
        return false;
    }
    return WIFSIGNALED(status) && WTERMSIG(status) == SIGABRT;
}

static void call_dt_zero(void)
{
    attitudeRef_t r;
    imuSample_t imu;

    memset(&imu, 0, sizeof(imu));
    attitudeRefInit(&r);
    attitudeRefUpdate(&r, &imu, 0.0);
}

static void call_dt_negative(void)
{
    attitudeRef_t r;
    imuSample_t imu;

    memset(&imu, 0, sizeof(imu));
    attitudeRefInit(&r);
    attitudeRefUpdate(&r, &imu, -1e-3);
}

static void call_dt_twenty_ms(void)
{
    attitudeRef_t r;
    imuSample_t imu;

    memset(&imu, 0, sizeof(imu));
    attitudeRefInit(&r);
    attitudeRefUpdate(&r, &imu, 0.02);
}

static void call_position_lat_range(void)
{
    double northM;
    double eastM;

    positionRefInit(0.0, 0.0);
    positionRefUpdate(900000001.0, 0.0, &northM, &eastM);
}

static void call_position_lon_range(void)
{
    double northM;
    double eastM;

    positionRefInit(0.0, 0.0);
    positionRefUpdate(0.0, 1800000001.0, &northM, &eastM);
}

static void call_non_finite_quaternion(void)
{
    attitudeRef_t r;
    double roll;
    double pitch;
    double yaw;

    attitudeRefInit(&r);
    r.q[0] = NAN;
    attitudeRefEuler(&r, &roll, &pitch, &yaw);
}

static void test_failing_inputs_abort(void)
{
    TEST_ASSERT_TRUE(childAborts(call_dt_zero));
    TEST_ASSERT_TRUE(childAborts(call_dt_negative));
    TEST_ASSERT_TRUE(childAborts(call_dt_twenty_ms));
    TEST_ASSERT_TRUE(childAborts(call_position_lat_range));
    TEST_ASSERT_TRUE(childAborts(call_position_lon_range));
    TEST_ASSERT_TRUE(childAborts(call_non_finite_quaternion));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_fixed_conversion_round_trip);
    RUN_TEST(test_wrap_boundaries);
    RUN_TEST(test_tolerance_compare);
    RUN_TEST(test_degrees_radians_round_trip);
    RUN_TEST(test_lpf_hand_computed);
    RUN_TEST(test_quat_integration_hand_computed);
    RUN_TEST(test_quat_from_euler_golden);
    RUN_TEST(test_attitude_ref_static_gravity);
    RUN_TEST(test_attitude_ref_ninety_degree_rotations);
    RUN_TEST(test_fixed_vs_reference_attitude_peak_rms);
    RUN_TEST(test_position_ref_one_km_track);
    RUN_TEST(test_position_ref_implicit_origin);
    RUN_TEST(test_failing_inputs_abort);
    return UNITY_END();
}
