/*
 * M4 - Attitude service host tests.
 *
 * Samples are injected through the S4 sensor bus and the mock I2C HAL; the
 * attitude service itself never accesses the bus.
 */
#include "unity.h"

#include <math.h>
#include <stdint.h>

#include "attitude.h"
#include "fake_clock.h"
#include "fc/hil.h"
#include "fixed.h"
#include "gyro_analysis.h"
#include "mahony.h"
#include "mocks/mock_i2c.h"
#include "param.h"
#include "sensor_bus.h"
#include "sensors/accgyro_mpu_common.h"
#include "units.h"

void sensorBusTestReset(void);

#define ACCEL_LEVEL_RAW 2048
#define DT_US 2000U

#define FAKE_CLOCK_ORIGIN_MS 1000U

static uint32_t s_usAdvance;

uint32_t platformMillis(void)
{
    return fakeClockNowMs();
}

uint32_t platformMicros(void)
{
    uint32_t now = fakeClockNowUs();

    fakeClockAdvanceUs(s_usAdvance);
    return now;
}

static void set16(uint8_t addr, uint8_t reg, int16_t value)
{
    mockI2cSetRegister(addr, reg, (uint8_t)((uint16_t)value >> 8));
    mockI2cSetRegister(addr, (uint8_t)(reg + 1),
                       (uint8_t)((uint16_t)value & 0xFF));
}

static void setBurst(int16_t ax, int16_t ay, int16_t az, int16_t gx,
                     int16_t gy, int16_t gz)
{
    set16(0x68, 0x3B, ax);
    set16(0x68, 0x3D, ay);
    set16(0x68, 0x3F, az);
    set16(0x68, 0x41, 0);
    set16(0x68, 0x43, gx);
    set16(0x68, 0x45, gy);
    set16(0x68, 0x47, gz);
}

static void setQmcData(int16_t x, int16_t y, int16_t z)
{
    mockI2cSetRegister(0x0D, 0x00, (uint8_t)((uint16_t)x & 0xFF));
    mockI2cSetRegister(0x0D, 0x01, (uint8_t)((uint16_t)x >> 8));
    mockI2cSetRegister(0x0D, 0x02, (uint8_t)((uint16_t)y & 0xFF));
    mockI2cSetRegister(0x0D, 0x03, (uint8_t)((uint16_t)y >> 8));
    mockI2cSetRegister(0x0D, 0x04, (uint8_t)((uint16_t)z & 0xFF));
    mockI2cSetRegister(0x0D, 0x05, (uint8_t)((uint16_t)z >> 8));
}

static void addQmcMag(int16_t x, int16_t y, int16_t z)
{
    mockI2cSetDevice(0x0D, true);
    mockI2cSetRegister(0x0D, 0x0D, 0xFF);
    setQmcData(x, y, z);
}

static void startBus(void)
{
    TEST_ASSERT_TRUE(sensorBusInit());
    TEST_ASSERT_TRUE(attitudeInit());
}

static void step(uint32_t dtUs)
{
    fakeClockAdvanceUs(dtUs);
    sensorBusProcess500Hz();
    attitudeUpdate();
}

static void assertSnapshotConsistent(const attitudeSnapshot_t *snap)
{
    int32_t roll;
    int32_t pitch;
    int32_t yaw;
    double norm;

    quatToEuler(&snap->q, &roll, &pitch, &yaw);
    /* iNav internal Euler: quatToEuler() extracts roll/pitch directly and its
     * yaw is already the wrapped compass heading (imu.c:568,571-572), so the
     * publication carries all three through unchanged. */
    TEST_ASSERT_EQUAL_INT32(roll, snap->rollCentideg);
    TEST_ASSERT_EQUAL_INT32(pitch, snap->pitchCentideg);
    TEST_ASSERT_EQUAL_INT32(yaw, snap->yawCentideg);

    TEST_ASSERT_TRUE(snap->rollCentideg >= -18000);
    TEST_ASSERT_TRUE(snap->rollCentideg <= 18000);
    TEST_ASSERT_TRUE(snap->pitchCentideg >= -9000);
    TEST_ASSERT_TRUE(snap->pitchCentideg <= 9000);
    TEST_ASSERT_TRUE(snap->yawCentideg >= 0);
    TEST_ASSERT_TRUE(snap->yawCentideg <= 35999);

    norm = (double)snap->q.w * (double)snap->q.w +
           (double)snap->q.x * (double)snap->q.x +
           (double)snap->q.y * (double)snap->q.y +
           (double)snap->q.z * (double)snap->q.z;
    TEST_ASSERT_TRUE(fabs(norm - 1152921504606846976.0) < 4.0e12);
}

void setUp(void)
{
    mockI2cReset();
    mockI2cSetDevice(0x68, true);
    mockI2cSetRegister(0x68, 0x75, 0x68);
    fakeClockReset(FAKE_CLOCK_ORIGIN_MS);
    s_usAdvance = 0;
    (void)paramInit();
    sensorBusTestReset();
    hilInit();
}

void tearDown(void)
{
}

static void test_identity_level_stays_level(void)
{
    attitudeSnapshot_t snap;
    int i;

    setBurst(0, 0, ACCEL_LEVEL_RAW, 0, 0, 0);
    startBus();

    for (i = 0; i < 100; i++) {
        step(DT_US);
    }

    TEST_ASSERT_TRUE(attitudeGetSnapshot(&snap));
    TEST_ASSERT_TRUE(snap.valid);
    TEST_ASSERT_INT32_WITHIN(50, 0, snap.rollCentideg);
    TEST_ASSERT_INT32_WITHIN(50, 0, snap.pitchCentideg);
    TEST_ASSERT_INT32_WITHIN(50, 0, snap.yawCentideg);
    TEST_ASSERT_EQUAL_UINT32(0, attitudeMissedDeadlines());
    assertSnapshotConsistent(&snap);
}

static void test_tilt_converges_and_matches_m2_conversion(void)
{
    attitudeSnapshot_t snap;
    int32_t roll;
    int32_t pitch;
    int32_t yaw;
    int i;

    setBurst(0, ACCEL_LEVEL_RAW, 0, 0, 0, 0);
    startBus();

    for (i = 0; i < 1000; i++) {
        step(DT_US);
    }

    TEST_ASSERT_TRUE(attitudeGetSnapshot(&snap));
    TEST_ASSERT_TRUE(snap.valid);
    /* Gravity along +Y converges the internal Euler to +9000 cdeg roll; the
     * iNav publication carries roll through unchanged. */
    TEST_ASSERT_INT32_WITHIN(200, 9000, snap.rollCentideg);
    TEST_ASSERT_INT32_WITHIN(100, 0, snap.pitchCentideg);
    TEST_ASSERT_INT32_WITHIN(100, 0, snap.yawCentideg);

    quatToEuler(&snap.q, &roll, &pitch, &yaw);
    TEST_ASSERT_EQUAL_INT32(roll, snap.rollCentideg);
    TEST_ASSERT_EQUAL_INT32(pitch, snap.pitchCentideg);
    TEST_ASSERT_EQUAL_INT32(yaw, snap.yawCentideg);
}

static void test_publication_uses_inav_euler(void)
{
    attitudeSnapshot_t snap;
    int32_t qRoll;
    int32_t qPitch;
    int32_t qYaw;

    /* Pure internal roll: gravity along +Y converges the internal quaternion
     * to a positive roll, which iNav publishes unchanged (right-wing-down
     * positive). */
    setBurst(0, ACCEL_LEVEL_RAW, 0, 0, 0, 0);
    startBus();
    for (int i = 0; i < 1000; i++) {
        step(DT_US);
    }
    TEST_ASSERT_TRUE(attitudeGetSnapshot(&snap));
    TEST_ASSERT_TRUE(snap.valid);
    quatToEuler(&snap.q, &qRoll, &qPitch, &qYaw);
    TEST_ASSERT_TRUE(qRoll > 8000);
    TEST_ASSERT_EQUAL_INT32(qRoll, snap.rollCentideg);
    TEST_ASSERT_TRUE(snap.rollCentideg > 0);

    /* Pure body z rate: a positive z rate leaves roll and pitch level and
     * integrates the internal yaw positive.  iNav exposes the compass heading
     * yaw = -atan2(R10, R00) wrapped into 0..35999 (imu.c:568,571-572), which
     * quatToEuler() already returns, so publication must not invert it again. */
    sensorBusTestReset();
    setBurst(0, 0, ACCEL_LEVEL_RAW, 0, 0, 1638); /* 100 dps */
    startBus();
    for (int i = 0; i < 500; i++) {
        step(DT_US);
    }
    TEST_ASSERT_TRUE(attitudeGetSnapshot(&snap));
    TEST_ASSERT_TRUE(snap.valid);
    quatToEuler(&snap.q, &qRoll, &qPitch, &qYaw);
    TEST_ASSERT_TRUE(qYaw > 26000);
    TEST_ASSERT_TRUE(qYaw < 28000);
    TEST_ASSERT_EQUAL_INT32(qYaw, snap.yawCentideg);
    TEST_ASSERT_INT32_WITHIN(500, 0, snap.rollCentideg);
    TEST_ASSERT_INT32_WITHIN(500, 0, snap.pitchCentideg);
}

/*
 * A pure internal standard +30 deg yaw is the iNav compass heading 330 deg
 * (imu.c:568,571-572): a positive body z rate turns clockwise-negative, so
 * +30 deg of internal yaw is published as 330.00 deg, not 30.00 deg.
 */
static void test_publication_pure_yaw_30_deg_is_compass_330(void)
{
    attitudeSnapshot_t snap;
    int32_t qRoll;
    int32_t qPitch;
    int32_t qYaw;
    int32_t applied = 0;
    int i;

    /* The notch filter's start-up transient would bias the integrated angle;
     * the publication convention is what this test isolates. */
    TEST_ASSERT_TRUE(paramSet("dynamic_gyro_notch_enabled", 0, &applied));
    setBurst(0, 0, ACCEL_LEVEL_RAW, 0, 0, 1638); /* 100 dps about +Z */
    startBus();
    for (i = 0; i < 150; i++) { /* 100 dps * 0.3 s = 30 deg */
        step(DT_US);
    }

    TEST_ASSERT_TRUE(attitudeGetSnapshot(&snap));
    TEST_ASSERT_TRUE(snap.valid);
    quatToEuler(&snap.q, &qRoll, &qPitch, &qYaw);
    TEST_ASSERT_INT32_WITHIN(100, 33000, qYaw);
    TEST_ASSERT_EQUAL_INT32(qYaw, snap.yawCentideg);
    TEST_ASSERT_INT32_WITHIN(100, 33000, snap.yawCentideg);
}

static void test_missing_imu_reports_invalid(void)
{
    attitudeSnapshot_t snap;

    mockI2cSetDevice(0x68, false);
    TEST_ASSERT_FALSE(sensorBusInit());
    TEST_ASSERT_FALSE(attitudeInit());
    TEST_ASSERT_TRUE(attitudeGetSnapshot(&snap));
    TEST_ASSERT_FALSE(snap.valid);
    TEST_ASSERT_FALSE(attitudeGetSnapshot(NULL));
}

static void test_sample_older_than_twenty_ms_is_stale(void)
{
    attitudeSnapshot_t fresh;
    attitudeSnapshot_t stale;
    int i;

    setBurst(0, 0, ACCEL_LEVEL_RAW, 0, 0, 0);
    startBus();
    for (i = 0; i < 5; i++) {
        step(DT_US);
    }
    TEST_ASSERT_TRUE(attitudeGetSnapshot(&fresh));
    TEST_ASSERT_TRUE(fresh.valid);

    fakeClockAdvanceUs(21000U);
    attitudeUpdate();

    TEST_ASSERT_TRUE(attitudeGetSnapshot(&stale));
    TEST_ASSERT_FALSE(stale.valid);
    TEST_ASSERT_EQUAL_UINT32(fresh.timestampMs, stale.timestampMs);
    TEST_ASSERT_EQUAL_INT32(fresh.rollCentideg, stale.rollCentideg);
    TEST_ASSERT_EQUAL_INT32(fresh.pitchCentideg, stale.pitchCentideg);
    TEST_ASSERT_EQUAL_INT32(fresh.yawCentideg, stale.yawCentideg);
}

static void test_deadline_overrun_counts_once_and_publishes(void)
{
    attitudeSnapshot_t snap;
    uint32_t before;

    setBurst(0, 0, ACCEL_LEVEL_RAW, 0, 0, 0);
    startBus();
    sensorBusProcess500Hz();
    before = attitudeMissedDeadlines();

    s_usAdvance = 3000;
    attitudeUpdate();
    s_usAdvance = 0;

    TEST_ASSERT_EQUAL_UINT32(before + 1, attitudeMissedDeadlines());
    TEST_ASSERT_TRUE(attitudeGetSnapshot(&snap));
    TEST_ASSERT_TRUE(snap.valid);
    /* sensorBusInit() spent the MPU6050 150 ms settle before this sample. */
    TEST_ASSERT_EQUAL_UINT32(FAKE_CLOCK_ORIGIN_MS + MPU6050_RESET_SETTLE_MS,
                             snap.timestampMs);
}

static void test_unchanged_sample_skips_integration_and_deadline(void)
{
    attitudeSnapshot_t first;
    attitudeSnapshot_t again;
    uint32_t missed;
    int calls;

    setBurst(0, 0, ACCEL_LEVEL_RAW, 0, 0, 0);
    startBus();
    sensorBusProcess500Hz();
    attitudeUpdate();
    TEST_ASSERT_TRUE(attitudeGetSnapshot(&first));

    missed = attitudeMissedDeadlines();
    calls = mockI2cCallCount();
    s_usAdvance = 3000;
    attitudeUpdate();
    s_usAdvance = 0;

    TEST_ASSERT_EQUAL_UINT32(missed, attitudeMissedDeadlines());
    TEST_ASSERT_EQUAL_INT(calls, mockI2cCallCount());
    TEST_ASSERT_TRUE(attitudeGetSnapshot(&again));
    TEST_ASSERT_TRUE(again.valid);
    TEST_ASSERT_EQUAL_UINT32(first.timestampMs, again.timestampMs);
    TEST_ASSERT_EQUAL_INT32(first.rollCentideg, again.rollCentideg);
    TEST_ASSERT_EQUAL_INT32(first.pitchCentideg, again.pitchCentideg);
    TEST_ASSERT_EQUAL_INT32(first.yawCentideg, again.yawCentideg);
}

static void test_seqlock_snapshot_is_never_internally_torn(void)
{
    attitudeSnapshot_t first;
    attitudeSnapshot_t snap;
    int i;

    setBurst(0, ACCEL_LEVEL_RAW, 0, 0, 0, 0);
    startBus();
    for (i = 0; i < 10; i++) {
        step(DT_US);
    }
    TEST_ASSERT_TRUE(attitudeGetSnapshot(&first));

    for (i = 0; i < 1000; i++) {
        TEST_ASSERT_TRUE(attitudeGetSnapshot(&snap));
        assertSnapshotConsistent(&snap);
        TEST_ASSERT_EQUAL_INT32(first.rollCentideg, snap.rollCentideg);
        TEST_ASSERT_EQUAL_INT32(first.pitchCentideg, snap.pitchCentideg);
        TEST_ASSERT_EQUAL_INT32(first.yawCentideg, snap.yawCentideg);
        TEST_ASSERT_EQUAL_UINT32(first.timestampMs, snap.timestampMs);
    }
}

#define TONE_STEPS 800
#define TONE_MEASURE_STEPS 120
#define TONE_AMPLITUDE 2500
#define TONE_PI 3.14159265358979323846
#define TONE_SAMPLE_HZ 500.0

static int16_t toneSample(int n)
{
    double t = (double)n / TONE_SAMPLE_HZ;
    double value = TONE_AMPLITUDE * sin(2.0 * TONE_PI * 62.5 * t) +
                   TONE_AMPLITUDE * sin(2.0 * TONE_PI * 93.75 * t) +
                   TONE_AMPLITUDE * sin(2.0 * TONE_PI * 31.25 * t);

    return (int16_t)lround(value);
}

static int32_t currentRoll(void)
{
    attitudeSnapshot_t snap;

    TEST_ASSERT_TRUE(attitudeGetSnapshot(&snap));
    return snap.rollCentideg;
}

static void runTone(int steps, int32_t *minRoll, int32_t *maxRoll)
{
    int32_t min = INT32_MAX;
    int32_t max = INT32_MIN;

    for (int i = 0; i < steps; i++) {
        setBurst(0, 0, ACCEL_LEVEL_RAW, toneSample(i), 0, 0);
        step(DT_US);
        if (i >= steps - TONE_MEASURE_STEPS) {
            int32_t roll = currentRoll();

            if (roll < min) {
                min = roll;
            }
            if (roll > max) {
                max = roll;
            }
        }
    }
    *minRoll = min;
    *maxRoll = max;
}

static void test_gyro_filter_default_is_enabled_and_zero_input_is_level(void)
{
    attitudeSnapshot_t snap;
    int32_t enabled = 0;

    TEST_ASSERT_TRUE(paramGet("dynamic_gyro_notch_enabled", &enabled));
    TEST_ASSERT_EQUAL_INT32(1, enabled);

    setBurst(0, 0, ACCEL_LEVEL_RAW, 0, 0, 0);
    startBus();
    TEST_ASSERT_EQUAL_UINT32(0, attitudeGyroFilterRetunes());

    for (int i = 0; i < 200; i++) {
        step(DT_US);
    }

    TEST_ASSERT_TRUE(attitudeGetSnapshot(&snap));
    TEST_ASSERT_TRUE(snap.valid);
    TEST_ASSERT_INT32_WITHIN(50, 0, snap.rollCentideg);
    TEST_ASSERT_INT32_WITHIN(50, 0, snap.pitchCentideg);
    TEST_ASSERT_INT32_WITHIN(50, 0, snap.yawCentideg);
    TEST_ASSERT_EQUAL_UINT32(0, attitudeMissedDeadlines());
    TEST_ASSERT_EQUAL_UINT32(0, attitudeGyroFilterRetunes());
}

static void test_disabled_gyro_filter_is_bit_exact_bypass(void)
{
    mahonyState_t ref;
    quat_t refQ;
    q15_t refGyro[3];
    q15_t refAccel[3];
    attitudeSnapshot_t snap;
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("dynamic_gyro_notch_enabled", 0, &applied));
    TEST_ASSERT_EQUAL_INT32(0, applied);

    setBurst(0, 0, ACCEL_LEVEL_RAW, 0, 0, 0);
    startBus();

    /* iNav 8.0 settings.yaml ahrs_dcm_kp 2000, ahrs_dcm_ki 50 */
    mahonyInit(&ref, 13107, 328, 7282);
    quatIdentity(&refQ);
    refAccel[0] = 0;
    refAccel[1] = 0;
    refAccel[2] = q15Mul(ACCEL_LEVEL_RAW, 32767);

    for (int i = 0; i < 300; i++) {
        int16_t gx = (int16_t)(((i * 37) % 2001) - 1000);
        int16_t gy = (int16_t)(((i * 53) % 1601) - 800);
        int16_t gz = (int16_t)(((i * 29) % 1201) - 600);

        setBurst(0, 0, ACCEL_LEVEL_RAW, gx, gy, gz);
        step(DT_US);

        refGyro[0] = gx;
        refGyro[1] = gy;
        refGyro[2] = gz;
        mahonyUpdate(&ref, refGyro, refAccel, DT_US, &refQ);
        quatNormalize(&refQ);

        TEST_ASSERT_TRUE(attitudeGetSnapshot(&snap));
        TEST_ASSERT_EQUAL_INT32(refQ.w, snap.q.w);
        TEST_ASSERT_EQUAL_INT32(refQ.x, snap.q.x);
        TEST_ASSERT_EQUAL_INT32(refQ.y, snap.q.y);
        TEST_ASSERT_EQUAL_INT32(refQ.z, snap.q.z);
    }

    TEST_ASSERT_EQUAL_UINT32(0, attitudeGyroFilterRetunes());
}

static void test_tone_is_attenuated_through_attitude_update(void)
{
    int32_t minRoll;
    int32_t maxRoll;
    int32_t disabledRange;
    int32_t enabledRange;
    int32_t applied = 0;
    uint16_t centres[GYRO_NOTCH_PEAK_COUNT];

    TEST_ASSERT_TRUE(paramSet("dynamic_gyro_notch_enabled", 0, &applied));
    setBurst(0, 0, ACCEL_LEVEL_RAW, 0, 0, 0);
    startBus();
    runTone(TONE_STEPS, &minRoll, &maxRoll);
    disabledRange = maxRoll - minRoll;

    sensorBusTestReset();
    TEST_ASSERT_TRUE(paramSet("dynamic_gyro_notch_enabled", 1, &applied));
    setBurst(0, 0, ACCEL_LEVEL_RAW, 0, 0, 0);
    startBus();
    runTone(TONE_STEPS, &minRoll, &maxRoll);
    enabledRange = maxRoll - minRoll;

    TEST_ASSERT_TRUE(disabledRange > 0);
    TEST_ASSERT_TRUE(enabledRange * 2 < disabledRange);

    TEST_ASSERT_TRUE(gyroAnalysisGetCentres(0, centres));
    TEST_ASSERT_UINT16_WITHIN(16, 125, centres[0]);
    TEST_ASSERT_UINT16_WITHIN(16, 250, centres[1]);
    TEST_ASSERT_UINT16_WITHIN(16, 375, centres[2]);
}

static void test_config_change_retunes_without_attitude_discontinuity(void)
{
    attitudeSnapshot_t before;
    attitudeSnapshot_t after;
    int32_t applied = 0;

    setBurst(0, ACCEL_LEVEL_RAW, 0, 0, 0, 0);
    startBus();
    for (int i = 0; i < 1000; i++) {
        step(DT_US);
    }
    TEST_ASSERT_TRUE(attitudeGetSnapshot(&before));
    TEST_ASSERT_EQUAL_UINT32(0, attitudeGyroFilterRetunes());

    TEST_ASSERT_TRUE(paramSet("dynamic_gyro_notch_q", 800, &applied));
    TEST_ASSERT_EQUAL_INT32(800, applied);
    setBurst(0, ACCEL_LEVEL_RAW, 0, 0, 0, 0);
    step(DT_US);

    TEST_ASSERT_TRUE(attitudeGetSnapshot(&after));
    TEST_ASSERT_EQUAL_UINT32(1, attitudeGyroFilterRetunes());
    TEST_ASSERT_INT32_WITHIN(100, before.rollCentideg, after.rollCentideg);
    TEST_ASSERT_INT32_WITHIN(100, before.pitchCentideg, after.pitchCentideg);
    TEST_ASSERT_INT32_WITHIN(100, before.yawCentideg, after.yawCentideg);
}

static void startHilSession(uint16_t flags)
{
    TEST_ASSERT_TRUE(hilSetActive(true));
    hilSetSimulatorFlags(flags);
}

static void test_hil_truth_drives_snapshot_without_mahony(void)
{
    attitudeSnapshot_t snap;
    int32_t roll;
    int32_t pitch;
    int32_t yaw;

    setBurst(0, 0, ACCEL_LEVEL_RAW, 0, 0, 0);
    startBus();
    startHilSession(0x01);
    hilInjectAttitudeTruth(3000, -2000, 4500);
    attitudeUpdate();

    TEST_ASSERT_TRUE(attitudeGetSnapshot(&snap));
    TEST_ASSERT_TRUE(snap.valid);
    TEST_ASSERT_EQUAL_INT32(3000, snap.rollCentideg);
    /* iNav HIL truth is the iNav internal Euler (INAV-X-Plane-HITL
     * simData.cpp:318-323); the snapshot stores it unchanged and the rebuilt
     * quaternion round-trips it through the -yaw half-angle (imu.c:244-245). */
    TEST_ASSERT_EQUAL_INT32(-2000, snap.pitchCentideg);
    TEST_ASSERT_EQUAL_INT32(4500, snap.yawCentideg);

    quatToEuler(&snap.q, &roll, &pitch, &yaw);
    TEST_ASSERT_INT32_WITHIN(3, 3000, roll);
    TEST_ASSERT_INT32_WITHIN(3, -2000, pitch);
    TEST_ASSERT_INT32_WITHIN(3, 4500, yaw);
    hilSetActive(false);
}

static void test_hil_truth_25ms_cadence_stays_valid(void)
{
    attitudeSnapshot_t snap;

    setBurst(0, 0, ACCEL_LEVEL_RAW, 0, 0, 0);
    startBus();
    startHilSession(0x01);
    hilInjectAttitudeTruth(1000, 0, 0);
    attitudeUpdate();

    fakeClockAdvanceUs(25000U);
    attitudeUpdate();
    TEST_ASSERT_TRUE(attitudeGetSnapshot(&snap));
    TEST_ASSERT_TRUE(snap.valid);
    TEST_ASSERT_EQUAL_INT32(1000, snap.rollCentideg);

    fakeClockAdvanceUs(26000U);
    attitudeUpdate();
    TEST_ASSERT_TRUE(attitudeGetSnapshot(&snap));
    TEST_ASSERT_FALSE(snap.valid);
    hilSetActive(false);
}

static void test_hil_truth_missing_is_invalid(void)
{
    attitudeSnapshot_t snap;

    setBurst(0, 0, ACCEL_LEVEL_RAW, 0, 0, 0);
    startBus();
    startHilSession(0x01);
    attitudeUpdate();

    TEST_ASSERT_TRUE(attitudeGetSnapshot(&snap));
    TEST_ASSERT_FALSE(snap.valid);
    hilSetActive(false);
}

static void test_hil_use_imu_integrates_actual_25ms_dt(void)
{
    attitudeSnapshot_t snap;
    imuSample_t imu = { 0 };
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("dynamic_gyro_notch_enabled", 0, &applied));
    setBurst(0, 0, ACCEL_LEVEL_RAW, 0, 0, 0);
    startBus();
    startHilSession(0x01 | HIL_FLAG_USE_IMU);

    imu.az = ACCEL_LEVEL_RAW;
    imu.gx = (int16_t)((200L * 32768L) / 2000L);
    hilInjectImu(&imu);

    fakeClockAdvanceUs(25000U);
    attitudeUpdate();

    TEST_ASSERT_TRUE(attitudeGetSnapshot(&snap));
    TEST_ASSERT_TRUE(snap.valid);
    /* 200 dps over 25 ms is 5 deg before the accel correction; a 2 ms
     * fallback would integrate only 0.4 deg.  iNav publishes the extracted
     * roll unchanged, so a positive gx rate yields a positive roll. */
    TEST_ASSERT_TRUE(snap.rollCentideg > 100);
    TEST_ASSERT_TRUE(snap.rollCentideg < 800);
    hilSetActive(false);
}

static void test_hil_exit_resets_attitude_to_hardware(void)
{
    attitudeSnapshot_t snap;
    int i;

    setBurst(0, 0, ACCEL_LEVEL_RAW, 0, 0, 0);
    startBus();
    for (i = 0; i < 50; i++) {
        step(DT_US);
    }

    startHilSession(0x01);
    hilInjectAttitudeTruth(9000, 0, 0);
    attitudeUpdate();
    TEST_ASSERT_TRUE(attitudeGetSnapshot(&snap));
    TEST_ASSERT_TRUE(snap.valid);
    TEST_ASSERT_INT32_WITHIN(3, 9000, snap.rollCentideg);

    /* Let the cached hardware sample age past the 20 ms hardware gate. */
    fakeClockAdvanceMs(100U);
    hilSetActive(false);
    attitudeUpdate();

    TEST_ASSERT_TRUE(attitudeGetSnapshot(&snap));
    TEST_ASSERT_FALSE(snap.valid);
    TEST_ASSERT_INT32_WITHIN(50, 0, snap.rollCentideg);
    TEST_ASSERT_INT32_WITHIN(50, 0, snap.pitchCentideg);

    setBurst(0, 0, ACCEL_LEVEL_RAW, 0, 0, 0);
    step(DT_US);

    TEST_ASSERT_TRUE(attitudeGetSnapshot(&snap));
    TEST_ASSERT_TRUE(snap.valid);
    TEST_ASSERT_INT32_WITHIN(100, 0, snap.rollCentideg);
    TEST_ASSERT_INT32_WITHIN(100, 0, snap.pitchCentideg);
    TEST_ASSERT_INT32_WITHIN(100, 0, snap.yawCentideg);
}


static void test_initial_attitude_is_identity_with_inverted_gravity(void)
{
    attitudeSnapshot_t snap;

    setBurst(0, 0, -ACCEL_LEVEL_RAW, 0, 0, 0);
    startBus();
    step(DT_US);

    TEST_ASSERT_TRUE(attitudeGetSnapshot(&snap));
    TEST_ASSERT_TRUE(snap.valid);
    /* iNav quaternionInitUnit(); the first sample must not invent a 180 deg
     * roll from gravity.  Mahony converges from identity afterwards. */
    TEST_ASSERT_INT32_WITHIN(100, 0, snap.rollCentideg);
    TEST_ASSERT_INT32_WITHIN(100, 0, snap.pitchCentideg);
    TEST_ASSERT_INT32_WITHIN(100, 0, snap.yawCentideg);
}

static void test_initial_attitude_is_identity_with_forward_gravity(void)
{
    attitudeSnapshot_t snap;

    setBurst(ACCEL_LEVEL_RAW, 0, ACCEL_LEVEL_RAW / 8, 0, 0, 0);
    startBus();
    step(DT_US);

    TEST_ASSERT_TRUE(attitudeGetSnapshot(&snap));
    TEST_ASSERT_TRUE(snap.valid);
    TEST_ASSERT_INT32_WITHIN(100, 0, snap.rollCentideg);
    TEST_ASSERT_INT32_WITHIN(100, 0, snap.pitchCentideg);
    TEST_ASSERT_INT32_WITHIN(100, 0, snap.yawCentideg);
}

static void test_initial_attitude_invalid_until_gravity_sample(void)
{
    attitudeSnapshot_t snap;

    setBurst(0, 0, 0, 0, 0, 0);
    startBus();
    step(DT_US);
    TEST_ASSERT_TRUE(attitudeGetSnapshot(&snap));
    TEST_ASSERT_FALSE(snap.valid);

    setBurst(0, 0, ACCEL_LEVEL_RAW, 0, 0, 0);
    step(DT_US);
    TEST_ASSERT_TRUE(attitudeGetSnapshot(&snap));
    TEST_ASSERT_TRUE(snap.valid);
    TEST_ASSERT_INT32_WITHIN(100, 0, snap.rollCentideg);
    TEST_ASSERT_INT32_WITHIN(100, 0, snap.pitchCentideg);
    TEST_ASSERT_INT32_WITHIN(100, 0, snap.yawCentideg);
}


static void test_mag_east_converges_in_attitude_update(void)
{
    attitudeSnapshot_t snap;
    int i;

    addQmcMag(0, 6000, 0);
    setBurst(0, 0, ACCEL_LEVEL_RAW, 0, 0, 0);
    startBus();

    for (i = 0; i < 20000; i++) {
        step(DT_US);
    }

    TEST_ASSERT_TRUE(attitudeGetSnapshot(&snap));
    TEST_ASSERT_TRUE(snap.valid);
    TEST_ASSERT_INT32_WITHIN(200, 9000, snap.yawCentideg);
    TEST_ASSERT_INT32_WITHIN(200, 0, snap.rollCentideg);
    TEST_ASSERT_INT32_WITHIN(200, 0, snap.pitchCentideg);
}

static void test_first_mag_sample_keeps_initial_yaw_zero(void)
{
    attitudeSnapshot_t snap;

    addQmcMag(0, 6000, 0);
    setBurst(0, 0, ACCEL_LEVEL_RAW, 0, 0, 0);
    startBus();

    step(DT_US);

    TEST_ASSERT_TRUE(attitudeGetSnapshot(&snap));
    TEST_ASSERT_TRUE(snap.valid);
    /* iNav starts from unit-quaternion identity and lets Mahony converge;
     * the first sample must not be snapped to mag heading 90. */
    TEST_ASSERT_INT32_WITHIN(100, 0, snap.yawCentideg);
}

/*
 * T6: the chip frame is rotated 90 degrees CW relative to the airframe while
 * align_mag stays at CW90.  The mount is applied once to both views, so the
 * heading is a fixed 90-degree offset (compass 270 for a chip +X field) and
 * never decays or drifts.  The attitude path writes no parameter.
 */
static void test_t6_wrong_mount_is_a_fixed_90_degree_offset(void)
{
    attitudeSnapshot_t snap;
    magSample_t phys;
    magNormalizedSample_t norm;
    uint32_t changes;
    int32_t yaw10 = 0;
    int32_t yaw30 = 0;
    int32_t yaw60 = 0;
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("align_mag", 2, &applied));
    TEST_ASSERT_EQUAL_INT32(2, applied);

    addQmcMag(6000, 0, 0);
    setBurst(0, 0, ACCEL_LEVEL_RAW, 0, 0, 0);
    startBus();
    changes = paramChangeCount();

    for (int i = 0; i < 55000; i++) {
        step(DT_US);
        if (i == 24999) {
            TEST_ASSERT_TRUE(attitudeGetSnapshot(&snap));
            yaw10 = snap.yawCentideg;
        } else if (i == 39999) {
            TEST_ASSERT_TRUE(attitudeGetSnapshot(&snap));
            yaw30 = snap.yawCentideg;
        } else if (i == 54999) {
            TEST_ASSERT_TRUE(attitudeGetSnapshot(&snap));
            yaw60 = snap.yawCentideg;
        }
    }

    TEST_ASSERT_TRUE(attitudeGetSnapshot(&snap));
    TEST_ASSERT_TRUE(snap.valid);
    TEST_ASSERT_INT32_WITHIN(300, 27000, yaw10);
    TEST_ASSERT_INT32_WITHIN(300, 27000, yaw30);
    TEST_ASSERT_INT32_WITHIN(300, 27000, yaw60);
    TEST_ASSERT_INT32_WITHIN(100, 0, labs((long)(yaw60 - yaw10)));
    TEST_ASSERT_INT32_WITHIN(300, 0, snap.rollCentideg);
    TEST_ASSERT_INT32_WITHIN(300, 0, snap.pitchCentideg);

    /* Both hardware views are post-mount: CW90 maps +X to -Y. */
    TEST_ASSERT_TRUE(sensorBusGetMagPhysical(&phys));
    TEST_ASSERT_TRUE(sensorBusGetMagNormalized(&norm));
    TEST_ASSERT_EQUAL_INT16(0, phys.mx);
    TEST_ASSERT_EQUAL_INT16((int16_t)-32767, phys.my);
    TEST_ASSERT_EQUAL_INT16(0, phys.mz);
    TEST_ASSERT_EQUAL_INT32(0, norm.x);
    TEST_ASSERT_EQUAL_INT32(-6000, norm.y);
    TEST_ASSERT_EQUAL_INT32(0, norm.z);

    /* The attitude path reads parameters but never writes them. */
    TEST_ASSERT_EQUAL_UINT32(changes, paramChangeCount());
}

static void test_hil_truth_ignores_magnetometer(void)
{
    attitudeSnapshot_t snap;
    int32_t roll;
    int32_t pitch;
    int32_t yaw;

    addQmcMag(0, 6000, 0);
    setBurst(0, 0, ACCEL_LEVEL_RAW, 0, 0, 0);
    startBus();
    startHilSession(0x01);
    hilInjectAttitudeTruth(3000, -2000, 4500);
    attitudeUpdate();

    TEST_ASSERT_TRUE(attitudeGetSnapshot(&snap));
    TEST_ASSERT_TRUE(snap.valid);
    TEST_ASSERT_EQUAL_INT32(3000, snap.rollCentideg);
    TEST_ASSERT_EQUAL_INT32(-2000, snap.pitchCentideg);
    TEST_ASSERT_EQUAL_INT32(4500, snap.yawCentideg);

    quatToEuler(&snap.q, &roll, &pitch, &yaw);
    TEST_ASSERT_INT32_WITHIN(3, 3000, roll);
    TEST_ASSERT_INT32_WITHIN(3, -2000, pitch);
    TEST_ASSERT_INT32_WITHIN(3, 4500, yaw);
    hilSetActive(false);
}

static void test_heading_invalid_with_neutral_compass_calibration(void)
{
    addQmcMag(0, 6000, 0);
    setBurst(0, 0, ACCEL_LEVEL_RAW, 0, 0, 0);
    startBus();
    step(DT_US);

    TEST_ASSERT_TRUE(sensorBusHealth()->magPresent);
    TEST_ASSERT_FALSE(attitudeHeadingValid());
}

static void test_heading_valid_with_stored_compass_calibration(void)
{
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("magzero_x", 100, &applied));
    TEST_ASSERT_EQUAL_INT32(100, applied);
    addQmcMag(0, 6000, 0);
    setBurst(0, 0, ACCEL_LEVEL_RAW, 0, 0, 0);
    startBus();
    step(DT_US);

    TEST_ASSERT_TRUE(sensorBusHealth()->magPresent);
    TEST_ASSERT_TRUE(attitudeHeadingValid());
}

static void test_heading_invalid_when_compass_absent(void)
{
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("magzero_x", 100, &applied));
    setBurst(0, 0, ACCEL_LEVEL_RAW, 0, 0, 0);
    startBus();
    step(DT_US);

    TEST_ASSERT_FALSE(sensorBusHealth()->magPresent);
    TEST_ASSERT_FALSE(attitudeHeadingValid());
}

static void test_heading_valid_tracks_live_calibration_without_param_scans(void)
{
    int32_t applied = 0;

    addQmcMag(0, 6000, 0);
    setBurst(0, 0, ACCEL_LEVEL_RAW, 0, 0, 0);
    startBus();
    step(DT_US);

    TEST_ASSERT_TRUE(sensorBusHealth()->magPresent);
    TEST_ASSERT_FALSE(attitudeHeadingValid());

    paramFindIndexReset();
    TEST_ASSERT_FALSE(attitudeHeadingValid());
    TEST_ASSERT_EQUAL_UINT32(0U, paramFindIndexCount());

    TEST_ASSERT_TRUE(paramSet("magzero_x", 100, &applied));
    TEST_ASSERT_EQUAL_INT32(100, applied);
    paramFindIndexReset();
    TEST_ASSERT_TRUE(attitudeHeadingValid());
    TEST_ASSERT_EQUAL_UINT32(0U, paramFindIndexCount());

    TEST_ASSERT_TRUE(paramSet("magzero_x", 0, &applied));
    TEST_ASSERT_TRUE(paramSet("maggain_x", 2048, &applied));
    paramFindIndexReset();
    TEST_ASSERT_TRUE(attitudeHeadingValid());
    TEST_ASSERT_EQUAL_UINT32(0U, paramFindIndexCount());

    TEST_ASSERT_TRUE(paramSet("maggain_x", 1024, &applied));
    paramFindIndexReset();
    TEST_ASSERT_FALSE(attitudeHeadingValid());
    TEST_ASSERT_EQUAL_UINT32(0U, paramFindIndexCount());
}

static void test_hardware_healthy_tracks_live_fields_without_param_scans(void)
{
    setBurst(0, 0, ACCEL_LEVEL_RAW, 0, 0, 0);
    startBus();

    TEST_ASSERT_FALSE(sensorBusHardwareHealthy());
    TEST_ASSERT_TRUE(paramSet("baro_hardware", SENSOR_HARDWARE_NONE, NULL));
    TEST_ASSERT_TRUE(paramSet("mag_hardware", SENSOR_HARDWARE_NONE, NULL));
    paramFindIndexReset();
    TEST_ASSERT_TRUE(sensorBusHardwareHealthy());
    TEST_ASSERT_EQUAL_UINT32(0U, paramFindIndexCount());

    TEST_ASSERT_TRUE(paramSet("baro_hardware", SENSOR_HARDWARE_AUTODETECT, NULL));
    paramFindIndexReset();
    TEST_ASSERT_FALSE(sensorBusHardwareHealthy());
    TEST_ASSERT_EQUAL_UINT32(0U, paramFindIndexCount());
}

static void test_inav_pitch_helpers_are_identity(void)
{
    /* attitudeSnapshot_t.pitchCentideg is already iNav nose-down
     * (imu.c:555-568), so the old project/iNav boundary helpers are identity. */
    TEST_ASSERT_EQUAL_INT32(500, attitudePitchToInavCdeg(500));
    TEST_ASSERT_EQUAL_INT32(-500, attitudePitchFromInavCdeg(-500));
    TEST_ASSERT_EQUAL_INT32(0, attitudePitchToInavCdeg(0));
    TEST_ASSERT_EQUAL_INT32(1234,
        attitudePitchFromInavCdeg(attitudePitchToInavCdeg(1234)));
    TEST_ASSERT_EQUAL_INT32(-1234,
        attitudePitchFromInavCdeg(attitudePitchToInavCdeg(-1234)));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_identity_level_stays_level);
    RUN_TEST(test_tilt_converges_and_matches_m2_conversion);
    RUN_TEST(test_publication_uses_inav_euler);
    RUN_TEST(test_publication_pure_yaw_30_deg_is_compass_330);
    RUN_TEST(test_missing_imu_reports_invalid);
    RUN_TEST(test_sample_older_than_twenty_ms_is_stale);
    RUN_TEST(test_deadline_overrun_counts_once_and_publishes);
    RUN_TEST(test_unchanged_sample_skips_integration_and_deadline);
    RUN_TEST(test_seqlock_snapshot_is_never_internally_torn);
    RUN_TEST(test_gyro_filter_default_is_enabled_and_zero_input_is_level);
    RUN_TEST(test_disabled_gyro_filter_is_bit_exact_bypass);
    RUN_TEST(test_tone_is_attenuated_through_attitude_update);
    RUN_TEST(test_config_change_retunes_without_attitude_discontinuity);
    RUN_TEST(test_hil_truth_drives_snapshot_without_mahony);
    RUN_TEST(test_hil_truth_25ms_cadence_stays_valid);
    RUN_TEST(test_hil_truth_missing_is_invalid);
    RUN_TEST(test_hil_use_imu_integrates_actual_25ms_dt);
    RUN_TEST(test_hil_exit_resets_attitude_to_hardware);
    RUN_TEST(test_initial_attitude_is_identity_with_inverted_gravity);
    RUN_TEST(test_initial_attitude_is_identity_with_forward_gravity);
    RUN_TEST(test_initial_attitude_invalid_until_gravity_sample);
    RUN_TEST(test_first_mag_sample_keeps_initial_yaw_zero);
    RUN_TEST(test_mag_east_converges_in_attitude_update);
    RUN_TEST(test_t6_wrong_mount_is_a_fixed_90_degree_offset);
    RUN_TEST(test_hil_truth_ignores_magnetometer);
    RUN_TEST(test_heading_invalid_with_neutral_compass_calibration);
    RUN_TEST(test_heading_valid_with_stored_compass_calibration);
    RUN_TEST(test_heading_invalid_when_compass_absent);
    RUN_TEST(test_heading_valid_tracks_live_calibration_without_param_scans);
    RUN_TEST(test_hardware_healthy_tracks_live_fields_without_param_scans);
    RUN_TEST(test_inav_pitch_helpers_are_identity);
    return UNITY_END();
}
