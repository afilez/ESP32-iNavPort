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
#include "mocks/mock_i2c.h"
#include "param.h"
#include "sensor_bus.h"

void sensorBusTestReset(void);

#define ACCEL_LEVEL_RAW 2048
#define DT_US 2000U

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
    fakeClockReset(1000U);
    s_usAdvance = 0;
    (void)paramInit();
    sensorBusTestReset();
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
    TEST_ASSERT_INT32_WITHIN(200, 9000, snap.rollCentideg);
    TEST_ASSERT_INT32_WITHIN(100, 0, snap.pitchCentideg);
    TEST_ASSERT_INT32_WITHIN(100, 0, snap.yawCentideg);

    quatToEuler(&snap.q, &roll, &pitch, &yaw);
    TEST_ASSERT_EQUAL_INT32(roll, snap.rollCentideg);
    TEST_ASSERT_EQUAL_INT32(pitch, snap.pitchCentideg);
    TEST_ASSERT_EQUAL_INT32(yaw, snap.yawCentideg);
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
    TEST_ASSERT_EQUAL_UINT32(1000, snap.timestampMs);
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

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_identity_level_stays_level);
    RUN_TEST(test_tilt_converges_and_matches_m2_conversion);
    RUN_TEST(test_missing_imu_reports_invalid);
    RUN_TEST(test_sample_older_than_twenty_ms_is_stale);
    RUN_TEST(test_deadline_overrun_counts_once_and_publishes);
    RUN_TEST(test_unchanged_sample_skips_integration_and_deadline);
    RUN_TEST(test_seqlock_snapshot_is_never_internally_torn);
    return UNITY_END();
}
