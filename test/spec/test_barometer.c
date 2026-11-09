/*
 * Barometer service host tests (iNav sensors/barometer.c port).
 *
 * Covers ground calibration zero, the sign of a pressure decrease, the last
 * value retention of baroGetLatestAltitude() and the calibration window.
 */
#include "unity.h"

#include "sensors/barometer.h"

#include <string.h>

static uint32_t s_nowMs;

uint32_t platformMillis(void)
{
    return s_nowMs;
}

static void feed(int32_t pressurePa, uint32_t timestampMs)
{
    baroSample_t sample;

    memset(&sample, 0, sizeof(sample));
    sample.pressurePa = pressurePa;
    sample.temperatureCentiC = 2000;
    sample.timestampMs = timestampMs;
    s_nowMs = timestampMs;
    baroUpdate(&sample);
    (void)baroCalculateAltitude();
}

static void calibrateAt(int32_t pressurePa)
{
    baroStartCalibration();
    feed(pressurePa, 0U);
    feed(pressurePa, BARO_CALIBRATION_WINDOW_MS + 1U);
}

void setUp(void)
{
    s_nowMs = 0U;
    baroStartCalibration();
}

void tearDown(void)
{
}

static void test_ground_calibration_zeroes_nonstandard_pressure(void)
{
    calibrateAt(95000);

    TEST_ASSERT_TRUE(baroIsCalibrationComplete());
    TEST_ASSERT_INT_WITHIN(1, 0, baroGetLatestAltitude());
}

static void test_pressure_decrease_raises_altitude(void)
{
    int32_t first;
    int32_t second;

    calibrateAt(95000);

    feed(94500, BARO_CALIBRATION_WINDOW_MS + 100U);
    first = baroGetLatestAltitude();
    feed(94000, BARO_CALIBRATION_WINDOW_MS + 200U);
    second = baroGetLatestAltitude();

    TEST_ASSERT_TRUE(first > 20);
    TEST_ASSERT_TRUE(second > first);
}

static void test_last_value_is_retained(void)
{
    int32_t held;

    calibrateAt(95000);
    feed(94000, BARO_CALIBRATION_WINDOW_MS + 100U);
    held = baroGetLatestAltitude();
    TEST_ASSERT_TRUE(held > 20);

    TEST_ASSERT_EQUAL_INT32(held, baroGetLatestAltitude());
    TEST_ASSERT_EQUAL_INT32(held, baroCalculateAltitude());

    baroUpdate(NULL);
    TEST_ASSERT_EQUAL_INT32(held, baroGetLatestAltitude());
}

static void test_calibration_window_keeps_altitude_at_zero(void)
{
    baroStartCalibration();

    feed(95000, 0U);
    TEST_ASSERT_FALSE(baroIsCalibrationComplete());
    TEST_ASSERT_EQUAL_INT32(0, baroGetLatestAltitude());

    feed(95000, BARO_CALIBRATION_WINDOW_MS - 1U);
    TEST_ASSERT_FALSE(baroIsCalibrationComplete());
    TEST_ASSERT_EQUAL_INT32(0, baroGetLatestAltitude());

    feed(95000, BARO_CALIBRATION_WINDOW_MS + 1U);
    TEST_ASSERT_TRUE(baroIsCalibrationComplete());
    TEST_ASSERT_EQUAL_INT32(0, baroGetLatestAltitude());
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_ground_calibration_zeroes_nonstandard_pressure);
    RUN_TEST(test_pressure_decrease_raises_altitude);
    RUN_TEST(test_last_value_is_retained);
    RUN_TEST(test_calibration_window_keeps_altitude_at_zero);
    return UNITY_END();
}
