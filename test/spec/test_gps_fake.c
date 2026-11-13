/*
 * T13 FAKE GNSS provider host tests.
 */

#include "unity.h"

#include <string.h>

#include "config/param.h"
#include "fake_clock.h"
#include "nav/gnss_solution.h"
#include "nav/gps_fake.h"

void setUp(void)
{
    TEST_ASSERT_TRUE(paramInit());
    fakeClockReset(3000U);
    gnssSolutionReset();
}

void tearDown(void)
{
}

void test_3d_fake_is_valid_with_full_precision(void)
{
    gnssFix_t fix;

    gpsFakeSet(2U, 7U, 481173000, 115166667, 545400, 500, 9000, 300, 400, 50,
               NULL);
    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_TRUE(fix.valid);
    TEST_ASSERT_EQUAL_UINT8(2U, fix.fixType);
    TEST_ASSERT_EQUAL_UINT8(7U, fix.satellites);
    TEST_ASSERT_EQUAL_UINT16(9999U, fix.hdop);
    TEST_ASSERT_EQUAL_UINT16(100U, fix.ephCm);
    TEST_ASSERT_EQUAL_UINT16(100U, fix.epvCm);
    TEST_ASSERT_TRUE(fix.validVelNE);
    TEST_ASSERT_TRUE(fix.validVelD);
    TEST_ASSERT_TRUE(fix.validEPE);
    TEST_ASSERT_FALSE(fix.validTime);
}

void test_published_fix_selects_hdop(void)
{
    gnssFix_t fix;

    gpsFakeSet(2U, 7U, 0, 0, 0, 0, 0, 0, 0, 0, NULL);
    gpsFakeSet(0U, 0U, 0, 0, 0, 0, 0, 0, 0, 0, NULL);
    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_EQUAL_UINT16(100U, fix.hdop);
}

void test_no_fix_uses_unknown_hdop_and_is_invalid(void)
{
    gnssFix_t fix;

    gpsFakeSet(0U, 0U, 0, 0, 0, 0, 0, 0, 0, 0, NULL);
    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_EQUAL_UINT16(9999U, fix.hdop);
    TEST_ASSERT_FALSE(fix.valid);
}

void test_time_copies_every_field(void)
{
    gnssDateTime_t time = {2026U, 6U, 23U, 12U, 35U, 19U, 680U};
    gnssFix_t fix;

    gpsFakeSet(2U, 7U, 0, 0, 0, 0, 0, 0, 0, 0, NULL);
    gpsFakeSet(2U, 8U, 1, 2, 3, 4, 5, 6, 7, 8, &time);
    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_FALSE(fix.validTime);
    TEST_ASSERT_EQUAL_UINT16(2026U, fix.year);
    TEST_ASSERT_EQUAL_UINT8(6U, fix.month);
    TEST_ASSERT_EQUAL_UINT8(23U, fix.day);
    TEST_ASSERT_EQUAL_UINT8(12U, fix.hour);
    TEST_ASSERT_EQUAL_UINT8(35U, fix.minute);
    TEST_ASSERT_EQUAL_UINT8(19U, fix.second);
    TEST_ASSERT_EQUAL_UINT16(680U, fix.millis);
}

void test_time_null_inherits_published_valid_time(void)
{
    gnssFix_t seed;
    gnssFix_t fix;

    memset(&seed, 0, sizeof(seed));
    seed.fixType = 2U;
    seed.satellites = 7U;
    seed.validTime = true;
    gnssSolutionWriteDriver(&seed);
    gnssSolutionPublish(false);

    gpsFakeSet(2U, 7U, 1, 2, 3, 4, 5, 6, 7, 8, NULL);
    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_TRUE(fix.validTime);
}

void test_last_injection_wins(void)
{
    gnssFix_t fix;

    gpsFakeSet(2U, 8U, 100, 200, 300, 0, 0, 0, 0, 0, NULL);
    gpsFakeSet(2U, 8U, 700, 800, 900, 0, 0, 0, 0, 0, NULL);
    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_EQUAL_INT32(700, fix.latE7);
    TEST_ASSERT_EQUAL_INT32(800, fix.lonE7);
    TEST_ASSERT_EQUAL_INT32(900, fix.altMm);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_3d_fake_is_valid_with_full_precision);
    RUN_TEST(test_published_fix_selects_hdop);
    RUN_TEST(test_no_fix_uses_unknown_hdop_and_is_invalid);
    RUN_TEST(test_time_copies_every_field);
    RUN_TEST(test_time_null_inherits_published_valid_time);
    RUN_TEST(test_last_injection_wins);
    return UNITY_END();
}
