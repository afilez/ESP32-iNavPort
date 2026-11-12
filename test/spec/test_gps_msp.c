/*
 * T12 MSP GPS provider host tests (MSP2_SENSOR_GPS 0x1F03).
 */

#include "unity.h"

#include "config/param.h"
#include "fake_clock.h"
#include "nav/gnss_solution.h"
#include "nav/gps_msp.h"

#include <string.h>

static void putU16(uint8_t *p, uint16_t value)
{
    p[0] = (uint8_t)(value & 0xFFU);
    p[1] = (uint8_t)(value >> 8);
}

static void putU32(uint8_t *p, uint32_t value)
{
    p[0] = (uint8_t)(value & 0xFFU);
    p[1] = (uint8_t)((value >> 8) & 0xFFU);
    p[2] = (uint8_t)((value >> 16) & 0xFFU);
    p[3] = (uint8_t)((value >> 24) & 0xFFU);
}

static void putI32(uint8_t *p, int32_t value)
{
    putU32(p, (uint32_t)value);
}

static uint8_t s_payload[52];

static void buildPayload(uint8_t wireFixType)
{
    memset(s_payload, 0, sizeof(s_payload));
    s_payload[7] = wireFixType;
    s_payload[8] = 8U;
    putU16(&s_payload[9], 1800U);
    putU16(&s_payload[11], 2000U);
    putU16(&s_payload[15], 90U);
    putI32(&s_payload[17], 115166667);
    putI32(&s_payload[21], 481173000);
    putI32(&s_payload[25], 54540); /* cm */
    putI32(&s_payload[29], 300);
    putI32(&s_payload[33], 400);
    putI32(&s_payload[37], 50);
    putU16(&s_payload[41], 9000U);
    putU16(&s_payload[45], 2026U);
    s_payload[47] = 6U;
    s_payload[48] = 23U;
    s_payload[49] = 12U;
    s_payload[50] = 35U;
    s_payload[51] = 19U;
}

void setUp(void)
{
    TEST_ASSERT_TRUE(paramInit());
    fakeClockReset(1000U);
    gnssSolutionReset();
    buildPayload(3U);
}

void tearDown(void)
{
}

void test_3d_fix_maps_to_internal_3d_and_is_valid(void)
{
    gnssFix_t fix;

    TEST_ASSERT_TRUE(gpsMspProcessMessage(s_payload, sizeof(s_payload)));
    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_EQUAL_UINT8(2U, fix.fixType);
    TEST_ASSERT_TRUE(fix.valid);
    TEST_ASSERT_EQUAL_UINT8(8U, fix.satellites);
    TEST_ASSERT_EQUAL_INT32(481173000, fix.latE7);
    TEST_ASSERT_EQUAL_INT32(115166667, fix.lonE7);
    TEST_ASSERT_EQUAL_INT32(545400, fix.altMm);
    TEST_ASSERT_EQUAL_INT32(9000, fix.courseCdeg);
    TEST_ASSERT_EQUAL_INT32(500, fix.speedCms);
    TEST_ASSERT_EQUAL_UINT16(180U, fix.ephCm);
    TEST_ASSERT_EQUAL_UINT16(200U, fix.epvCm);
    TEST_ASSERT_EQUAL_UINT16(90U, fix.hdop);
    TEST_ASSERT_TRUE(fix.validVelNE);
    TEST_ASSERT_TRUE(fix.validVelD);
    TEST_ASSERT_TRUE(fix.validEPE);
    TEST_ASSERT_TRUE(fix.validTime);
    TEST_ASSERT_EQUAL_UINT16(2026U, fix.year);
    TEST_ASSERT_EQUAL_UINT8(6U, fix.month);
    TEST_ASSERT_EQUAL_UINT8(23U, fix.day);
    TEST_ASSERT_EQUAL_UINT8(12U, fix.hour);
    TEST_ASSERT_EQUAL_UINT8(35U, fix.minute);
    TEST_ASSERT_EQUAL_UINT8(19U, fix.second);
    TEST_ASSERT_EQUAL_UINT16(0U, fix.millis);
}

void test_2d_fix_maps_to_internal_2d_and_is_invalid(void)
{
    gnssFix_t fix;

    buildPayload(2U);
    TEST_ASSERT_TRUE(gpsMspProcessMessage(s_payload, sizeof(s_payload)));
    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_EQUAL_UINT8(1U, fix.fixType);
    TEST_ASSERT_FALSE(fix.valid);
    TEST_ASSERT_FALSE(fix.validTime);
}

void test_no_fix_still_writes_position(void)
{
    gnssFix_t fix;

    buildPayload(0U);
    TEST_ASSERT_TRUE(gpsMspProcessMessage(s_payload, sizeof(s_payload)));
    TEST_ASSERT_TRUE(gnssSolutionGetDriver(&fix));
    TEST_ASSERT_EQUAL_UINT8(0U, fix.fixType);
    TEST_ASSERT_EQUAL_INT32(481173000, fix.latE7);
    TEST_ASSERT_EQUAL_INT32(115166667, fix.lonE7);
    TEST_ASSERT_FALSE(fix.validTime);
}

void test_accepted_even_when_provider_is_nmea(void)
{
    int32_t applied = -1;

    TEST_ASSERT_TRUE(paramSet("gps_provider", 3, &applied));
    TEST_ASSERT_EQUAL_INT32(3, applied);
    TEST_ASSERT_TRUE(gpsMspProcessMessage(s_payload, sizeof(s_payload)));
}

void test_rejects_wrong_length_and_null(void)
{
    TEST_ASSERT_FALSE(gpsMspProcessMessage(NULL, sizeof(s_payload)));
    TEST_ASSERT_FALSE(gpsMspProcessMessage(s_payload, 51U));
    TEST_ASSERT_FALSE(gpsMspProcessMessage(s_payload, 53U));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_3d_fix_maps_to_internal_3d_and_is_valid);
    RUN_TEST(test_2d_fix_maps_to_internal_2d_and_is_invalid);
    RUN_TEST(test_no_fix_still_writes_position);
    RUN_TEST(test_accepted_even_when_provider_is_nmea);
    RUN_TEST(test_rejects_wrong_length_and_null);
    return UNITY_END();
}
