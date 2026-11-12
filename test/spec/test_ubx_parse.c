/*
 * T8 UBX frame parser core host tests.
 *
 * Reference: iNav 8.0 src/main/io/gps_ublox.c:803-880 and
 * gps_ublox.h:32-37.
 */

#include "unity.h"

#include "config/param.h"
#include "fake_clock.h"
#include "nav/gnss_solution.h"
#include "nav/ubx_parse.h"

#include <string.h>

static uint16_t buildFrame(uint8_t cls, uint8_t id, const uint8_t *payload,
                           uint16_t len, uint8_t *out)
{
    uint8_t a = 0U;
    uint8_t b = 0U;
    uint16_t pos = 0U;

    out[pos++] = 0xB5U;
    out[pos++] = 0x62U;
    out[pos++] = cls;
    out[pos++] = id;
    out[pos++] = (uint8_t)(len & 0xFFU);
    out[pos++] = (uint8_t)(len >> 8);
    for (uint16_t i = 0U; i < len; i++) {
        out[pos++] = payload[i];
    }
    for (uint16_t i = 2U; i < pos; i++) {
        a = (uint8_t)(a + out[i]);
        b = (uint8_t)(b + a);
    }
    out[pos++] = a;
    out[pos++] = b;
    return pos;
}

void setUp(void)
{
    TEST_ASSERT_TRUE(paramInit());
    fakeClockReset(1000U);
    ubxParseReset();
    gnssSolutionReset();
}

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

static void feedNav(uint8_t id, const uint8_t *payload, uint16_t len)
{
    uint8_t frame[UBX_MAX_PAYLOAD_SIZE + 8U];
    uint16_t frameLen = buildFrame(0x01U, id, payload, len, frame);

    TEST_ASSERT_EQUAL_UINT16(frameLen, ubxParseFeed(frame, frameLen));
}

void tearDown(void)
{
}

void test_valid_mon_ver_counts_one_packet(void)
{
    uint8_t payload[40] = {0};
    uint8_t frame[64];
    uint16_t len;
    gnssStats_t before = gnssStatsSnapshot();

    len = buildFrame(0x0AU, 0x04U, payload, sizeof(payload), frame);
    TEST_ASSERT_EQUAL_UINT16(len, ubxParseFeed(frame, len));

    gnssStats_t after = gnssStatsSnapshot();
    TEST_ASSERT_EQUAL_UINT32(before.packetCount + 1U, after.packetCount);
    TEST_ASSERT_EQUAL_UINT32(before.errors, after.errors);
    TEST_ASSERT_EQUAL_UINT8(0x0AU, ubxParseLastClass());
    TEST_ASSERT_EQUAL_UINT8(0x04U, ubxParseLastId());
    (void)ubxParseLastPayload(&len);
    TEST_ASSERT_EQUAL_UINT16(sizeof(payload), len);
}

void test_bad_checksum_is_counted_and_next_frame_parses(void)
{
    uint8_t payload[4] = {1U, 2U, 3U, 4U};
    uint8_t frame[16];
    uint16_t len;
    gnssStats_t before = gnssStatsSnapshot();

    len = buildFrame(0x0AU, 0x04U, payload, sizeof(payload), frame);
    frame[len - 1U] ^= 0xFFU;
    (void)ubxParseFeed(frame, len);

    gnssStats_t afterBad = gnssStatsSnapshot();
    TEST_ASSERT_EQUAL_UINT32(before.errors + 1U, afterBad.errors);
    TEST_ASSERT_EQUAL_UINT32(before.packetCount, afterBad.packetCount);

    len = buildFrame(0x0AU, 0x04U, payload, sizeof(payload), frame);
    (void)ubxParseFeed(frame, len);
    TEST_ASSERT_EQUAL_UINT32(before.packetCount + 1U,
                             gnssStatsSnapshot().packetCount);
}

void test_oversize_length_errors_without_overrun(void)
{
    uint8_t frame[8];
    uint8_t junk[1033];
    uint16_t len = 0U;
    gnssStats_t before = gnssStatsSnapshot();

    memset(junk, 0, sizeof(junk));
    frame[len++] = 0xB5U;
    frame[len++] = 0x62U;
    frame[len++] = 0x0AU;
    frame[len++] = 0x04U;
    frame[len++] = 0x09U; /* 1033 = 0x0409 */
    frame[len++] = 0x04U;
    (void)ubxParseFeed(frame, len);
    (void)ubxParseFeed(junk, sizeof(junk));
    (void)ubxParseLastPayload(&len);

    TEST_ASSERT_EQUAL_UINT32(before.errors + 1U,
                             gnssStatsSnapshot().errors);
    TEST_ASSERT_TRUE(len <= UBX_MAX_PAYLOAD_SIZE);
}

void test_unknown_message_is_not_an_error(void)
{
    uint8_t frame[8];
    uint16_t len;
    gnssStats_t before = gnssStatsSnapshot();

    len = buildFrame(0x01U, 0x35U, NULL, 0U, frame);
    (void)ubxParseFeed(frame, len);

    TEST_ASSERT_EQUAL_UINT32(before.errors, gnssStatsSnapshot().errors);
    TEST_ASSERT_EQUAL_UINT32(before.packetCount + 1U,
                             gnssStatsSnapshot().packetCount);
}

void test_fragmented_feed_matches_whole_frame(void)
{
    uint8_t payload[12];
    uint8_t frame[32];
    uint16_t len;
    gnssStats_t before = gnssStatsSnapshot();

    for (uint8_t i = 0U; i < sizeof(payload); i++) {
        payload[i] = i;
    }
    len = buildFrame(0x01U, 0x07U, payload, sizeof(payload), frame);
    for (uint16_t i = 0U; i < len; i++) {
        TEST_ASSERT_EQUAL_UINT16(1U, ubxParseFeed(&frame[i], 1U));
    }

    TEST_ASSERT_EQUAL_UINT32(before.packetCount + 1U,
                             gnssStatsSnapshot().packetCount);
    TEST_ASSERT_EQUAL_UINT32(before.errors, gnssStatsSnapshot().errors);
    TEST_ASSERT_EQUAL_UINT8(0x01U, ubxParseLastClass());
    TEST_ASSERT_EQUAL_UINT8(0x07U, ubxParseLastId());
}

void test_ack_latch_is_consumed_once(void)
{
    uint8_t payload[2] = {0x06U, 0x8AU};
    uint8_t frame[10];
    uint16_t len;
    uint8_t cls = 0U;
    uint8_t id = 0U;
    bool nak = true;

    len = buildFrame(0x05U, 0x01U, payload, sizeof(payload), frame);
    (void)ubxParseFeed(frame, len);

    TEST_ASSERT_TRUE(ubxParseTakeAck(&cls, &id, &nak));
    TEST_ASSERT_EQUAL_UINT8(0x06U, cls);
    TEST_ASSERT_EQUAL_UINT8(0x8AU, id);
    TEST_ASSERT_FALSE(nak);
    TEST_ASSERT_FALSE(ubxParseTakeAck(&cls, &id, &nak));
}

void test_nav_pvt_fields_and_units(void)
{
    uint8_t p[92] = {0};
    gnssFix_t fix;

    putU16(&p[4], 2026U);
    p[6] = 6U;
    p[7] = 23U;
    p[8] = 12U;
    p[9] = 35U;
    p[10] = 19U;
    p[11] = 3U;
    putI32(&p[16], 500000000);
    p[20] = 3U;
    p[21] = 1U;
    p[23] = 12U;
    putI32(&p[24], 115166667);
    putI32(&p[28], 481173000);
    putI32(&p[36], 545400);
    putU32(&p[40], 1800U);
    putU32(&p[44], 2000U);
    putI32(&p[48], 100);
    putI32(&p[52], -200);
    putI32(&p[56], 50);
    putI32(&p[60], 1234);
    putI32(&p[64], 9000000);
    putU16(&p[76], 90U);

    feedNav(0x07U, p, sizeof(p));

    TEST_ASSERT_TRUE(gnssGetFix(&fix));
    TEST_ASSERT_TRUE(fix.valid);
    TEST_ASSERT_EQUAL_INT32(481173000, fix.latE7);
    TEST_ASSERT_EQUAL_INT32(115166667, fix.lonE7);
    TEST_ASSERT_EQUAL_INT32(545400, fix.altMm);
    TEST_ASSERT_EQUAL_INT32(10, fix.velNE_cms[0]);
    TEST_ASSERT_EQUAL_INT32(-20, fix.velNE_cms[1]);
    TEST_ASSERT_EQUAL_INT32(5, fix.velD_cms);
    TEST_ASSERT_EQUAL_INT32(123, fix.speedCms);
    TEST_ASSERT_EQUAL_INT32(9000, fix.courseCdeg);
    TEST_ASSERT_EQUAL_UINT8(12U, fix.satellites);
    TEST_ASSERT_EQUAL_UINT8(2U, fix.fixType);
    TEST_ASSERT_EQUAL_UINT16(90U, fix.hdop);
    TEST_ASSERT_EQUAL_UINT16(180U, fix.ephCm);
    TEST_ASSERT_EQUAL_UINT16(200U, fix.epvCm);
    TEST_ASSERT_EQUAL_UINT16(500U, fix.millis);
    TEST_ASSERT_EQUAL_UINT16(2026U, fix.year);
    TEST_ASSERT_EQUAL_UINT8(6U, fix.month);
    TEST_ASSERT_EQUAL_UINT8(23U, fix.day);
    TEST_ASSERT_EQUAL_UINT8(12U, fix.hour);
    TEST_ASSERT_EQUAL_UINT8(35U, fix.minute);
    TEST_ASSERT_EQUAL_UINT8(19U, fix.second);
    TEST_ASSERT_TRUE(fix.validVelNE);
    TEST_ASSERT_TRUE(fix.validVelD);
    TEST_ASSERT_TRUE(fix.validEPE);
    TEST_ASSERT_TRUE(fix.validTime);
}

void test_nav_posllh_precision_and_altitude(void)
{
    uint8_t p[28] = {0};
    gnssFix_t fix;

    putI32(&p[4], 115166667);
    putI32(&p[8], 481173000);
    putI32(&p[16], 545400);
    putU32(&p[20], 1800U);
    putU32(&p[24], 2000U);

    feedNav(0x02U, p, sizeof(p));
    TEST_ASSERT_TRUE(gnssSolutionGetDriver(&fix));
    TEST_ASSERT_EQUAL_INT32(545400, fix.altMm);
    TEST_ASSERT_EQUAL_UINT16(180U, fix.ephCm);
    TEST_ASSERT_EQUAL_UINT16(200U, fix.epvCm);
    TEST_ASSERT_TRUE(fix.validEPE);
}

void test_nav_velned_fields(void)
{
    uint8_t p[36] = {0};
    gnssFix_t fix;

    putI32(&p[4], 100);
    putI32(&p[8], -200);
    putI32(&p[12], 50);
    putU32(&p[20], 1234U);
    putI32(&p[24], 9000000);

    feedNav(0x12U, p, sizeof(p));
    TEST_ASSERT_TRUE(gnssSolutionGetDriver(&fix));
    TEST_ASSERT_EQUAL_INT32(1234, fix.speedCms);
    TEST_ASSERT_EQUAL_INT32(9000, fix.courseCdeg);
    TEST_ASSERT_EQUAL_INT32(100, fix.velNE_cms[0]);
    TEST_ASSERT_EQUAL_INT32(-200, fix.velNE_cms[1]);
    TEST_ASSERT_EQUAL_INT32(50, fix.velD_cms);
    TEST_ASSERT_TRUE(fix.validVelNE);
    TEST_ASSERT_TRUE(fix.validVelD);
}

void test_nav_timeutc_invalid_sets_flag_false(void)
{
    uint8_t p[20] = {0};
    gnssFix_t fix;

    p[19] = 0U;
    feedNav(0x21U, p, sizeof(p));
    TEST_ASSERT_TRUE(gnssSolutionGetDriver(&fix));
    TEST_ASSERT_FALSE(fix.validTime);

    p[19] = 3U;
    putU16(&p[12], 2026U);
    p[14] = 6U;
    p[15] = 23U;
    p[16] = 12U;
    p[17] = 35U;
    p[18] = 19U;
    putI32(&p[8], 500000000);
    feedNav(0x21U, p, sizeof(p));
    TEST_ASSERT_TRUE(gnssSolutionGetDriver(&fix));
    TEST_ASSERT_TRUE(fix.validTime);
    TEST_ASSERT_EQUAL_UINT16(500U, fix.millis);
}

void test_nav_sol_hdop_is_raw_position_dop(void)
{
    uint8_t p[52] = {0};
    gnssFix_t fix;

    p[10] = 3U;
    p[11] = 1U;
    putU16(&p[44], 123U);
    p[47] = 9U;

    feedNav(0x06U, p, sizeof(p));
    TEST_ASSERT_TRUE(gnssSolutionGetDriver(&fix));
    TEST_ASSERT_EQUAL_UINT16(123U, fix.hdop);
    TEST_ASSERT_EQUAL_UINT8(9U, fix.satellites);
}

void test_mon_ver_identifies_m9_and_capabilities(void)
{
    uint8_t p[100] = {0};

    memcpy(&p[30], "00190000", 8U);
    memcpy(&p[40], "GPS;GAL;BDS;GLO", 15U);
    memcpy(&p[70], "PROTVER=27.11", 13U);

    {
        uint8_t frame[128];
        uint16_t len = buildFrame(0x0AU, 0x04U, p, sizeof(p), frame);
        (void)ubxParseFeed(frame, len);
    }

    TEST_ASSERT_EQUAL_UINT16(UBX_HW_VERSION_UBLOX9, ubxParseHwVersion());
    TEST_ASSERT_EQUAL_UINT8(UBX_CAP_GALILEO | UBX_CAP_BEIDOU | UBX_CAP_GLONASS,
                            ubxParseCapabilityMask());
    TEST_ASSERT_EQUAL_UINT8(27U, ubxParseProtocolMajor());
    TEST_ASSERT_EQUAL_UINT8(11U, ubxParseProtocolMinor());
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_valid_mon_ver_counts_one_packet);
    RUN_TEST(test_bad_checksum_is_counted_and_next_frame_parses);
    RUN_TEST(test_oversize_length_errors_without_overrun);
    RUN_TEST(test_unknown_message_is_not_an_error);
    RUN_TEST(test_fragmented_feed_matches_whole_frame);
    RUN_TEST(test_ack_latch_is_consumed_once);
    RUN_TEST(test_nav_pvt_fields_and_units);
    RUN_TEST(test_nav_posllh_precision_and_altitude);
    RUN_TEST(test_nav_velned_fields);
    RUN_TEST(test_nav_timeutc_invalid_sets_flag_false);
    RUN_TEST(test_nav_sol_hdop_is_raw_position_dop);
    RUN_TEST(test_mon_ver_identifies_m9_and_capabilities);
    return UNITY_END();
}
