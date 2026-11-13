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
    fakeClockReset(3000U);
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
        TEST_ASSERT_EQUAL_INT(1, ubxParseFeed(&frame[i], 1));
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

    TEST_ASSERT_EQUAL_UINT16(UBX_HW_VERSION_M9, ubxParseHwVersion());
    TEST_ASSERT_EQUAL_UINT8(UBX_CAP_GALILEO | UBX_CAP_BEIDOU | UBX_CAP_GLONASS,
                            ubxParseCapabilityMask());
    TEST_ASSERT_EQUAL_UINT8(27U, ubxParseProtocolMajor());
    TEST_ASSERT_EQUAL_UINT8(11U, ubxParseProtocolMinor());
}

/* iNav gps_ublox.h:220-261: 16-byte UBX-NAV-SIG signal entry. */
static void putNavSigEntry(uint8_t *e, uint8_t gnssId, uint8_t svId,
                           uint8_t sigId, uint8_t cno, uint8_t quality,
                           uint16_t sigFlags)
{
    memset(e, 0, 16U);
    e[0] = gnssId;
    e[1] = svId;
    e[2] = sigId;
    e[4] = 0xFFU; /* prRes low */
    e[5] = 0xFFU; /* prRes high */
    e[6] = cno;
    e[7] = quality;
    putU16(&e[10], sigFlags);
}

/* iNav gps_ublox.h:376-391: 12-byte UBX-NAV-SAT satellite entry. */
static void putNavSatEntry(uint8_t *e, uint8_t gnssId, uint8_t svId,
                           uint8_t cno, uint32_t flags)
{
    memset(e, 0, 12U);
    e[0] = gnssId;
    e[1] = svId;
    e[2] = cno;
    putU32(&e[8], flags);
}

void test_nav_sig_table_fields(void)
{
    uint8_t p[8U + (2U * 16U)] = {0};
    gnssUbxSatellite_t sat;

    putU32(&p[0], 123456U);
    p[4] = 0U; /* version */
    p[5] = 2U; /* numSigs */
    putNavSigEntry(&p[8], 0U, 5U, 0U, 42U, 7U, 0x0003U);
    putNavSigEntry(&p[8U + 16U], 6U, 12U, 1U, 35U, 4U, 0x0023U);

    feedNav(0x43U, p, sizeof(p));

    TEST_ASSERT_EQUAL_UINT8(GNSS_UBX_MAX_SATELLITES, gnssUbxSatelliteCount());

    TEST_ASSERT_TRUE(gnssUbxGetSatellite(0U, &sat));
    TEST_ASSERT_EQUAL_UINT8(0U, sat.gnssId);
    TEST_ASSERT_EQUAL_UINT8(5U, sat.svId);
    TEST_ASSERT_EQUAL_UINT8(0U, sat.sigId);
    TEST_ASSERT_EQUAL_UINT8(42U, sat.cno);
    TEST_ASSERT_EQUAL_UINT8(7U, sat.quality);
    TEST_ASSERT_EQUAL_UINT16(0x0003U, sat.sigFlags);

    TEST_ASSERT_TRUE(gnssUbxGetSatellite(1U, &sat));
    TEST_ASSERT_EQUAL_UINT8(6U, sat.gnssId);
    TEST_ASSERT_EQUAL_UINT8(12U, sat.svId);
    TEST_ASSERT_EQUAL_UINT8(1U, sat.sigId);
    TEST_ASSERT_EQUAL_UINT8(35U, sat.cno);
    TEST_ASSERT_EQUAL_UINT8(4U, sat.quality);
    TEST_ASSERT_EQUAL_UINT16(0x0023U, sat.sigFlags);

    TEST_ASSERT_FALSE(gnssUbxGetSatellite(2U, &sat));
    TEST_ASSERT_FALSE(gnssUbxGetSatellite(GNSS_UBX_MAX_SATELLITES, &sat));
}

void test_nav_sat_fallback_mapping(void)
{
    uint8_t p[8U + (2U * 12U)] = {0};
    gnssUbxSatellite_t sat;

    putU32(&p[0], 123456U);
    p[4] = 0U; /* version */
    p[5] = 2U; /* numSvs */
    putNavSatEntry(&p[8], 2U, 9U, 20U, 0x00000022U);
    putNavSatEntry(&p[8U + 12U], 6U, 31U, 11U, 0x00000015U);

    feedNav(0x35U, p, sizeof(p));

    TEST_ASSERT_EQUAL_UINT8(GNSS_UBX_MAX_SATELLITES, gnssUbxSatelliteCount());

    TEST_ASSERT_TRUE(gnssUbxGetSatellite(0U, &sat));
    TEST_ASSERT_EQUAL_UINT8(2U, sat.gnssId);
    TEST_ASSERT_EQUAL_UINT8(9U, sat.svId);
    TEST_ASSERT_EQUAL_UINT8(0U, sat.sigId);
    TEST_ASSERT_EQUAL_UINT8(20U, sat.cno);
    TEST_ASSERT_EQUAL_UINT8(2U, sat.quality);   /* flags & 0x07 */
    TEST_ASSERT_EQUAL_UINT16(2U, sat.sigFlags); /* (flags >> 4) & 0x03 */

    TEST_ASSERT_TRUE(gnssUbxGetSatellite(1U, &sat));
    TEST_ASSERT_EQUAL_UINT8(6U, sat.gnssId);
    TEST_ASSERT_EQUAL_UINT8(31U, sat.svId);
    TEST_ASSERT_EQUAL_UINT8(0U, sat.sigId);
    TEST_ASSERT_EQUAL_UINT8(11U, sat.cno);
    TEST_ASSERT_EQUAL_UINT8(5U, sat.quality);
    TEST_ASSERT_EQUAL_UINT16(1U, sat.sigFlags);

    TEST_ASSERT_FALSE(gnssUbxGetSatellite(2U, &sat));
}

void test_nav_sig_is_priority_over_nav_sat(void)
{
    uint8_t satPayload[8U + 12U] = {0};
    uint8_t sigPayload[8U + 16U] = {0};
    gnssUbxSatellite_t sat;

    satPayload[5] = 1U; /* numSvs */
    putNavSatEntry(&satPayload[8], 2U, 9U, 20U, 0x00000031U);
    feedNav(0x35U, satPayload, sizeof(satPayload));

    TEST_ASSERT_TRUE(gnssUbxGetSatellite(0U, &sat));
    TEST_ASSERT_EQUAL_UINT8(2U, sat.gnssId);
    TEST_ASSERT_EQUAL_UINT8(9U, sat.svId);

    sigPayload[5] = 1U; /* numSigs */
    putNavSigEntry(&sigPayload[8], 0U, 5U, 3U, 42U, 7U, 0x0003U);
    feedNav(0x43U, sigPayload, sizeof(sigPayload));

    /* A later NAV-SAT must not overwrite the active NAV-SIG table. */
    satPayload[5] = 1U;
    putNavSatEntry(&satPayload[8], 4U, 30U, 10U, 0x00000044U);
    feedNav(0x35U, satPayload, sizeof(satPayload));

    TEST_ASSERT_TRUE(gnssUbxGetSatellite(0U, &sat));
    TEST_ASSERT_EQUAL_UINT8(0U, sat.gnssId);
    TEST_ASSERT_EQUAL_UINT8(5U, sat.svId);
    TEST_ASSERT_EQUAL_UINT8(3U, sat.sigId);
    TEST_ASSERT_EQUAL_UINT8(42U, sat.cno);
    TEST_ASSERT_EQUAL_UINT8(7U, sat.quality);
    TEST_ASSERT_EQUAL_UINT16(0x0003U, sat.sigFlags);
}

void test_nav_sig_truncates_at_capacity(void)
{
    uint8_t p[8U + (GNSS_UBX_MAX_SATELLITES * 16U)] = {0};
    gnssUbxSatellite_t sat;

    p[4] = 0U; /* version */
    p[5] = (uint8_t)(GNSS_UBX_MAX_SATELLITES + 1U); /* declares 65 */
    for (uint8_t i = 0U; i < GNSS_UBX_MAX_SATELLITES; i++) {
        putNavSigEntry(&p[8U + (i * 16U)], 0U, i, 0U, 30U, 4U, 0x0001U);
    }
    /* The declared extra entry is not present in the payload. */
    feedNav(0x43U, p, sizeof(p));

    TEST_ASSERT_TRUE(gnssUbxGetSatellite(0U, &sat));
    TEST_ASSERT_EQUAL_UINT8(0U, sat.svId);
    TEST_ASSERT_TRUE(gnssUbxGetSatellite(GNSS_UBX_MAX_SATELLITES - 1U, &sat));
    TEST_ASSERT_EQUAL_UINT8(GNSS_UBX_MAX_SATELLITES - 1U, sat.svId);
    TEST_ASSERT_FALSE(gnssUbxGetSatellite(GNSS_UBX_MAX_SATELLITES, &sat));
}

void test_nav_sat_truncates_at_capacity(void)
{
    uint8_t p[8U + (70U * 12U)] = {0};
    gnssUbxSatellite_t sat;

    p[5] = 70U; /* numSvs */
    for (uint8_t i = 0U; i < 70U; i++) {
        putNavSatEntry(&p[8U + (i * 12U)], 0U, i, 30U, 0x00000014U);
    }
    feedNav(0x35U, p, sizeof(p));

    TEST_ASSERT_TRUE(gnssUbxGetSatellite(0U, &sat));
    TEST_ASSERT_EQUAL_UINT8(0U, sat.svId);
    TEST_ASSERT_TRUE(gnssUbxGetSatellite(GNSS_UBX_MAX_SATELLITES - 1U, &sat));
    TEST_ASSERT_EQUAL_UINT8(GNSS_UBX_MAX_SATELLITES - 1U, sat.svId);
    TEST_ASSERT_FALSE(gnssUbxGetSatellite(GNSS_UBX_MAX_SATELLITES, &sat));
}

void test_new_satellite_table_clears_old_entries(void)
{
    uint8_t p[8U + (2U * 16U)] = {0};
    gnssUbxSatellite_t sat;

    p[4] = 0U;
    p[5] = 2U;
    putNavSigEntry(&p[8], 0U, 1U, 0U, 40U, 7U, 0x0003U);
    putNavSigEntry(&p[8U + 16U], 0U, 2U, 0U, 41U, 7U, 0x0003U);
    feedNav(0x43U, p, sizeof(p));
    TEST_ASSERT_TRUE(gnssUbxGetSatellite(1U, &sat));

    memset(p, 0, sizeof(p));
    p[4] = 0U;
    p[5] = 1U;
    putNavSigEntry(&p[8], 0U, 7U, 0U, 44U, 5U, 0x0001U);
    feedNav(0x43U, p, sizeof(p));

    TEST_ASSERT_TRUE(gnssUbxGetSatellite(0U, &sat));
    TEST_ASSERT_EQUAL_UINT8(7U, sat.svId);
    TEST_ASSERT_FALSE(gnssUbxGetSatellite(1U, &sat));
    TEST_ASSERT_FALSE(gnssUbxGetSatellite(2U, &sat));
}

void test_satellite_clear_and_parser_reset(void)
{
    uint8_t sigPayload[8U + 16U] = {0};
    uint8_t satPayload[8U + 12U] = {0};
    gnssUbxSatellite_t sat;

    sigPayload[5] = 1U;
    putNavSigEntry(&sigPayload[8], 0U, 5U, 0U, 42U, 7U, 0x0003U);
    feedNav(0x43U, sigPayload, sizeof(sigPayload));
    TEST_ASSERT_TRUE(gnssUbxGetSatellite(0U, &sat));

    gnssUbxSatellitesClear();
    TEST_ASSERT_EQUAL_UINT8(GNSS_UBX_MAX_SATELLITES, gnssUbxSatelliteCount());
    TEST_ASSERT_FALSE(gnssUbxGetSatellite(0U, &sat));

    /* Clearing the table also releases the NAV-SIG priority. */
    satPayload[5] = 1U;
    putNavSatEntry(&satPayload[8], 2U, 9U, 20U, 0x00000022U);
    feedNav(0x35U, satPayload, sizeof(satPayload));
    TEST_ASSERT_TRUE(gnssUbxGetSatellite(0U, &sat));
    TEST_ASSERT_EQUAL_UINT8(2U, sat.gnssId);

    ubxParseReset();
    TEST_ASSERT_FALSE(gnssUbxGetSatellite(0U, &sat));
}

void test_satellite_short_payloads_are_safe(void)
{
    uint8_t sigHeader[6] = {0};
    uint8_t satHeader[10] = {0};
    gnssUbxSatellite_t sat;

    sigHeader[4] = 0U;
    sigHeader[5] = 2U; /* declares 2 entries, payload truncated */
    feedNav(0x43U, sigHeader, sizeof(sigHeader));
    TEST_ASSERT_FALSE(gnssUbxGetSatellite(0U, &sat));

    satHeader[5] = 2U; /* declares 2 entries, payload truncated */
    feedNav(0x35U, satHeader, sizeof(satHeader));
    TEST_ASSERT_FALSE(gnssUbxGetSatellite(0U, &sat));
}

void test_satellite_frames_do_not_change_fix(void)
{
    uint8_t pvt[92] = {0};
    uint8_t sigPayload[8U + 16U] = {0};
    uint8_t satPayload[8U + 12U] = {0};
    gnssFix_t before;
    gnssFix_t after;
    gnssFix_t pubBefore;
    gnssFix_t pubAfter;

    pvt[20] = 3U;
    pvt[21] = 1U;
    pvt[23] = 11U;
    putI32(&pvt[24], 115166667);
    putI32(&pvt[28], 481173000);
    putI32(&pvt[36], 545400);
    feedNav(0x07U, pvt, sizeof(pvt));
    TEST_ASSERT_TRUE(gnssSolutionGetDriver(&before));
    TEST_ASSERT_TRUE(gnssGetFix(&pubBefore));

    sigPayload[5] = 1U;
    putNavSigEntry(&sigPayload[8], 0U, 5U, 0U, 42U, 7U, 0x0003U);
    feedNav(0x43U, sigPayload, sizeof(sigPayload));

    satPayload[5] = 1U;
    putNavSatEntry(&satPayload[8], 2U, 9U, 20U, 0x00000022U);
    feedNav(0x35U, satPayload, sizeof(satPayload));

    TEST_ASSERT_TRUE(gnssSolutionGetDriver(&after));
    TEST_ASSERT_EQUAL_MEMORY(&before, &after, sizeof(before));
    TEST_ASSERT_TRUE(gnssGetFix(&pubAfter));
    TEST_ASSERT_EQUAL_MEMORY(&pubBefore, &pubAfter, sizeof(pubBefore));
    TEST_ASSERT_EQUAL_UINT8(11U, after.satellites);
    TEST_ASSERT_EQUAL_INT32(481173000, after.latE7);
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
    RUN_TEST(test_nav_sig_table_fields);
    RUN_TEST(test_nav_sat_fallback_mapping);
    RUN_TEST(test_nav_sig_is_priority_over_nav_sat);
    RUN_TEST(test_nav_sig_truncates_at_capacity);
    RUN_TEST(test_nav_sat_truncates_at_capacity);
    RUN_TEST(test_new_satellite_table_clears_old_entries);
    RUN_TEST(test_satellite_clear_and_parser_reset);
    RUN_TEST(test_satellite_short_payloads_are_safe);
    RUN_TEST(test_satellite_frames_do_not_change_fix);
    return UNITY_END();
}
