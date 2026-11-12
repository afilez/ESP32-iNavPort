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

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_valid_mon_ver_counts_one_packet);
    RUN_TEST(test_bad_checksum_is_counted_and_next_frame_parses);
    RUN_TEST(test_oversize_length_errors_without_overrun);
    RUN_TEST(test_unknown_message_is_not_an_error);
    RUN_TEST(test_fragmented_feed_matches_whole_frame);
    RUN_TEST(test_ack_latch_is_consumed_once);
    return UNITY_END();
}
