/*
 * SBUS parser tests.
 *
 * Frames are packed by the test builder rather than by the parser's own
 * helpers, so the wire layout is exercised independently of the decoder.
 */

#include "unity.h"
#include "sbus.h"

#include <stdint.h>
#include <string.h>

static void buildFrame(const uint16_t raw[SBUS_CHANNEL_COUNT], uint8_t flags,
                       uint8_t footer, uint8_t out[SBUS_FRAME_SIZE])
{
    uint32_t bit = 0u;

    memset(out, 0, SBUS_FRAME_SIZE);
    out[0] = SBUS_SYNC_BYTE;

    for (uint8_t channel = 0u; channel < SBUS_CHANNEL_COUNT; channel++) {
        const uint32_t value = (uint32_t)raw[channel] & 0x7FFu;

        for (uint8_t b = 0u; b < 11u; b++) {
            if ((value & (1u << b)) != 0u) {
                out[1u + (bit >> 3)] |= (uint8_t)(1u << (bit & 7u));
            }
            bit++;
        }
    }

    out[23] = flags;
    out[24] = footer;
}

static void fillRaw(uint16_t raw[SBUS_CHANNEL_COUNT], uint16_t value)
{
    for (uint8_t channel = 0u; channel < SBUS_CHANNEL_COUNT; channel++) {
        raw[channel] = value;
    }
}

static void feedFrame(const uint8_t frame[SBUS_FRAME_SIZE], uint32_t nowMs)
{
    for (uint8_t i = 0u; i < SBUS_FRAME_SIZE; i++) {
        sbusPushByte(frame[i], nowMs);
    }
}

static void assertAllChannels(uint16_t expected)
{
    TEST_ASSERT_EQUAL_UINT16(expected, sbusGetChannel(0u));
    TEST_ASSERT_EQUAL_UINT16(expected, sbusGetChannel(1u));
    TEST_ASSERT_EQUAL_UINT16(expected, sbusGetChannel(2u));
    TEST_ASSERT_EQUAL_UINT16(expected, sbusGetChannel(3u));
    TEST_ASSERT_EQUAL_UINT16(expected, sbusGetChannel(4u));
    TEST_ASSERT_EQUAL_UINT16(expected, sbusGetChannel(5u));
    TEST_ASSERT_EQUAL_UINT16(expected, sbusGetChannel(6u));
    TEST_ASSERT_EQUAL_UINT16(expected, sbusGetChannel(7u));
    TEST_ASSERT_EQUAL_UINT16(expected, sbusGetChannel(8u));
    TEST_ASSERT_EQUAL_UINT16(expected, sbusGetChannel(9u));
    TEST_ASSERT_EQUAL_UINT16(expected, sbusGetChannel(10u));
    TEST_ASSERT_EQUAL_UINT16(expected, sbusGetChannel(11u));
    TEST_ASSERT_EQUAL_UINT16(expected, sbusGetChannel(12u));
    TEST_ASSERT_EQUAL_UINT16(expected, sbusGetChannel(13u));
    TEST_ASSERT_EQUAL_UINT16(expected, sbusGetChannel(14u));
    TEST_ASSERT_EQUAL_UINT16(expected, sbusGetChannel(15u));
}

void setUp(void)
{
    sbusInit();
}

void tearDown(void)
{
}

void test_all_channels_min(void)
{
    uint16_t raw[SBUS_CHANNEL_COUNT];
    uint8_t frame[SBUS_FRAME_SIZE];

    fillRaw(raw, SBUS_RAW_MIN);
    buildFrame(raw, 0u, 0x00u, frame);
    feedFrame(frame, 1000u);

    TEST_ASSERT_TRUE(sbusHasFrame());
    TEST_ASSERT_TRUE(sbusIsValid());
    TEST_ASSERT_FALSE(sbusIsFailsafe());
    TEST_ASSERT_FALSE(sbusIsFrameLost());
    assertAllChannels(1000u);
}

void test_all_channels_center(void)
{
    uint16_t raw[SBUS_CHANNEL_COUNT];
    uint8_t frame[SBUS_FRAME_SIZE];

    fillRaw(raw, 993u);
    buildFrame(raw, 0u, 0x00u, frame);
    feedFrame(frame, 1000u);

    TEST_ASSERT_TRUE(sbusIsValid());
    assertAllChannels(1500u);
}

void test_all_channels_max(void)
{
    uint16_t raw[SBUS_CHANNEL_COUNT];
    uint8_t frame[SBUS_FRAME_SIZE];

    fillRaw(raw, SBUS_RAW_MAX);
    buildFrame(raw, 0u, 0x00u, frame);
    feedFrame(frame, 1000u);

    TEST_ASSERT_TRUE(sbusIsValid());
    assertAllChannels(2000u);
}

void test_known_bit_packing(void)
{
    static const uint16_t raw[SBUS_CHANNEL_COUNT] = {
        173u, 200u, 300u, 400u, 500u, 600u, 700u, 800u,
        900u, 1000u, 1100u, 1200u, 1300u, 1400u, 1500u, 1812u,
    };
    static const uint16_t expected[SBUS_CHANNEL_COUNT] = {
        1000u, 1005u, 1067u, 1130u, 1192u, 1255u, 1317u, 1380u,
        1442u, 1505u, 1567u, 1630u, 1692u, 1755u, 1817u, 2000u,
    };
    uint8_t frame[SBUS_FRAME_SIZE];

    buildFrame(raw, 0u, 0x00u, frame);
    feedFrame(frame, 1000u);

    for (uint8_t channel = 0u; channel < SBUS_CHANNEL_COUNT; channel++) {
        TEST_ASSERT_EQUAL_UINT16(expected[channel], sbusGetChannel(channel));
    }
}

void test_raw_scaling_clamps(void)
{
    TEST_ASSERT_EQUAL_UINT16(1000u, sbusRawToUs(0u));
    TEST_ASSERT_EQUAL_UINT16(1000u, sbusRawToUs(172u));
    TEST_ASSERT_EQUAL_UINT16(1000u, sbusRawToUs(173u));
    TEST_ASSERT_EQUAL_UINT16(1000u, sbusRawToUs(193u));
    TEST_ASSERT_EQUAL_UINT16(1500u, sbusRawToUs(993u));
    TEST_ASSERT_EQUAL_UINT16(2000u, sbusRawToUs(1792u));
    TEST_ASSERT_EQUAL_UINT16(2000u, sbusRawToUs(1812u));
    TEST_ASSERT_EQUAL_UINT16(2000u, sbusRawToUs(1813u));
    TEST_ASSERT_EQUAL_UINT16(2000u, sbusRawToUs(2047u));
}

void test_failsafe_flag(void)
{
    uint16_t raw[SBUS_CHANNEL_COUNT];
    uint8_t frame[SBUS_FRAME_SIZE];
    sbusStats_t stats;

    fillRaw(raw, 1200u);
    buildFrame(raw, SBUS_FLAG_FAILSAFE, 0x00u, frame);
    feedFrame(frame, 500u);

    sbusGetStats(&stats);
    TEST_ASSERT_TRUE(sbusHasFrame());
    TEST_ASSERT_FALSE(sbusIsValid());
    TEST_ASSERT_TRUE(sbusIsFailsafe());
    TEST_ASSERT_FALSE(sbusIsFrameLost());
    TEST_ASSERT_EQUAL_UINT32(1u, stats.validFrames);
    TEST_ASSERT_EQUAL_UINT32(1u, stats.failsafeFrames);
    TEST_ASSERT_EQUAL_UINT32(0u, stats.lostFrames);
    TEST_ASSERT_EQUAL_UINT16(1630u, sbusGetChannel(0u));
}

void test_frame_lost_flag(void)
{
    uint16_t raw[SBUS_CHANNEL_COUNT];
    uint8_t frame[SBUS_FRAME_SIZE];
    sbusStats_t stats;

    fillRaw(raw, 1300u);
    buildFrame(raw, SBUS_FLAG_FRAME_LOST, 0x00u, frame);
    feedFrame(frame, 500u);

    sbusGetStats(&stats);
    TEST_ASSERT_TRUE(sbusIsValid());
    TEST_ASSERT_FALSE(sbusIsFailsafe());
    TEST_ASSERT_TRUE(sbusIsFrameLost());
    TEST_ASSERT_EQUAL_UINT32(1u, stats.validFrames);
    TEST_ASSERT_EQUAL_UINT32(0u, stats.failsafeFrames);
    TEST_ASSERT_EQUAL_UINT32(1u, stats.lostFrames);
    TEST_ASSERT_EQUAL_UINT16(1692u, sbusGetChannel(0u));
}

void test_bad_footer_keeps_previous_channels(void)
{
    uint16_t raw[SBUS_CHANNEL_COUNT];
    uint8_t good[SBUS_FRAME_SIZE];
    uint8_t bad[SBUS_FRAME_SIZE];
    sbusStats_t stats;

    fillRaw(raw, 1200u);
    buildFrame(raw, 0u, 0x00u, good);
    feedFrame(good, 100u);

    fillRaw(raw, 1300u);
    buildFrame(raw, 0u, 0xAAu, bad);
    feedFrame(bad, 120u);

    sbusGetStats(&stats);
    TEST_ASSERT_TRUE(sbusHasFrame());
    TEST_ASSERT_FALSE(sbusIsValid());
    TEST_ASSERT_EQUAL_UINT32(1u, stats.validFrames);
    TEST_ASSERT_EQUAL_UINT32(1u, stats.frameErrors);
    TEST_ASSERT_EQUAL_UINT32(1u, stats.resyncs);
    assertAllChannels(1630u);
}

void test_bad_start_is_rejected_by_whole_frame_parser(void)
{
    uint16_t raw[SBUS_CHANNEL_COUNT];
    uint8_t frame[SBUS_FRAME_SIZE];
    sbusFrame_t parsed;

    fillRaw(raw, 1200u);
    buildFrame(raw, 0u, 0x00u, frame);
    frame[0] = 0x00u;

    memset(&parsed, 0, sizeof(parsed));
    TEST_ASSERT_FALSE(sbusParseFrame(frame, &parsed));
    TEST_ASSERT_FALSE(parsed.valid);
}

void test_bad_start_byte_stream_is_ignored(void)
{
    uint16_t raw[SBUS_CHANNEL_COUNT];
    uint8_t frame[SBUS_FRAME_SIZE];
    sbusStats_t stats;

    fillRaw(raw, 1200u);
    buildFrame(raw, 0u, 0x00u, frame);
    frame[0] = 0x00u;
    feedFrame(frame, 100u);

    sbusGetStats(&stats);
    TEST_ASSERT_FALSE(sbusHasFrame());
    TEST_ASSERT_FALSE(sbusIsValid());
    TEST_ASSERT_EQUAL_UINT32(0u, stats.validFrames);
    TEST_ASSERT_EQUAL_UINT32(0u, stats.frameErrors);
}

void test_short_frame_publishes_nothing(void)
{
    uint16_t raw[SBUS_CHANNEL_COUNT];
    uint8_t frame[SBUS_FRAME_SIZE];

    fillRaw(raw, 1200u);
    buildFrame(raw, 0u, 0x00u, frame);

    for (uint8_t i = 0u; i < 10u; i++) {
        sbusPushByte(frame[i], 100u);
    }

    TEST_ASSERT_FALSE(sbusHasFrame());
    TEST_ASSERT_FALSE(sbusIsValid());
    TEST_ASSERT_TRUE(sbusIsTimedOut(100u));
    TEST_ASSERT_EQUAL_UINT32(UINT32_MAX, sbusGetLastFrameAgeMs(100u));
}

void test_byte_by_byte_frame(void)
{
    uint16_t raw[SBUS_CHANNEL_COUNT];
    uint8_t frame[SBUS_FRAME_SIZE];

    fillRaw(raw, 1200u);
    buildFrame(raw, 0u, 0x00u, frame);

    for (uint8_t i = 0u; i < SBUS_FRAME_SIZE - 1u; i++) {
        sbusPushByte(frame[i], 700u);
        TEST_ASSERT_FALSE(sbusHasFrame());
    }

    sbusPushByte(frame[SBUS_FRAME_SIZE - 1u], 700u);

    TEST_ASSERT_TRUE(sbusHasFrame());
    TEST_ASSERT_TRUE(sbusIsValid());
    TEST_ASSERT_EQUAL_UINT32(700u, sbusGetLastFrameMs());
    assertAllChannels(1630u);
}

void test_garbage_then_frame_resyncs(void)
{
    static const uint8_t noise[] = {0xFFu, 0x55u, 0x00u, 0xAAu};
    uint16_t raw[SBUS_CHANNEL_COUNT];
    uint8_t frame[SBUS_FRAME_SIZE];
    sbusStats_t stats;

    for (uint8_t i = 0u; i < (uint8_t)sizeof(noise); i++) {
        sbusPushByte(noise[i], 100u);
    }

    fillRaw(raw, 1200u);
    buildFrame(raw, 0u, 0x00u, frame);
    feedFrame(frame, 120u);

    sbusGetStats(&stats);
    TEST_ASSERT_TRUE(sbusIsValid());
    TEST_ASSERT_EQUAL_UINT32(1u, stats.validFrames);
    TEST_ASSERT_EQUAL_UINT32(0u, stats.frameErrors);
    TEST_ASSERT_EQUAL_UINT32(1u, stats.resyncs);
    assertAllChannels(1630u);
}

void test_truncated_frame_preserves_next_start(void)
{
    uint16_t raw[SBUS_CHANNEL_COUNT];
    uint8_t frame[SBUS_FRAME_SIZE];
    uint8_t partial[10];
    sbusStats_t stats;

    memset(partial, 0xAA, sizeof(partial));
    partial[0] = SBUS_SYNC_BYTE;
    for (uint8_t i = 0u; i < (uint8_t)sizeof(partial); i++) {
        sbusPushByte(partial[i], 100u);
    }

    fillRaw(raw, 1200u);
    buildFrame(raw, 0u, 0x00u, frame);
    for (uint8_t i = 0u; i < 15u; i++) {
        sbusPushByte(frame[i], 120u);
    }

    sbusGetStats(&stats);
    TEST_ASSERT_EQUAL_UINT32(1u, stats.frameErrors);
    TEST_ASSERT_EQUAL_UINT32(1u, stats.resyncs);
    TEST_ASSERT_FALSE(sbusHasFrame());

    for (uint8_t i = 15u; i < SBUS_FRAME_SIZE; i++) {
        sbusPushByte(frame[i], 140u);
    }

    sbusGetStats(&stats);
    TEST_ASSERT_TRUE(sbusHasFrame());
    TEST_ASSERT_TRUE(sbusIsValid());
    TEST_ASSERT_EQUAL_UINT32(1u, stats.validFrames);
    TEST_ASSERT_EQUAL_UINT32(1u, stats.frameErrors);
    TEST_ASSERT_EQUAL_UINT32(1u, stats.resyncs);
    assertAllChannels(1630u);
}

void test_timeout_and_age(void)
{
    uint16_t raw[SBUS_CHANNEL_COUNT];
    uint8_t frame[SBUS_FRAME_SIZE];

    TEST_ASSERT_TRUE(sbusIsTimedOut(0u));
    TEST_ASSERT_EQUAL_UINT32(UINT32_MAX, sbusGetLastFrameAgeMs(0u));

    fillRaw(raw, 1200u);
    buildFrame(raw, 0u, 0x00u, frame);
    feedFrame(frame, 1000u);

    TEST_ASSERT_EQUAL_UINT32(0u, sbusGetLastFrameAgeMs(1000u));
    TEST_ASSERT_EQUAL_UINT32(50u, sbusGetLastFrameAgeMs(1050u));
    TEST_ASSERT_FALSE(sbusIsTimedOut(1050u));
    TEST_ASSERT_FALSE(sbusIsTimedOut(1100u));
    TEST_ASSERT_TRUE(sbusIsTimedOut(1101u));
    TEST_ASSERT_EQUAL_UINT32(101u, sbusGetLastFrameAgeMs(1101u));
}

void test_timeout_wraps(void)
{
    uint16_t raw[SBUS_CHANNEL_COUNT];
    uint8_t frame[SBUS_FRAME_SIZE];

    fillRaw(raw, 1200u);
    buildFrame(raw, 0u, 0x00u, frame);
    feedFrame(frame, 0xFFFFFFF0u);

    TEST_ASSERT_EQUAL_UINT32(36u, sbusGetLastFrameAgeMs(20u));
    TEST_ASSERT_FALSE(sbusIsTimedOut(20u));
    TEST_ASSERT_TRUE(sbusIsTimedOut(85u));
}

void test_whole_frame_helper(void)
{
    uint16_t raw[SBUS_CHANNEL_COUNT];
    uint8_t frame[SBUS_FRAME_SIZE];
    sbusFrame_t parsed;

    fillRaw(raw, 1200u);
    buildFrame(raw, 0u, 0x00u, frame);

    memset(&parsed, 0, sizeof(parsed));
    TEST_ASSERT_TRUE(sbusParseFrame(frame, &parsed));
    TEST_ASSERT_TRUE(parsed.valid);
    TEST_ASSERT_FALSE(parsed.failsafe);
    TEST_ASSERT_FALSE(parsed.frameLost);
    TEST_ASSERT_EQUAL_UINT8(0u, parsed.flags);
    TEST_ASSERT_EQUAL_UINT16(1630u, parsed.channels[0]);
    TEST_ASSERT_EQUAL_UINT16(1630u, parsed.channels[15]);
    TEST_ASSERT_FALSE(sbusHasFrame());

    buildFrame(raw, SBUS_FLAG_FAILSAFE | SBUS_FLAG_FRAME_LOST, 0x34u, frame);
    TEST_ASSERT_TRUE(sbusParseFrame(frame, &parsed));
    TEST_ASSERT_TRUE(parsed.failsafe);
    TEST_ASSERT_TRUE(parsed.frameLost);
    TEST_ASSERT_EQUAL_UINT8(0x0Cu, parsed.flags);

    frame[24] = 0xAAu;
    memset(&parsed, 0x5A, sizeof(parsed));
    TEST_ASSERT_FALSE(sbusParseFrame(frame, &parsed));
    TEST_ASSERT_EQUAL_UINT16(0x5A5Au, parsed.channels[0]);
}

void test_footer_set(void)
{
    static const uint8_t accepted[] = {0x00u, 0x04u, 0x14u, 0x24u, 0x34u};
    uint16_t raw[SBUS_CHANNEL_COUNT];
    uint8_t frame[SBUS_FRAME_SIZE];
    sbusFrame_t parsed;

    fillRaw(raw, 1200u);
    for (uint8_t i = 0u; i < (uint8_t)sizeof(accepted); i++) {
        buildFrame(raw, 0u, accepted[i], frame);
        TEST_ASSERT_TRUE(sbusParseFrame(frame, &parsed));
        TEST_ASSERT_EQUAL_UINT8(accepted[i], frame[24]);
        TEST_ASSERT_TRUE(parsed.valid);
    }

    buildFrame(raw, 0u, 0x01u, frame);
    TEST_ASSERT_FALSE(sbusParseFrame(frame, &parsed));
    buildFrame(raw, 0u, 0xFFu, frame);
    TEST_ASSERT_FALSE(sbusParseFrame(frame, &parsed));
}

void test_stats_and_init_reset(void)
{
    uint16_t raw[SBUS_CHANNEL_COUNT];
    uint8_t frame[SBUS_FRAME_SIZE];
    sbusStats_t stats;

    fillRaw(raw, 1200u);
    buildFrame(raw, 0u, 0x00u, frame);
    feedFrame(frame, 100u);
    buildFrame(raw, SBUS_FLAG_FAILSAFE, 0x00u, frame);
    feedFrame(frame, 120u);
    buildFrame(raw, SBUS_FLAG_FRAME_LOST, 0x00u, frame);
    feedFrame(frame, 140u);
    buildFrame(raw, 0u, 0xAAu, frame);
    feedFrame(frame, 160u);
    buildFrame(raw, 0u, 0x00u, frame);
    feedFrame(frame, 180u);

    sbusGetStats(&stats);
    TEST_ASSERT_EQUAL_UINT32(4u, stats.validFrames);
    TEST_ASSERT_EQUAL_UINT32(1u, stats.frameErrors);
    TEST_ASSERT_EQUAL_UINT32(1u, stats.failsafeFrames);
    TEST_ASSERT_EQUAL_UINT32(1u, stats.lostFrames);
    TEST_ASSERT_EQUAL_UINT32(1u, stats.resyncs);

    sbusInit();

    sbusGetStats(&stats);
    TEST_ASSERT_EQUAL_UINT32(0u, stats.validFrames);
    TEST_ASSERT_EQUAL_UINT32(0u, stats.frameErrors);
    TEST_ASSERT_EQUAL_UINT32(0u, stats.failsafeFrames);
    TEST_ASSERT_EQUAL_UINT32(0u, stats.lostFrames);
    TEST_ASSERT_EQUAL_UINT32(0u, stats.resyncs);
    TEST_ASSERT_FALSE(sbusHasFrame());
    TEST_ASSERT_FALSE(sbusIsValid());
    TEST_ASSERT_EQUAL_UINT16(0u, sbusGetChannel(0u));
    TEST_ASSERT_EQUAL_UINT32(UINT32_MAX, sbusGetLastFrameAgeMs(0u));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_all_channels_min);
    RUN_TEST(test_all_channels_center);
    RUN_TEST(test_all_channels_max);
    RUN_TEST(test_known_bit_packing);
    RUN_TEST(test_raw_scaling_clamps);
    RUN_TEST(test_failsafe_flag);
    RUN_TEST(test_frame_lost_flag);
    RUN_TEST(test_bad_footer_keeps_previous_channels);
    RUN_TEST(test_bad_start_is_rejected_by_whole_frame_parser);
    RUN_TEST(test_bad_start_byte_stream_is_ignored);
    RUN_TEST(test_short_frame_publishes_nothing);
    RUN_TEST(test_byte_by_byte_frame);
    RUN_TEST(test_garbage_then_frame_resyncs);
    RUN_TEST(test_truncated_frame_preserves_next_start);
    RUN_TEST(test_timeout_and_age);
    RUN_TEST(test_timeout_wraps);
    RUN_TEST(test_whole_frame_helper);
    RUN_TEST(test_footer_set);
    RUN_TEST(test_stats_and_init_reset);
    return UNITY_END();
}
