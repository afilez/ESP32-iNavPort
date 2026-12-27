/*
 * SBUS servo-output host test.
 *
 * Links the real encoder/sender against the serial usage table and the host
 * platform mock; no platform UART source is part of this target.
 */
#include "unity.h"

#include "mock_serial_platform.h"
#include "protocol/sbus/sbus.h"
#include "protocol/sbus/sbus_output.h"
#include "uart/serial_port.h"

#include <stdint.h>
#include <string.h>

static uint32_t s_nowMs;
#define TEST_SERIAL_QUEUE_SIZE 1024u

uint32_t platformMillis(void)
{
    return s_nowMs;
}

void setUp(void)
{
    serialInit();
    mockSerialPlatformReset();
    s_nowMs = 1000u;
}

void tearDown(void)
{
}

static uartFrameFormat_t frame8e2(void)
{
    uartFrameFormat_t frame = { HAL_UART_DATA_BITS_8, HAL_UART_PARITY_EVEN,
                                HAL_UART_STOP_BITS_2 };

    return frame;
}

static bool openStandalone(void)
{
    return serialOpen(2u, PORT_FUNCTION_SBUS_OUTPUT, SBUS_BAUDRATE, frame8e2(),
                      false, true, SERIAL_COMM_SIMPLEX_TX, NULL);
}

static void takeAndParse(uint8_t identifier, sbusFrame_t *parsed)
{
    uint8_t frame[SBUS_OUTPUT_FRAME_SIZE];

    TEST_ASSERT_EQUAL_INT((int)sizeof(frame),
                          mockSerialPlatformTakeTx(identifier, frame,
                                                   (int)sizeof(frame)));
    TEST_ASSERT_TRUE(sbusParseFrame(frame, parsed));
}

static void test_frame_header_flags_and_end(void)
{
    uint16_t channels[SBUS_OUTPUT_CHANNEL_COUNT];
    uint8_t frame[SBUS_OUTPUT_FRAME_SIZE];
    sbusFrame_t parsed;

    for (uint8_t i = 0; i < SBUS_OUTPUT_CHANNEL_COUNT; ++i) {
        channels[i] = 1500u;
    }
    sbusOutputEncodeFrame(channels, 0u, frame);

    TEST_ASSERT_EQUAL_UINT8(SBUS_SYNC_BYTE, frame[0]);
    TEST_ASSERT_EQUAL_UINT8(0u, frame[23]);
    TEST_ASSERT_EQUAL_UINT8(0u, frame[SBUS_OUTPUT_FRAME_SIZE - 1u]);
    TEST_ASSERT_TRUE(sbusParseFrame(frame, &parsed));
    TEST_ASSERT_FALSE(parsed.failsafe);
    TEST_ASSERT_FALSE(parsed.frameLost);

    sbusOutputEncodeFrame(channels, SBUS_FLAG_FRAME_LOST, frame);
    TEST_ASSERT_EQUAL_UINT8(SBUS_FLAG_FRAME_LOST, frame[23]);
}

static void test_us_to_raw_inverse_and_clamp(void)
{
    TEST_ASSERT_EQUAL_UINT16(192u, sbusOutputUsToRaw(1000u));
    TEST_ASSERT_EQUAL_UINT16(992u, sbusOutputUsToRaw(1500u));
    TEST_ASSERT_EQUAL_UINT16(1792u, sbusOutputUsToRaw(2000u));
    TEST_ASSERT_EQUAL_UINT16(SBUS_RAW_MIN, sbusOutputUsToRaw(0u));
    TEST_ASSERT_EQUAL_UINT16(SBUS_RAW_MAX, sbusOutputUsToRaw(3000u));
}

static void test_sixteen_channel_packing_round_trips(void)
{
    uint16_t channels[SBUS_OUTPUT_CHANNEL_COUNT];
    uint8_t frame[SBUS_OUTPUT_FRAME_SIZE];
    sbusFrame_t parsed;

    for (uint8_t i = 0; i < SBUS_OUTPUT_CHANNEL_COUNT; ++i) {
        channels[i] = (uint16_t)(1000u + (uint16_t)i * 50u);
    }
    sbusOutputEncodeFrame(channels, 0u, frame);

    TEST_ASSERT_TRUE(sbusParseFrame(frame, &parsed));
    for (uint8_t i = 0; i < SBUS_OUTPUT_CHANNEL_COUNT; ++i) {
        TEST_ASSERT_EQUAL_UINT16(channels[i], parsed.channels[i]);
    }
}

static void test_send_when_buffer_accepts_and_skip_when_full(void)
{
    uint16_t channels[SBUS_OUTPUT_CHANNEL_COUNT];
    uint8_t fill[TEST_SERIAL_QUEUE_SIZE];
    uint8_t drain[TEST_SERIAL_QUEUE_SIZE];
    sbusFrame_t parsed;

    for (uint8_t i = 0; i < SBUS_OUTPUT_CHANNEL_COUNT; ++i) {
        channels[i] = 1500u;
    }
    TEST_ASSERT_TRUE(openStandalone());
    TEST_ASSERT_TRUE(sbusOutputInit());
    sbusOutputSetChannels(channels, SBUS_OUTPUT_CHANNEL_COUNT);

    sbusOutputProcess();
    TEST_ASSERT_EQUAL_INT((int)SBUS_OUTPUT_FRAME_SIZE,
                          mockSerialPlatformTxPending(2u));
    sbusOutputProcess();
    TEST_ASSERT_EQUAL_INT((int)(2u * SBUS_OUTPUT_FRAME_SIZE),
                          mockSerialPlatformTxPending(2u));

    mockSerialPlatformReset();
    serialInit();
    TEST_ASSERT_TRUE(openStandalone());
    TEST_ASSERT_TRUE(sbusOutputInit());
    sbusOutputSetChannels(channels, SBUS_OUTPUT_CHANNEL_COUNT);
    memset(fill, 0x5A, sizeof(fill));
    TEST_ASSERT_EQUAL_INT((int)(sizeof(fill) - 1u),
                          serialWrite(2u, fill, (int)(sizeof(fill) - 1u)));
    sbusOutputProcess();
    TEST_ASSERT_EQUAL_INT((int)(sizeof(fill) - 1u),
                          mockSerialPlatformTxPending(2u));

    TEST_ASSERT_EQUAL_INT((int)(sizeof(fill) - 1u),
                          mockSerialPlatformTakeTx(2u, drain,
                                                   (int)sizeof(drain)));
    sbusOutputProcess();
    TEST_ASSERT_EQUAL_INT((int)SBUS_OUTPUT_FRAME_SIZE,
                          mockSerialPlatformTxPending(2u));
    takeAndParse(2u, &parsed);
    TEST_ASSERT_EQUAL_UINT16(1500u, parsed.channels[0]);
}

static void test_standalone_is_tx_only_and_frame_is_current(void)
{
    uint8_t rxByte = 0u;
    sbusFrame_t parsed;

    TEST_ASSERT_TRUE(openStandalone());
    TEST_ASSERT_TRUE(sbusOutputInit());
    TEST_ASSERT_EQUAL_UINT8(2u, sbusOutputPort());

    sbusOutputSetChannel(0u, 1000u);
    sbusOutputSetChannel(1u, 1500u);
    sbusOutputSetChannel(2u, 2000u);
    sbusOutputProcess();

    takeAndParse(2u, &parsed);
    TEST_ASSERT_EQUAL_UINT16(1000u, parsed.channels[0]);
    TEST_ASSERT_EQUAL_UINT16(1500u, parsed.channels[1]);
    TEST_ASSERT_EQUAL_UINT16(2000u, parsed.channels[2]);
    TEST_ASSERT_EQUAL_INT(0, serialRead(2u, &rxByte, 1, 0));
}

static void test_rx_plus_sbus_uses_full_duplex_usage_record(void)
{
    const uint8_t rxData[2] = { 0x12u, 0x34u };
    uint8_t rxRead[2];
    sbusFrame_t parsed;

    TEST_ASSERT_TRUE(serialOpen(1u, PORT_FUNCTION_SERIAL_RX, SBUS_BAUDRATE,
                                frame8e2(), true, true,
                                SERIAL_COMM_FULL_DUPLEX, NULL));
    TEST_ASSERT_TRUE(sbusOutputInit());
    TEST_ASSERT_EQUAL_UINT8(1u, sbusOutputPort());

    sbusOutputSetChannel(0u, 1850u);
    sbusOutputProcess();
    takeAndParse(1u, &parsed);
    TEST_ASSERT_EQUAL_UINT16(1850u, parsed.channels[0]);

    mockSerialPlatformQueueRx(1u, rxData, (int)sizeof(rxData));
    TEST_ASSERT_EQUAL_INT((int)sizeof(rxData),
                          serialRead(1u, rxRead, (int)sizeof(rxRead), 0));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(rxData, rxRead, sizeof(rxData));
}

static void test_rx_plus_sbus_inactive_when_live_baud_mismatches(void)
{
    static const uint32_t bauds[] = { 420000u, 115200u };

    for (size_t i = 0; i < sizeof(bauds) / sizeof(bauds[0]); ++i) {
        serialInit();
        mockSerialPlatformReset();
        s_nowMs = 1000u;

        TEST_ASSERT_TRUE(serialOpen(1u, PORT_FUNCTION_SERIAL_RX, bauds[i],
                                    frame8e2(), true, true,
                                    SERIAL_COMM_FULL_DUPLEX, NULL));
        TEST_ASSERT_FALSE(sbusOutputInit());
        TEST_ASSERT_FALSE(sbusOutputIsActive());

        sbusOutputSetChannel(0u, 1000u);
        sbusOutputProcess();
        TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(1u));
    }
}

static void test_failsafe_flag_and_setters(void)
{
    uint16_t channels[SBUS_OUTPUT_CHANNEL_COUNT];
    sbusFrame_t parsed;

    for (uint8_t i = 0; i < SBUS_OUTPUT_CHANNEL_COUNT; ++i) {
        channels[i] = 1500u;
    }
    TEST_ASSERT_TRUE(openStandalone());
    TEST_ASSERT_TRUE(sbusOutputInit());
    sbusOutputSetChannels(channels, SBUS_OUTPUT_CHANNEL_COUNT);
    sbusOutputSetFailsafe(true);

    sbusOutputProcess();
    takeAndParse(2u, &parsed);
    TEST_ASSERT_TRUE(parsed.failsafe);
    TEST_ASSERT_EQUAL_UINT8(SBUS_FLAG_FAILSAFE, parsed.flags);

    sbusOutputSetFailsafe(false);
    sbusOutputProcess();
    takeAndParse(2u, &parsed);
    TEST_ASSERT_FALSE(parsed.failsafe);
    TEST_ASSERT_EQUAL_UINT8(0u, parsed.flags);
}

static void test_digital_flags_from_channels_16_and_17(void)
{
    uint16_t channels[SBUS_OUTPUT_CHANNEL_COUNT];
    sbusFrame_t parsed;

    for (uint8_t i = 0; i < SBUS_OUTPUT_CHANNEL_COUNT; ++i) {
        channels[i] = 1500u;
    }
    TEST_ASSERT_TRUE(openStandalone());
    TEST_ASSERT_TRUE(sbusOutputInit());
    sbusOutputSetChannels(channels, SBUS_OUTPUT_CHANNEL_COUNT);
    sbusOutputSetChannel(SBUS_OUTPUT_DG1_CHANNEL, 1600u);
    sbusOutputSetChannel(SBUS_OUTPUT_DG2_CHANNEL, 1400u);
    sbusOutputProcess();
    takeAndParse(2u, &parsed);
    TEST_ASSERT_TRUE(parsed.flags & SBUS_FLAG_CHANNEL_17);
    TEST_ASSERT_FALSE(parsed.flags & SBUS_FLAG_CHANNEL_18);

    sbusOutputSetChannel(SBUS_OUTPUT_DG1_CHANNEL, 1400u);
    sbusOutputSetChannel(SBUS_OUTPUT_DG2_CHANNEL, 1600u);
    sbusOutputProcess();
    takeAndParse(2u, &parsed);
    TEST_ASSERT_FALSE(parsed.flags & SBUS_FLAG_CHANNEL_17);
    TEST_ASSERT_TRUE(parsed.flags & SBUS_FLAG_CHANNEL_18);
}

static void test_init_without_binding_is_inactive(void)
{
    TEST_ASSERT_FALSE(sbusOutputInit());
    TEST_ASSERT_FALSE(sbusOutputIsActive());
    sbusOutputProcess();
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(0u));
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(1u));
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(2u));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_frame_header_flags_and_end);
    RUN_TEST(test_us_to_raw_inverse_and_clamp);
    RUN_TEST(test_sixteen_channel_packing_round_trips);
    RUN_TEST(test_send_when_buffer_accepts_and_skip_when_full);
    RUN_TEST(test_standalone_is_tx_only_and_frame_is_current);
    RUN_TEST(test_rx_plus_sbus_uses_full_duplex_usage_record);
    RUN_TEST(test_rx_plus_sbus_inactive_when_live_baud_mismatches);
    RUN_TEST(test_failsafe_flag_and_setters);
    RUN_TEST(test_digital_flags_from_channels_16_and_17);
    RUN_TEST(test_init_without_binding_is_inactive);
    return UNITY_END();
}
