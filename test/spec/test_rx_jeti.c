/*
 * JETI EX Bus receiver provider tests.
 *
 * Wire frames are built independently from the wire format (little-endian
 * channel words, CRC appended) so the provider decoder and CRC helpers are
 * exercised against byte-exact data.
 */

#include "unity.h"

#include "config/pg.h"
#include "config/port_config.h"
#include "fake_uart.h"
#include "mock_serial_platform.h"
#include "platform.h"
#include "protocol/jeti/jeti_exbus_protocol.h"
#include "rx/rx.h"
#include "rx/rx_jetiexbus.h"
#include "uart/serial_port.h"

#include <stdint.h>
#include <string.h>

#define TEST_PORT 0u
#define CHANNEL_FRAME_LEN 40

static int32_t s_paramReceiverType = RX_TYPE_SERIAL;
static int32_t s_paramReceiver2Type;
static int32_t s_paramProviderRx2 = PORT_PROVIDER_CRSF;
static rxInputConfig_t s_rxInput;

static const uint16_t RAW_A[JETIEXBUS_CHANNEL_COUNT] = {
    1000, 1060, 1120, 1180, 1240, 1300, 1360, 1420,
    1480, 1540, 1600, 1660, 1720, 1780, 1840, 1900
};

static const uint16_t RAW_B[JETIEXBUS_CHANNEL_COUNT] = {
    1500, 1510, 1520, 1530, 1540, 1550, 1560, 1570,
    1580, 1590, 1600, 1610, 1620, 1630, 1640, 1650
};

static const uint8_t FRAME_A[CHANNEL_FRAME_LEN] = {
    0x3e, 0x01, 0x28, 0x00, 0x31, 0x22,
    0x40, 0x1f, 0x21, 0x21, 0x02, 0x23, 0xe3, 0x24,
    0xc4, 0x26, 0xa5, 0x28, 0x86, 0x2a, 0x67, 0x2c,
    0x40, 0x2e, 0x21, 0x30, 0x02, 0x32, 0xe3, 0x33,
    0xc4, 0x35, 0xa5, 0x37, 0x86, 0x39, 0x67, 0x3b,
    0xa1, 0x47
};

static const uint8_t REQ_42[8] = {
    0x3d, 0x01, 0x08, 0x42, 0x3a, 0x00, 0x8f, 0xe4
};

static const uint8_t REQ_77[8] = {
    0x3d, 0x01, 0x08, 0x77, 0x3a, 0x00, 0x9c, 0x5b
};

static const uint8_t REQ_9[9] = {
    0x3d, 0x01, 0x09, 0x42, 0x3a, 0x00, 0x00, 0x5f, 0x77
};

extern rxRuntimeConfig_t rxRuntimeConfig;

const rxInputConfig_t *rxInputConfigGet(void)
{
    return &s_rxInput;
}

bool paramGet(const char *name, int32_t *value)
{
    if (strcmp(name, "receiver_type") == 0) {
        *value = s_paramReceiverType;
        return true;
    }
    if (strcmp(name, "receiver2_type") == 0) {
        *value = s_paramReceiver2Type;
        return true;
    }
    if (strcmp(name, "serialrx_provider_rx2") == 0) {
        *value = s_paramProviderRx2;
        return true;
    }
    return false;
}

static void buildChannelFrame(const uint16_t raw[JETIEXBUS_CHANNEL_COUNT],
                              uint8_t req, uint8_t packetId,
                              uint8_t out[CHANNEL_FRAME_LEN])
{
    uint16_t crc;

    memset(out, 0, CHANNEL_FRAME_LEN);
    out[0] = EXBUS_START_CHANNEL_FRAME;
    out[1] = req;
    out[2] = CHANNEL_FRAME_LEN;
    out[3] = packetId;
    out[4] = 0x31;
    out[5] = 0x22;
    for (uint8_t i = 0; i < JETIEXBUS_CHANNEL_COUNT; i++) {
        uint16_t wire = (uint16_t)((raw[i] << 3) | (uint8_t)(i & 7u));

        out[EXBUS_HEADER_LEN + i * 2u] = (uint8_t)(wire & 0xFFu);
        out[EXBUS_HEADER_LEN + i * 2u + 1u] = (uint8_t)(wire >> 8);
    }
    crc = jetiExBusCalcCRC16(out, CHANNEL_FRAME_LEN - EXBUS_CRC_LEN);
    out[CHANNEL_FRAME_LEN - 2] = (uint8_t)(crc & 0xFFu);
    out[CHANNEL_FRAME_LEN - 1] = (uint8_t)(crc >> 8);
}

static void selectJeti(uint8_t uart)
{
    portConfig_t cfg;

    memset(&cfg, 0, sizeof(cfg));
    cfg.serialRxProvider = PORT_PROVIDER_JETIEXBUS;
    cfg.serialRxUart = uart;
    cfg.ports[uart].function = PORT_FUNCTION_SERIAL_RX;
    cfg.ports[uart].functionMask = SERIAL_FUNCTION_RX_SERIAL;
    cfg.ports[uart].provider = PORT_PROVIDER_JETIEXBUS;
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());
}

static void assertRawChannels(const rxRuntimeConfig_t *runtime,
                              const uint16_t expected[JETIEXBUS_CHANNEL_COUNT])
{
    for (uint8_t i = 0; i < JETIEXBUS_CHANNEL_COUNT; i++) {
        TEST_ASSERT_EQUAL_UINT16(expected[i],
                                 runtime->rcReadRawFn(runtime, i));
    }
    TEST_ASSERT_EQUAL_UINT16(0u, runtime->rcReadRawFn(runtime, 16u));
    TEST_ASSERT_EQUAL_UINT16(0u, runtime->rcReadRawFn(runtime, 200u));
}

void setUp(void)
{
    fakeUartReset();
    mockSerialPlatformReset();
    serialInit();
    fakeClockSetMs(0);
    fakeClockSetUs(0);
    s_paramReceiverType = RX_TYPE_SERIAL;
    s_paramReceiver2Type = 0;
    s_paramProviderRx2 = PORT_PROVIDER_CRSF;
    memset(&s_rxInput, 0, sizeof(s_rxInput));
    for (uint8_t i = 0; i < RX_MAP_COUNT; i++) {
        s_rxInput.channelMap[i] = (uint8_t)(i + 1u);
    }
    for (uint8_t i = 0; i < RX_RANGE_CHANNEL_COUNT; i++) {
        s_rxInput.rxrangeMin[i] = 1000u;
        s_rxInput.rxrangeMax[i] = 2000u;
    }
}

void tearDown(void)
{
}

void test_port_id_without_active_instance_is_minus_one(void)
{
    uint8_t frame[EXBUS_MAX_REQUEST_FRAME_SIZE];
    uint32_t timeUs = 0u;

    rxServiceJeti();
    TEST_ASSERT_EQUAL_INT(-1, jetiExbusPortId());
    TEST_ASSERT_FALSE(jetiExbusTakeRequest(frame, &timeUs));
    jetiExbusMarkProcessed();
    jetiExbusResetRequest();
    TEST_ASSERT_EQUAL_INT(-1, jetiExbusPortId());
}

void test_crc_known_vectors(void)
{
    uint8_t empty[1] = { 0 };
    uint8_t one[] = { 0x01 };
    uint8_t four[] = { 0x01, 0x02, 0x03, 0x04 };
    uint8_t ext[] = { 0x9F, 0x1E, 0xA4 };
    uint8_t digits[] = { '1', '2', '3', '4', '5', '6', '7', '8', '9' };
    uint8_t frameCopy[CHANNEL_FRAME_LEN];

    TEST_ASSERT_EQUAL_HEX16(0x0000, jetiExBusCalcCRC16(empty, 0u));
    TEST_ASSERT_EQUAL_HEX8(0x00, calcCRC8(empty, 0u));
    TEST_ASSERT_EQUAL_HEX16(0x1189, jetiExBusCalcCRC16(one, 1u));
    TEST_ASSERT_EQUAL_HEX8(0x07, calcCRC8(one, 1u));
    TEST_ASSERT_EQUAL_HEX16(0xC54F, jetiExBusCalcCRC16(four, 4u));
    TEST_ASSERT_EQUAL_HEX8(0xE3, calcCRC8(four, 4u));
    TEST_ASSERT_EQUAL_HEX16(0x2F11, jetiExBusCalcCRC16(ext, 3u));
    TEST_ASSERT_EQUAL_HEX8(0x1A, calcCRC8(ext, 3u));
    TEST_ASSERT_EQUAL_HEX16(0x2189, jetiExBusCalcCRC16(digits, 9u));
    TEST_ASSERT_EQUAL_HEX8(0xF4, calcCRC8(digits, 9u));

    memcpy(frameCopy, FRAME_A, CHANNEL_FRAME_LEN);
    TEST_ASSERT_EQUAL_HEX16(0x47A1,
                            jetiExBusCalcCRC16(frameCopy,
                                               CHANNEL_FRAME_LEN - EXBUS_CRC_LEN));
    TEST_ASSERT_EQUAL_HEX16(0x0000,
                            jetiExBusCalcCRC16(frameCopy, CHANNEL_FRAME_LEN));
}

void test_open_config_125000_half_duplex_and_callbacks(void)
{
    uartFrameFormat_t frame;

    selectJeti(TEST_PORT);
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(TEST_PORT));
    TEST_ASSERT_EQUAL_UINT32(JETIEXBUS_BAUDRATE,
                             mockSerialPlatformBaud(TEST_PORT));
    TEST_ASSERT_FALSE(mockSerialPlatformRxInvert(TEST_PORT));
    TEST_ASSERT_EQUAL_INT(SERIAL_COMM_HALF_DUPLEX,
                          mockSerialPlatformCommMode(TEST_PORT));
    frame = mockSerialPlatformFrame(TEST_PORT);
    TEST_ASSERT_EQUAL_UINT8(HAL_UART_DATA_BITS_8, frame.dataBits);
    TEST_ASSERT_EQUAL_UINT8(HAL_UART_PARITY_NONE, frame.parity);
    TEST_ASSERT_EQUAL_UINT8(HAL_UART_STOP_BITS_1, frame.stopBits);
    TEST_ASSERT_EQUAL_UINT8(JETIEXBUS_CHANNEL_COUNT,
                            rxRuntimeConfig.channelCount);
    TEST_ASSERT_TRUE(rxRuntimeConfig.rcReadRawFn != NULL);
    TEST_ASSERT_TRUE(rxRuntimeConfig.rcFrameStatusFn != NULL);
    TEST_ASSERT_TRUE(rxRuntimeConfig.rcProcessFrameFn != NULL);
    TEST_ASSERT_NOT_NULL(rxRuntimeConfig.frameData);
    TEST_ASSERT_EQUAL_INT((int)TEST_PORT, jetiExbusPortId());
    for (uint8_t i = 0; i < JETIEXBUS_CHANNEL_COUNT; i++) {
        TEST_ASSERT_EQUAL_UINT16(0u,
                                 rxRuntimeConfig.rcReadRawFn(&rxRuntimeConfig,
                                                             i));
    }
    TEST_ASSERT_EQUAL_UINT16(0u, rxRuntimeConfig.rcReadRawFn(&rxRuntimeConfig,
                                                             16u));
    TEST_ASSERT_EQUAL_UINT16(0u, rxRuntimeConfig.rcReadRawFn(&rxRuntimeConfig,
                                                             200u));
}

void test_channel_frame_byte_exact_decode(void)
{
    uint8_t status;

    selectJeti(TEST_PORT);
    fakeClockSetUs(5000u);
    mockSerialPlatformQueueRx(TEST_PORT, FRAME_A, CHANNEL_FRAME_LEN);
    rxServiceJeti();

    status = rxRuntimeConfig.rcFrameStatusFn(&rxRuntimeConfig);
    TEST_ASSERT_EQUAL_UINT8(RX_FRAME_COMPLETE, status);
    TEST_ASSERT_EQUAL_UINT8(0u, (uint8_t)(status & RX_FRAME_FAILSAFE));
    assertRawChannels(&rxRuntimeConfig, RAW_A);
}

void test_channel_frame_decodes_in_500hz_batched_service(void)
{
    uint8_t status;

    selectJeti(TEST_PORT);
    fakeClockSetMs(0u);
    fakeClockSetUs(0u);
    rxServiceJeti();

    fakeClockSetMs(2u);
    fakeClockSetUs(2000u);
    mockSerialPlatformQueueRx(TEST_PORT, FRAME_A, 20);
    rxServiceJeti();
    status = rxRuntimeConfig.rcFrameStatusFn(&rxRuntimeConfig);
    TEST_ASSERT_EQUAL_UINT8(RX_FRAME_PENDING, status);

    fakeClockSetMs(4u);
    fakeClockSetUs(4000u);
    mockSerialPlatformQueueRx(TEST_PORT, FRAME_A + 20, 20);
    rxServiceJeti();
    rxProcess();

    TEST_ASSERT_TRUE(rxGetRuntimeState()->valid);
    TEST_ASSERT_EQUAL_UINT8(JETIEXBUS_CHANNEL_COUNT,
                            rxGetChannels()->count);
    TEST_ASSERT_EQUAL_UINT16(RAW_A[0], rxGetChannelValue(0u));
    TEST_ASSERT_EQUAL_UINT16(RAW_A[15], rxGetChannelValue(15u));
}

static void feedFrameWithGap(jetiExBusRxContext_t *ctx,
                             const uint8_t frame[CHANNEL_FRAME_LEN],
                             uint8_t split, uint32_t gapUs)
{
    for (uint8_t i = 0; i < split; i++) {
        jetiExbusParserInput(ctx, frame[i], false, 0u, 0u);
    }
    for (uint8_t i = split; i < CHANNEL_FRAME_LEN; i++) {
        bool gapBefore = i == split;

        jetiExbusParserInput(ctx, frame[i], gapBefore,
                             gapBefore ? gapUs : 0u, 1000u);
    }
}

void test_parser_gap_boundary_1000_does_not_reset_1001_resets(void)
{
    jetiExBusRxContext_t *ctx;
    uint8_t status;

    selectJeti(TEST_PORT);
    ctx = (jetiExBusRxContext_t *)rxRuntimeConfig.frameData;
    feedFrameWithGap(ctx, FRAME_A, 10u, EXBUS_MIN_FRAME_GAP_US);
    status = rxRuntimeConfig.rcFrameStatusFn(&rxRuntimeConfig);
    TEST_ASSERT_EQUAL_UINT8(RX_FRAME_COMPLETE, status);
    assertRawChannels(&rxRuntimeConfig, RAW_A);

    selectJeti(TEST_PORT);
    ctx = (jetiExBusRxContext_t *)rxRuntimeConfig.frameData;
    feedFrameWithGap(ctx, FRAME_A, 10u, EXBUS_MIN_FRAME_GAP_US + 1u);
    status = rxRuntimeConfig.rcFrameStatusFn(&rxRuntimeConfig);
    TEST_ASSERT_EQUAL_UINT8(RX_FRAME_PENDING, status);
    TEST_ASSERT_EQUAL_UINT16(0u, rxRuntimeConfig.rcReadRawFn(&rxRuntimeConfig,
                                                             0u));

    for (uint8_t i = 0; i < CHANNEL_FRAME_LEN; i++) {
        jetiExbusParserInput(ctx, FRAME_A[i], false, 0u, 2000u);
    }
    status = rxRuntimeConfig.rcFrameStatusFn(&rxRuntimeConfig);
    TEST_ASSERT_EQUAL_UINT8(RX_FRAME_COMPLETE, status);
    assertRawChannels(&rxRuntimeConfig, RAW_A);
}

void test_request_frame_capture_timestamp_and_state_transitions(void)
{
    uint8_t frame[EXBUS_MAX_REQUEST_FRAME_SIZE];
    uint8_t frame2[EXBUS_MAX_REQUEST_FRAME_SIZE];
    uint32_t timeUs = 0u;
    uint32_t timeUs2 = 0u;

    selectJeti(TEST_PORT);
    mockSerialPlatformQueueRx(TEST_PORT, REQ_42, 5);
    fakeClockSetUs(1000u);
    rxServiceJeti();
    TEST_ASSERT_FALSE(jetiExbusTakeRequest(frame, &timeUs));

    mockSerialPlatformQueueRx(TEST_PORT, REQ_42 + 5, 3);
    fakeClockSetUs(4321u);
    rxServiceJeti();
    TEST_ASSERT_TRUE(jetiExbusTakeRequest(frame, &timeUs));
    TEST_ASSERT_EQUAL_UINT32(4321u, timeUs);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(REQ_42, frame, 8u);
    TEST_ASSERT_EQUAL_UINT8(0u, frame[8]);

    TEST_ASSERT_TRUE(jetiExbusTakeRequest(frame2, &timeUs2));
    TEST_ASSERT_EQUAL_UINT32(4321u, timeUs2);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(REQ_42, frame2, 8u);

    TEST_ASSERT_FALSE(jetiExbusTakeRequest(NULL, &timeUs));
    TEST_ASSERT_FALSE(jetiExbusTakeRequest(frame, NULL));

    jetiExbusMarkProcessed();
    TEST_ASSERT_FALSE(jetiExbusTakeRequest(frame, &timeUs));

    mockSerialPlatformQueueRx(TEST_PORT, REQ_77, 8);
    fakeClockSetUs(6000u);
    rxServiceJeti();
    TEST_ASSERT_TRUE(jetiExbusTakeRequest(frame, &timeUs));
    TEST_ASSERT_EQUAL_UINT32(6000u, timeUs);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(REQ_77, frame, 8u);

    jetiExbusResetRequest();
    TEST_ASSERT_FALSE(jetiExbusTakeRequest(frame, &timeUs));
}

void test_request_frame_accepts_nine_byte_length(void)
{
    uint8_t frame[EXBUS_MAX_REQUEST_FRAME_SIZE];
    uint32_t timeUs = 0u;

    selectJeti(TEST_PORT);
    mockSerialPlatformQueueRx(TEST_PORT, REQ_9, 9);
    fakeClockSetUs(7777u);
    rxServiceJeti();
    TEST_ASSERT_TRUE(jetiExbusTakeRequest(frame, &timeUs));
    TEST_ASSERT_EQUAL_UINT32(7777u, timeUs);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(REQ_9, frame, 9u);
}

void test_request_length_check_resets_and_preserves_frame_max_size_quirk(void)
{
    uint8_t badLength[] = { 0x3d, 0x01, 0x0a, 0x00, 0x3a, 0x00 };
    uint8_t stream[sizeof(badLength) + sizeof(REQ_42)];
    uint8_t frame[EXBUS_MAX_REQUEST_FRAME_SIZE];
    uint32_t timeUs = 0u;

    selectJeti(TEST_PORT);
    memcpy(stream, badLength, sizeof(badLength));
    memcpy(stream + sizeof(badLength), REQ_42, sizeof(REQ_42));
    mockSerialPlatformQueueRx(TEST_PORT, stream, (int)sizeof(stream));
    fakeClockSetUs(1000u);
    rxServiceJeti();
    TEST_ASSERT_TRUE(jetiExbusTakeRequest(frame, &timeUs));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(REQ_42, frame, 8u);

    selectJeti(TEST_PORT);
    {
        uint8_t zeroLen[] = { 0x3d, 0x01, 0x00, 0x00, 0x3a, 0x00 };
        uint8_t filler[4] = { 0x55, 0x55, 0x55, 0x55 };
        uint8_t quirkStream[sizeof(zeroLen) + sizeof(filler) + sizeof(REQ_42)];

        memcpy(quirkStream, zeroLen, sizeof(zeroLen));
        memcpy(quirkStream + sizeof(zeroLen), filler, sizeof(filler));
        memcpy(quirkStream + sizeof(zeroLen) + sizeof(filler), REQ_42,
               sizeof(REQ_42));
        mockSerialPlatformQueueRx(TEST_PORT, quirkStream,
                                  (int)sizeof(quirkStream));
        fakeClockSetUs(2000u);
        rxServiceJeti();
        TEST_ASSERT_FALSE(jetiExbusTakeRequest(frame, &timeUs));
    }
}

void test_noise_bad_crc_length_overflow_and_resync(void)
{
    uint8_t status;
    uint8_t noise[] = { 0x00, 0xff, 0x3b, 0xaa, 0x11 };
    uint8_t bad[CHANNEL_FRAME_LEN];
    uint8_t badLengthHeader[] = { 0x3e, 0x01, 0x29, 0x00, 0x31, 0x00 };
    uint8_t frameB[CHANNEL_FRAME_LEN];
    uint8_t stream[sizeof(badLengthHeader) + CHANNEL_FRAME_LEN];
    uint8_t frame[EXBUS_MAX_REQUEST_FRAME_SIZE];
    uint32_t timeUs = 0u;

    selectJeti(TEST_PORT);
    fakeClockSetUs(1000u);
    mockSerialPlatformQueueRx(TEST_PORT, noise, (int)sizeof(noise));
    rxServiceJeti();
    status = rxRuntimeConfig.rcFrameStatusFn(&rxRuntimeConfig);
    TEST_ASSERT_EQUAL_UINT8(RX_FRAME_PENDING, status);
    TEST_ASSERT_EQUAL_UINT16(0u, rxRuntimeConfig.rcReadRawFn(&rxRuntimeConfig,
                                                             0u));

    mockSerialPlatformQueueRx(TEST_PORT, FRAME_A, CHANNEL_FRAME_LEN);
    rxServiceJeti();
    status = rxRuntimeConfig.rcFrameStatusFn(&rxRuntimeConfig);
    TEST_ASSERT_EQUAL_UINT8(RX_FRAME_COMPLETE, status);
    assertRawChannels(&rxRuntimeConfig, RAW_A);

    buildChannelFrame(RAW_B, 0x03, 0x05, frameB);
    memcpy(bad, frameB, CHANNEL_FRAME_LEN);
    bad[CHANNEL_FRAME_LEN - 1] ^= 0xff;
    fakeClockSetUs(3000u);
    mockSerialPlatformQueueRx(TEST_PORT, bad, CHANNEL_FRAME_LEN);
    rxServiceJeti();
    status = rxRuntimeConfig.rcFrameStatusFn(&rxRuntimeConfig);
    TEST_ASSERT_EQUAL_UINT8(RX_FRAME_PENDING, status);
    assertRawChannels(&rxRuntimeConfig, RAW_A);

    memcpy(stream, badLengthHeader, sizeof(badLengthHeader));
    memcpy(stream + sizeof(badLengthHeader), frameB, CHANNEL_FRAME_LEN);
    fakeClockSetUs(5000u);
    mockSerialPlatformQueueRx(TEST_PORT, stream, (int)sizeof(stream));
    rxServiceJeti();
    status = rxRuntimeConfig.rcFrameStatusFn(&rxRuntimeConfig);
    TEST_ASSERT_EQUAL_UINT8(RX_FRAME_COMPLETE, status);
    assertRawChannels(&rxRuntimeConfig, RAW_B);

    fakeClockSetUs(7000u);
    mockSerialPlatformQueueRx(TEST_PORT, REQ_42, 8);
    rxServiceJeti();
    TEST_ASSERT_TRUE(jetiExbusTakeRequest(frame, &timeUs));

    {
        uint8_t overrunHeader[] = { 0x3e, 0x01, 0x00, 0x00, 0x31, 0x00 };
        uint8_t filler[34];
        uint8_t extra = 0x55;

        memset(filler, 0x55, sizeof(filler));
        fakeClockSetUs(9000u);
        mockSerialPlatformQueueRx(TEST_PORT, overrunHeader,
                                  (int)sizeof(overrunHeader));
        rxServiceJeti();
        fakeClockSetUs(11000u);
        mockSerialPlatformQueueRx(TEST_PORT, filler, (int)sizeof(filler));
        rxServiceJeti();
        TEST_ASSERT_TRUE(jetiExbusTakeRequest(frame, &timeUs));
        fakeClockSetUs(13000u);
        mockSerialPlatformQueueRx(TEST_PORT, &extra, 1);
        rxServiceJeti();
        TEST_ASSERT_FALSE(jetiExbusTakeRequest(frame, &timeUs));
    }

    fakeClockSetUs(15000u);
    mockSerialPlatformQueueRx(TEST_PORT, REQ_77, 8);
    rxServiceJeti();
    TEST_ASSERT_TRUE(jetiExbusTakeRequest(frame, &timeUs));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(REQ_77, frame, 8u);
}

void test_truncated_and_zero_length_fields_do_not_complete_or_overflow(void)
{
    uint8_t zeroLen[] = { 0x3d, 0x01, 0x00, 0x00, 0x3a, 0x00 };
    uint8_t bytes[40];
    uint8_t frame[EXBUS_MAX_REQUEST_FRAME_SIZE];
    uint32_t timeUs = 0u;

    selectJeti(TEST_PORT);
    fakeClockSetUs(1000u);
    mockSerialPlatformQueueRx(TEST_PORT, REQ_42, 5);
    rxServiceJeti();
    TEST_ASSERT_FALSE(jetiExbusTakeRequest(frame, &timeUs));

    selectJeti(TEST_PORT);
    memset(bytes, 0x66, sizeof(bytes));
    fakeClockSetUs(2000u);
    mockSerialPlatformQueueRx(TEST_PORT, zeroLen, (int)sizeof(zeroLen));
    rxServiceJeti();
    TEST_ASSERT_FALSE(jetiExbusTakeRequest(frame, &timeUs));

    fakeClockSetUs(4000u);
    mockSerialPlatformQueueRx(TEST_PORT, bytes, (int)sizeof(bytes));
    rxServiceJeti();
    TEST_ASSERT_EQUAL_UINT8(RX_FRAME_PENDING,
                            rxRuntimeConfig.rcFrameStatusFn(&rxRuntimeConfig));
    TEST_ASSERT_FALSE(jetiExbusTakeRequest(frame, &timeUs));

    fakeClockSetUs(6000u);
    mockSerialPlatformQueueRx(TEST_PORT, REQ_42, 8);
    rxServiceJeti();
    TEST_ASSERT_TRUE(jetiExbusTakeRequest(frame, &timeUs));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(REQ_42, frame, 8u);
}

void test_service_idle_gap_heuristic_and_short_gap_deviation(void)
{
    uint8_t status;

    selectJeti(TEST_PORT);
    fakeClockSetUs(0u);
    mockSerialPlatformQueueRx(TEST_PORT, FRAME_A, 20);
    rxServiceJeti();
    fakeClockSetUs(500u);
    rxServiceJeti();
    fakeClockSetUs(1000u);
    mockSerialPlatformQueueRx(TEST_PORT, FRAME_A + 20, 20);
    rxServiceJeti();
    status = rxRuntimeConfig.rcFrameStatusFn(&rxRuntimeConfig);
    TEST_ASSERT_EQUAL_UINT8(RX_FRAME_COMPLETE, status);

    selectJeti(TEST_PORT);
    fakeClockSetUs(0u);
    mockSerialPlatformQueueRx(TEST_PORT, FRAME_A, 20);
    rxServiceJeti();
    fakeClockSetUs(500u);
    rxServiceJeti();
    fakeClockSetUs(1001u);
    mockSerialPlatformQueueRx(TEST_PORT, FRAME_A + 20, 20);
    rxServiceJeti();
    status = rxRuntimeConfig.rcFrameStatusFn(&rxRuntimeConfig);
    TEST_ASSERT_EQUAL_UINT8(RX_FRAME_PENDING, status);

    selectJeti(TEST_PORT);
    fakeClockSetUs(1000u);
    mockSerialPlatformQueueRx(TEST_PORT, FRAME_A, 20);
    rxServiceJeti();
    fakeClockSetUs(5000u);
    mockSerialPlatformQueueRx(TEST_PORT, FRAME_A + 20, 20);
    rxServiceJeti();
    status = rxRuntimeConfig.rcFrameStatusFn(&rxRuntimeConfig);
    TEST_ASSERT_EQUAL_UINT8(RX_FRAME_COMPLETE, status);
}

void test_echo_noise_bytes_are_parsed_and_not_dropped_by_tx_length(void)
{
    uint8_t txBlob[64];
    uint8_t stream[8 + CHANNEL_FRAME_LEN];
    uint8_t prefix[] = { 0x3b, 0x01, 0x08, 0x00, 0x3a, 0x9f, 0x1e, 0xa4 };
    uint8_t status;
    uint8_t frame[EXBUS_MAX_REQUEST_FRAME_SIZE];
    uint32_t timeUs = 0u;

    selectJeti(TEST_PORT);
    memset(txBlob, 0xa5, sizeof(txBlob));
    TEST_ASSERT_EQUAL_INT((int)sizeof(txBlob),
                          serialWrite(TEST_PORT, txBlob,
                                      (int)sizeof(txBlob)));
    TEST_ASSERT_EQUAL_INT((int)sizeof(txBlob),
                          mockSerialPlatformTxPending(TEST_PORT));

    memcpy(stream, prefix, sizeof(prefix));
    memcpy(stream + sizeof(prefix), FRAME_A, CHANNEL_FRAME_LEN);
    fakeClockSetUs(2000u);
    mockSerialPlatformQueueRx(TEST_PORT, stream, (int)sizeof(stream));
    rxServiceJeti();
    status = rxRuntimeConfig.rcFrameStatusFn(&rxRuntimeConfig);
    TEST_ASSERT_EQUAL_UINT8(RX_FRAME_COMPLETE, status);
    assertRawChannels(&rxRuntimeConfig, RAW_A);
    TEST_ASSERT_EQUAL_INT((int)sizeof(txBlob),
                          mockSerialPlatformTxPending(TEST_PORT));

    fakeClockSetUs(4000u);
    mockSerialPlatformQueueRx(TEST_PORT, REQ_42, 8);
    rxServiceJeti();
    TEST_ASSERT_TRUE(jetiExbusTakeRequest(frame, &timeUs));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(REQ_42, frame, 8u);
}

void test_per_instance_contexts_do_not_cross_talk(void)
{
    rxConfig_t cfg0;
    rxConfig_t cfg1;
    rxRuntimeConfig_t rt0;
    rxRuntimeConfig_t rt1;
    jetiExBusRxContext_t *ctx0;
    jetiExBusRxContext_t *ctx1;
    uint8_t frameB[CHANNEL_FRAME_LEN];
    uint8_t frame[EXBUS_MAX_REQUEST_FRAME_SIZE];
    uint32_t timeUs = 0u;

    memset(&cfg0, 0, sizeof(cfg0));
    memset(&cfg1, 0, sizeof(cfg1));
    cfg0.provider = RX_PROVIDER_JETIEXBUS;
    cfg0.uartPort = 0u;
    cfg0.baud = JETIEXBUS_BAUDRATE;
    cfg1.provider = RX_PROVIDER_JETIEXBUS;
    cfg1.uartPort = 1u;
    cfg1.baud = JETIEXBUS_BAUDRATE;
    memset(&rt0, 0, sizeof(rt0));
    memset(&rt1, 0, sizeof(rt1));
    rt0.instanceIndex = 0u;
    rt1.instanceIndex = 1u;

    TEST_ASSERT_TRUE(jetiExbusRxInit(&cfg0, &rt0));
    TEST_ASSERT_TRUE(jetiExbusRxInit(&cfg1, &rt1));
    ctx0 = (jetiExBusRxContext_t *)rt0.frameData;
    ctx1 = (jetiExBusRxContext_t *)rt1.frameData;
    TEST_ASSERT_NOT_NULL(ctx0);
    TEST_ASSERT_NOT_NULL(ctx1);
    TEST_ASSERT_TRUE(ctx0 != ctx1);
    TEST_ASSERT_EQUAL_INT(0, jetiExbusPortId());

    buildChannelFrame(RAW_B, 0x01, 0x01, frameB);
    for (uint8_t i = 0; i < CHANNEL_FRAME_LEN; i++) {
        jetiExbusParserInput(ctx0, FRAME_A[i], false, 0u, 0u);
        jetiExbusParserInput(ctx1, frameB[i], false, 0u, 0u);
    }
    TEST_ASSERT_EQUAL_UINT8(RX_FRAME_COMPLETE,
                            rt0.rcFrameStatusFn(&rt0));
    TEST_ASSERT_EQUAL_UINT8(RX_FRAME_COMPLETE,
                            rt1.rcFrameStatusFn(&rt1));
    for (uint8_t i = 0; i < JETIEXBUS_CHANNEL_COUNT; i++) {
        TEST_ASSERT_EQUAL_UINT16(RAW_A[i], rt0.rcReadRawFn(&rt0, i));
        TEST_ASSERT_EQUAL_UINT16(RAW_B[i], rt1.rcReadRawFn(&rt1, i));
    }

    for (uint8_t i = 0; i < sizeof(REQ_42); i++) {
        jetiExbusParserInput(ctx1, REQ_42[i], false, 0u, 5000u);
    }
    TEST_ASSERT_FALSE(jetiExbusTakeRequest(frame, &timeUs));

    for (uint8_t i = 0; i < sizeof(REQ_77); i++) {
        jetiExbusParserInput(ctx0, REQ_77[i], false, 0u, 6000u);
    }
    TEST_ASSERT_TRUE(jetiExbusTakeRequest(frame, &timeUs));
    TEST_ASSERT_EQUAL_UINT32(6000u, timeUs);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(REQ_77, frame, 8u);
}

void test_serial_rx_init_dispatches_and_rejects_invalid_args(void)
{
    rxConfig_t cfg;
    rxRuntimeConfig_t rt;

    memset(&cfg, 0, sizeof(cfg));
    cfg.provider = RX_PROVIDER_JETIEXBUS;
    cfg.uartPort = 2u;
    cfg.baud = JETIEXBUS_BAUDRATE;
    cfg.invertRx = false;
    memset(&rt, 0, sizeof(rt));
    rt.instanceIndex = 0u;

    TEST_ASSERT_FALSE(jetiExbusRxInit(NULL, &rt));
    TEST_ASSERT_FALSE(jetiExbusRxInit(&cfg, NULL));
    rt.instanceIndex = RX_INSTANCE_MAX;
    TEST_ASSERT_FALSE(jetiExbusRxInit(&cfg, &rt));
    TEST_ASSERT_NULL(rt.frameData);
    TEST_ASSERT_TRUE(rt.rcReadRawFn == NULL);
    TEST_ASSERT_TRUE(rt.rcFrameStatusFn == NULL);
    TEST_ASSERT_TRUE(rt.rcProcessFrameFn == NULL);
    TEST_ASSERT_EQUAL_UINT8(0u, rt.channelCount);

    memset(&rt, 0, sizeof(rt));
    rt.instanceIndex = 0u;
    TEST_ASSERT_TRUE(serialRxInit(&cfg, &rt));
    TEST_ASSERT_EQUAL_UINT8(JETIEXBUS_CHANNEL_COUNT, rt.channelCount);
    TEST_ASSERT_TRUE(rt.rcReadRawFn != NULL);
    TEST_ASSERT_TRUE(rt.rcFrameStatusFn != NULL);
    TEST_ASSERT_TRUE(rt.rcProcessFrameFn != NULL);
    TEST_ASSERT_NOT_NULL(rt.frameData);
    TEST_ASSERT_EQUAL_INT(2, jetiExbusPortId());
}

void test_rx_service_skips_non_jeti_instances(void)
{
    portConfig_t cfg;
    uint8_t bytes[] = { 0x01, 0x02, 0x03, 0x04 };

    memset(&cfg, 0, sizeof(cfg));
    cfg.serialRxProvider = PORT_PROVIDER_CRSF;
    cfg.serialRxUart = TEST_PORT;
    cfg.ports[TEST_PORT].function = PORT_FUNCTION_SERIAL_RX;
    cfg.ports[TEST_PORT].functionMask = SERIAL_FUNCTION_RX_SERIAL;
    cfg.ports[TEST_PORT].provider = PORT_PROVIDER_CRSF;
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());

    mockSerialPlatformQueueRx(TEST_PORT, bytes, (int)sizeof(bytes));
    TEST_ASSERT_EQUAL_UINT32(4u, serialRxPending(TEST_PORT));
    rxServiceJeti();
    TEST_ASSERT_EQUAL_UINT32(4u, serialRxPending(TEST_PORT));
}

void test_rx_process_skips_jeti_parser_and_service_consumes_bytes(void)
{
    selectJeti(TEST_PORT);
    fakeClockSetMs(1u);
    fakeClockSetUs(5000u);
    mockSerialPlatformQueueRx(TEST_PORT, FRAME_A, CHANNEL_FRAME_LEN);

    rxProcess();
    TEST_ASSERT_EQUAL_UINT32(CHANNEL_FRAME_LEN, serialRxPending(TEST_PORT));
    TEST_ASSERT_FALSE(rxGetRuntimeState()->valid);

    rxServiceJeti();
    TEST_ASSERT_EQUAL_UINT32(0u, serialRxPending(TEST_PORT));
    TEST_ASSERT_FALSE(rxGetRuntimeState()->valid);

    fakeClockSetMs(2u);
    fakeClockSetUs(6000u);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetRuntimeState()->valid);
    TEST_ASSERT_EQUAL_UINT8(JETIEXBUS_CHANNEL_COUNT, rxGetChannels()->count);
    TEST_ASSERT_EQUAL_UINT16(RAW_A[0], rxGetChannelValue(0u));
    TEST_ASSERT_EQUAL_UINT16(RAW_A[15], rxGetChannelValue(15u));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_port_id_without_active_instance_is_minus_one);
    RUN_TEST(test_crc_known_vectors);
    RUN_TEST(test_open_config_125000_half_duplex_and_callbacks);
    RUN_TEST(test_channel_frame_byte_exact_decode);
    RUN_TEST(test_channel_frame_decodes_in_500hz_batched_service);
    RUN_TEST(test_parser_gap_boundary_1000_does_not_reset_1001_resets);
    RUN_TEST(test_request_frame_capture_timestamp_and_state_transitions);
    RUN_TEST(test_request_frame_accepts_nine_byte_length);
    RUN_TEST(test_request_length_check_resets_and_preserves_frame_max_size_quirk);
    RUN_TEST(test_noise_bad_crc_length_overflow_and_resync);
    RUN_TEST(test_truncated_and_zero_length_fields_do_not_complete_or_overflow);
    RUN_TEST(test_service_idle_gap_heuristic_and_short_gap_deviation);
    RUN_TEST(test_echo_noise_bytes_are_parsed_and_not_dropped_by_tx_length);
    RUN_TEST(test_per_instance_contexts_do_not_cross_talk);
    RUN_TEST(test_serial_rx_init_dispatches_and_rejects_invalid_args);
    RUN_TEST(test_rx_service_skips_non_jeti_instances);
    RUN_TEST(test_rx_process_skips_jeti_parser_and_service_consumes_bytes);
    return UNITY_END();
}
