/*
 * iBUS receiver provider tests.
 *
 * Frames are assembled byte-by-byte from the IA6B wire format (0x20 0x40,
 * 14 little-endian channels, channels 15/16 in high nibbles, 16-bit
 * checksum) so the test owns the encoding instead of reusing the decoder.
 */

#include "unity.h"

#include "config/pg.h"
#include "config/port_config.h"
#include "fake_uart.h"
#include "mock_serial_platform.h"
#include "protocol/ibus/ibus_protocol.h"
#include "protocol/ibus/ibus_slave.h"
#include "rx/rx.h"
#include "uart/serial_port.h"

#include <stdint.h>
#include <string.h>

#define TEST_PORT 0
#define IBUS_FRAME_LEN 32

static int32_t s_paramReceiver2Type;
static int32_t s_paramProviderRx2 = PORT_PROVIDER_IBUS;
static int s_ibusTelemetryCalls;
static rxInputConfig_t s_rxInput;

/*
 * iBUS wire frames are A,E,T,R.  The test configures the matching AETR map so
 * the published channels are canonical A,E,R,T.
 */
const rxInputConfig_t *rxInputConfigGet(void)
{
    return &s_rxInput;
}

/* The RX owner test does not link the bridge; record the weak owner call. */
void ibusTelemetryProcess(void)
{
    s_ibusTelemetryCalls++;
}

bool paramGet(const char *name, int32_t *value)
{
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

static uint16_t checksum(const uint8_t *data, int length)
{
    uint16_t value = 0xFFFFu;

    for (int i = 0; i < length; i++) {
        value = (uint16_t)(value - data[i]);
    }
    return value;
}

static int buildFrame(const uint16_t raw[16], uint8_t *out)
{
    memset(out, 0, IBUS_FRAME_LEN);
    out[0] = IBUS_FRAME_LEN;
    out[1] = 0x40;
    for (int i = 0; i < 14; i++) {
        out[2 + 2 * i] = (uint8_t)(raw[i] & 0xFFu);
        out[3 + 2 * i] = (uint8_t)((raw[i] >> 8) & 0x0Fu);
    }
    out[3] |= (uint8_t)(((raw[14] >> 0) & 0x0Fu) << 4);
    out[5] |= (uint8_t)(((raw[14] >> 4) & 0x0Fu) << 4);
    out[7] |= (uint8_t)(((raw[14] >> 8) & 0x0Fu) << 4);
    out[9] |= (uint8_t)(((raw[15] >> 0) & 0x0Fu) << 4);
    out[11] |= (uint8_t)(((raw[15] >> 4) & 0x0Fu) << 4);
    out[13] |= (uint8_t)(((raw[15] >> 8) & 0x0Fu) << 4);

    uint16_t chk = checksum(out, IBUS_FRAME_LEN - 2);
    out[IBUS_FRAME_LEN - 2] = (uint8_t)(chk & 0xFFu);
    out[IBUS_FRAME_LEN - 1] = (uint8_t)(chk >> 8);
    return IBUS_FRAME_LEN;
}

static int buildRequest(uint8_t commandAndAddress, uint8_t *out)
{
    out[0] = 4u;
    out[1] = commandAndAddress;
    uint16_t chk = checksum(out, 2);
    out[2] = (uint8_t)(chk & 0xFFu);
    out[3] = (uint8_t)(chk >> 8);
    return 4;
}

/*
 * Drive one telemetry request through the RX path and collect the response.
 * The hardware model is a half-duplex UART that does not loop its own TX back
 * into RX, so the response is not injected into the RX queue: every queued
 * byte is real bus traffic that the parser must see.
 */
static int sendRequest(uint8_t commandAndAddress, uint8_t *tx, int maxLen)
{
    uint8_t req[4];

    (void)buildRequest(commandAndAddress, req);
    mockSerialPlatformQueueRx(TEST_PORT, req, (int)sizeof(req));
    rxProcess();
    return mockSerialPlatformTakeTx(TEST_PORT, tx, maxLen);
}

static void assertFrameChecksum(const uint8_t *frame, int len)
{
    uint16_t expected = checksum(frame, len - 2);
    uint16_t received = (uint16_t)(frame[len - 2] | (frame[len - 1] << 8));

    TEST_ASSERT_EQUAL_HEX16(expected, received);
}

static void selectIbus(void)
{
    portConfig_t cfg;

    memset(&cfg, 0, sizeof(cfg));
    cfg.serialRxProvider = PORT_PROVIDER_IBUS;
    cfg.serialRxUart = TEST_PORT;
    cfg.ports[TEST_PORT].function = PORT_FUNCTION_SERIAL_RX;
    cfg.ports[TEST_PORT].functionMask =
        SERIAL_FUNCTION_RX_SERIAL | SERIAL_FUNCTION_TELEMETRY_IBUS;
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());
}

static void selectDualIbus(void)
{
    portConfig_t cfg;

    memset(&cfg, 0, sizeof(cfg));
    cfg.serialRxProvider = PORT_PROVIDER_IBUS;
    cfg.serialRxUart = 0u;
    for (uint8_t port = 0u; port < 2u; port++) {
        cfg.ports[port].function = PORT_FUNCTION_SERIAL_RX;
        cfg.ports[port].functionMask =
            SERIAL_FUNCTION_RX_SERIAL | SERIAL_FUNCTION_TELEMETRY_IBUS;
        cfg.ports[port].provider = PORT_PROVIDER_IBUS;
        cfg.ports[port].invertSupported = true;
    }
    s_paramReceiver2Type = 1;
    s_paramProviderRx2 = PORT_PROVIDER_IBUS;
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());
}

void setUp(void)
{
    fakeUartReset();
    mockSerialPlatformReset();
    serialInit();
    fakeClockSetMs(0);
    s_paramReceiver2Type = 0;
    s_paramProviderRx2 = PORT_PROVIDER_IBUS;
    memset(&s_rxInput, 0, sizeof(s_rxInput));
    for (uint8_t i = 0; i < RX_MAP_COUNT; i++) {
        s_rxInput.channelMap[i] = (uint8_t)(i + 1u);
    }
    for (uint8_t i = 0; i < RX_RANGE_CHANNEL_COUNT; i++) {
        s_rxInput.rxrangeMin[i] = 1000u;
        s_rxInput.rxrangeMax[i] = 2000u;
    }
    s_rxInput.channelMap[2] = 4; /* yaw <- wire slot 4 */
    s_rxInput.channelMap[3] = 3; /* throttle <- wire slot 3 */
    TEST_ASSERT_TRUE(ibusSlaveInit());
    selectIbus();
}

void tearDown(void)
{
}

void test_frame_passes_microseconds_through(void)
{
    uint16_t raw[16];
    uint8_t frame[IBUS_FRAME_LEN];

    for (int i = 0; i < 16; i++) {
        raw[i] = 1000u;
    }
    raw[0] = 1000u;
    raw[1] = 1100u;
    raw[2] = 2000u;
    raw[3] = 1900u;
    raw[14] = 1057u;
    raw[15] = 1100u;

    fakeClockSetMs(500);
    (void)buildFrame(raw, frame);
    mockSerialPlatformQueueRx(TEST_PORT, frame, IBUS_FRAME_LEN);
    rxProcess();

    const rcChannels_t *channels = rxGetChannels();

    TEST_ASSERT_TRUE(channels->valid);
    TEST_ASSERT_EQUAL_UINT8(16, channels->count);
    TEST_ASSERT_EQUAL_UINT32(500, channels->lastUpdateMs);
    TEST_ASSERT_EQUAL_UINT16(1000, channels->channel[0].data);
    TEST_ASSERT_EQUAL_UINT16(1100, channels->channel[1].data);
    TEST_ASSERT_EQUAL_UINT16(1900, channels->channel[2].data); /* yaw wire slot 4 */
    TEST_ASSERT_EQUAL_UINT16(2000, channels->channel[3].data); /* throttle wire slot 3 */
    TEST_ASSERT_EQUAL_UINT16(1057, channels->channel[14].data);
    TEST_ASSERT_EQUAL_UINT16(1100, channels->channel[15].data);
    TEST_ASSERT_EQUAL_UINT16(1000, rxGetChannelValue(0u));
    TEST_ASSERT_EQUAL_UINT16(1900, rxGetChannelValue(RC_CHANNEL_YAW));
    TEST_ASSERT_EQUAL_UINT16(2000, rxGetChannelValue(RC_CHANNEL_THROTTLE));
}

/*
 * The iBUS wire value is microseconds and must reach the generic validity
 * layer unclamped: 0 us and 2200 us are receiver-failsafe values, not valid
 * 1000/2000 us pulses.  They hold the last good value, invalidate the flight
 * channels after 300 ms, and recover on the next in-range frame.
 */
void test_out_of_range_flight_pulse_is_held_then_expires_and_recovers(void)
{
    uint16_t raw[16];
    uint8_t frame[IBUS_FRAME_LEN];
    const rcChannels_t *channels;

    for (int i = 0; i < 16; i++) {
        raw[i] = 1500u;
    }
    raw[0] = 1000u;
    raw[1] = 1500u;

    fakeClockSetMs(0);
    (void)buildFrame(raw, frame);
    mockSerialPlatformQueueRx(TEST_PORT, frame, IBUS_FRAME_LEN);
    rxProcess();
    channels = rxGetChannels();
    TEST_ASSERT_TRUE(channels->valid);
    TEST_ASSERT_EQUAL_UINT16(1000, channels->channel[0].data);
    TEST_ASSERT_EQUAL_UINT16(1500, channels->channel[1].data);

    raw[0] = 2200u;
    raw[1] = 0u;
    fakeClockSetMs(100);
    (void)buildFrame(raw, frame);
    mockSerialPlatformQueueRx(TEST_PORT, frame, IBUS_FRAME_LEN);
    rxProcess();
    channels = rxGetChannels();
    TEST_ASSERT_TRUE(channels->valid);
    TEST_ASSERT_EQUAL_UINT16(1000, channels->channel[0].data);
    TEST_ASSERT_EQUAL_UINT16(1500, channels->channel[1].data);

    fakeClockSetMs(250);
    (void)buildFrame(raw, frame);
    mockSerialPlatformQueueRx(TEST_PORT, frame, IBUS_FRAME_LEN);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);

    fakeClockSetMs(301);
    (void)buildFrame(raw, frame);
    mockSerialPlatformQueueRx(TEST_PORT, frame, IBUS_FRAME_LEN);
    rxProcess();
    TEST_ASSERT_FALSE(rxGetChannels()->valid);
    TEST_ASSERT_FALSE(rxGetRuntimeState()->valid);

    raw[0] = 1000u;
    raw[1] = 1500u;
    fakeClockSetMs(302);
    (void)buildFrame(raw, frame);
    mockSerialPlatformQueueRx(TEST_PORT, frame, IBUS_FRAME_LEN);
    rxProcess();
    channels = rxGetChannels();
    TEST_ASSERT_TRUE(channels->valid);
    TEST_ASSERT_EQUAL_UINT16(1000, channels->channel[0].data);
    TEST_ASSERT_EQUAL_UINT16(1500, channels->channel[1].data);
}

void test_fragmented_frame_is_reassembled(void)
{
    uint16_t raw[16];
    uint8_t frame[IBUS_FRAME_LEN];

    for (int i = 0; i < 16; i++) {
        raw[i] = 1234u;
    }
    (void)buildFrame(raw, frame);
    for (int i = 0; i < IBUS_FRAME_LEN; i++) {
        mockSerialPlatformQueueRx(TEST_PORT, &frame[i], 1);
        rxProcess();
    }

    TEST_ASSERT_TRUE(rxGetRuntimeState()->valid);
    TEST_ASSERT_EQUAL_UINT16(1234, rxGetChannelValue(0u));
}

void test_checksum_error_keeps_previous_frame(void)
{
    uint16_t raw[16];
    uint8_t frame[IBUS_FRAME_LEN];
    uint8_t broken[IBUS_FRAME_LEN];

    for (int i = 0; i < 16; i++) {
        raw[i] = 1400u;
    }
    fakeClockSetMs(100);
    (void)buildFrame(raw, frame);
    mockSerialPlatformQueueRx(TEST_PORT, frame, IBUS_FRAME_LEN);
    rxProcess();

    (void)buildFrame(raw, broken);
    broken[2] ^= 0x01u;
    fakeClockSetMs(200);
    mockSerialPlatformQueueRx(TEST_PORT, broken, IBUS_FRAME_LEN);
    rxProcess();

    TEST_ASSERT_TRUE(rxGetRuntimeState()->valid);
    TEST_ASSERT_EQUAL_UINT32(100, rxGetRuntimeState()->lastUpdateMs);
    TEST_ASSERT_EQUAL_UINT16(1400, rxGetChannelValue(0u));
}

void test_initial_state_is_invalid_with_sixteen_channels(void)
{
    TEST_ASSERT_FALSE(rxGetRuntimeState()->valid);
    TEST_ASSERT_EQUAL_UINT8(16, rxGetRuntimeState()->channelCount);
    /* Before the first frame iNav publishes the centred default, not 0. */
    TEST_ASSERT_EQUAL_UINT16(1500, rxGetChannelValue(0u));
}

/*
 * No-echo hardware model: the response leaves through TX but never appears on
 * RX.  The servo frame that follows the request must still be parsed; no
 * received byte may be dropped because the slave transmitted a response.
 */
void test_telemetry_response_then_servo_frame_parses_without_echo(void)
{
    uint16_t raw[16];
    uint8_t frame[IBUS_FRAME_LEN];
    uint8_t req[4];
    uint8_t tx[IBUS_SLAVE_RESPONSE4_LEN];
    uint32_t servoBefore;
    int len;

    for (int i = 0; i < 16; i++) {
        raw[i] = 1500u;
    }
    raw[0] = 1200u;
    raw[1] = 1300u;

    (void)buildFrame(raw, frame);
    (void)buildRequest((uint8_t)(IBUS_MEASUREMENT | 1u), req);
    fakeClockSetMs(0);
    servoBefore = ibusSlaveServoCount;

    mockSerialPlatformQueueRx(TEST_PORT, req, (int)sizeof(req));
    rxProcess();
    len = mockSerialPlatformTakeTx(TEST_PORT, tx, sizeof(tx));
    TEST_ASSERT_EQUAL_INT(IBUS_SLAVE_RESPONSE_LEN, len);

    mockSerialPlatformQueueRx(TEST_PORT, frame, IBUS_FRAME_LEN);
    rxProcess();

    TEST_ASSERT_EQUAL_UINT32(servoBefore + 1u, ibusSlaveServoCount);
    TEST_ASSERT_TRUE(rxGetRuntimeState()->valid);
    TEST_ASSERT_EQUAL_UINT16(1200, rxGetChannelValue(0u));
    TEST_ASSERT_EQUAL_UINT16(1300, rxGetChannelValue(1u));
}

/*
 * Response-shaped data can share the wire (another slave's answer, or a
 * partial/interleaved frame).  The parser must resynchronise and still decode
 * the servo frame behind it.
 */
void test_response_like_bytes_before_servo_frame_are_resynced(void)
{
    uint16_t raw[16];
    uint8_t frame[IBUS_FRAME_LEN];
    uint8_t noise[IBUS_SLAVE_RESPONSE4_LEN];
    uint32_t servoBefore;

    for (int i = 0; i < 16; i++) {
        raw[i] = 1450u;
    }
    raw[0] = 1100u;
    (void)buildFrame(raw, frame);

    noise[0] = IBUS_SLAVE_RESPONSE4_LEN;
    noise[1] = (uint8_t)(IBUS_MEASUREMENT | 1u);
    noise[2] = 0x11u;
    noise[3] = 0x22u;
    noise[4] = 0x33u;
    noise[5] = 0x44u;
    {
        uint16_t chk = checksum(noise, 6);
        noise[6] = (uint8_t)(chk & 0xFFu);
        noise[7] = (uint8_t)(chk >> 8);
    }

    fakeClockSetMs(0);
    servoBefore = ibusSlaveServoCount;
    mockSerialPlatformQueueRx(TEST_PORT, noise, (int)sizeof(noise));
    mockSerialPlatformQueueRx(TEST_PORT, frame, IBUS_FRAME_LEN);
    rxProcess();

    TEST_ASSERT_EQUAL_UINT32(servoBefore + 1u, ibusSlaveServoCount);
    TEST_ASSERT_TRUE(rxGetRuntimeState()->valid);
    TEST_ASSERT_EQUAL_UINT16(1100, rxGetChannelValue(0u));
}

void test_partial_response_prefix_does_not_poison_parser(void)
{
    uint16_t raw[16];
    uint8_t frame[IBUS_FRAME_LEN];
    const uint8_t partial[3] = { IBUS_SLAVE_RESPONSE_LEN,
                                 (uint8_t)(IBUS_SENSOR_TYPE | 1u),
                                 0x03u };
    uint32_t servoBefore;

    for (int i = 0; i < 16; i++) {
        raw[i] = 1350u;
    }
    raw[0] = 1050u;
    (void)buildFrame(raw, frame);

    fakeClockSetMs(0);
    servoBefore = ibusSlaveServoCount;
    mockSerialPlatformQueueRx(TEST_PORT, partial, (int)sizeof(partial));
    mockSerialPlatformQueueRx(TEST_PORT, frame, IBUS_FRAME_LEN);
    rxProcess();
    mockSerialPlatformQueueRx(TEST_PORT, frame, IBUS_FRAME_LEN);
    rxProcess();

    TEST_ASSERT_TRUE(ibusSlaveServoCount > servoBefore);
    TEST_ASSERT_TRUE(rxGetRuntimeState()->valid);
    TEST_ASSERT_EQUAL_UINT16(1050, rxGetChannelValue(0u));
}

void test_servo_count_advances_across_repeated_telemetry_responses(void)
{
    uint16_t raw[16];
    uint8_t frame[IBUS_FRAME_LEN];
    uint8_t req[4];
    uint8_t tx[IBUS_SLAVE_RESPONSE4_LEN];
    uint32_t servoBefore;

    for (int i = 0; i < 16; i++) {
        raw[i] = 1500u;
    }
    (void)buildRequest((uint8_t)(IBUS_MEASUREMENT | 1u), req);
    fakeClockSetMs(0);
    servoBefore = ibusSlaveServoCount;

    for (int cycle = 0; cycle < 3; cycle++) {
        mockSerialPlatformQueueRx(TEST_PORT, req, (int)sizeof(req));
        rxProcess();
        TEST_ASSERT_EQUAL_INT(IBUS_SLAVE_RESPONSE_LEN,
                              mockSerialPlatformTakeTx(TEST_PORT, tx,
                                                       sizeof(tx)));

        raw[0] = (uint16_t)(1200 + cycle);
        (void)buildFrame(raw, frame);
        mockSerialPlatformQueueRx(TEST_PORT, frame, IBUS_FRAME_LEN);
        rxProcess();

        TEST_ASSERT_EQUAL_UINT32(servoBefore + (uint32_t)cycle + 1u,
                                 ibusSlaveServoCount);
        TEST_ASSERT_TRUE(rxGetRuntimeState()->valid);
        TEST_ASSERT_EQUAL_UINT16(raw[0], rxGetChannelValue(0u));
    }
}

/*
 * iNav rx/ibus.c:56,79: a gap greater than IBUS_FRAME_GAP (500 us) discards the
 * partial frame position.  The stalled prefix must not consume the next valid
 * servo frame.
 */
void test_stalled_partial_frame_is_discarded_after_frame_gap(void)
{
    uint16_t raw[16];
    uint8_t frame[IBUS_FRAME_LEN];
    uint32_t servoBefore;

    for (int i = 0; i < 16; i++) {
        raw[i] = 1500u;
    }
    raw[0] = 1150u;
    (void)buildFrame(raw, frame);

    fakeClockSetUs(1000u);
    servoBefore = ibusSlaveServoCount;
    mockSerialPlatformQueueRx(TEST_PORT, frame, 10);
    rxProcess();
    TEST_ASSERT_EQUAL_UINT8(10, ibusSlaveDefaultState()->rxLen);

    fakeClockSetUs(1501u);
    mockSerialPlatformQueueRx(TEST_PORT, frame, IBUS_FRAME_LEN);
    rxProcess();

    TEST_ASSERT_EQUAL_UINT32(servoBefore + 1u, ibusSlaveServoCount);
    TEST_ASSERT_TRUE(rxGetRuntimeState()->valid);
    TEST_ASSERT_EQUAL_UINT16(1150, rxGetChannelValue(0u));
}

/* The gap clears the partial buffer itself, not just a later resync. */
void test_frame_gap_clears_partial_buffer(void)
{
    uint16_t raw[16];
    uint8_t frame[IBUS_FRAME_LEN];
    uint8_t next = 0x20u;

    for (int i = 0; i < 16; i++) {
        raw[i] = 1500u;
    }
    (void)buildFrame(raw, frame);

    fakeClockSetUs(1000u);
    mockSerialPlatformQueueRx(TEST_PORT, frame, 10);
    rxProcess();
    TEST_ASSERT_EQUAL_UINT8(10, ibusSlaveDefaultState()->rxLen);

    fakeClockSetUs(1501u);
    mockSerialPlatformQueueRx(TEST_PORT, &next, 1);
    rxProcess();
    TEST_ASSERT_EQUAL_UINT8(1, ibusSlaveDefaultState()->rxLen);
}

/*
 * Strict '>' boundary: exactly 500 us keeps the partial buffer, 501 us clears
 * it before appending the new byte.
 */
void test_frame_gap_is_strictly_greater_than_500us(void)
{
    uint16_t raw[16];
    uint8_t frame[IBUS_FRAME_LEN];
    uint8_t next = 0x20u;

    for (int i = 0; i < 16; i++) {
        raw[i] = 1500u;
    }
    (void)buildFrame(raw, frame);

    fakeClockSetUs(1000u);
    mockSerialPlatformQueueRx(TEST_PORT, frame, 10);
    rxProcess();
    TEST_ASSERT_EQUAL_UINT8(10, ibusSlaveDefaultState()->rxLen);

    fakeClockSetUs(1500u);
    mockSerialPlatformQueueRx(TEST_PORT, &next, 1);
    rxProcess();
    TEST_ASSERT_EQUAL_UINT8(11, ibusSlaveDefaultState()->rxLen);

    fakeClockSetUs(2001u);
    mockSerialPlatformQueueRx(TEST_PORT, &next, 1);
    rxProcess();
    TEST_ASSERT_EQUAL_UINT8(1, ibusSlaveDefaultState()->rxLen);
}

/*
 * Exactly 500 us is not "greater than 500 us": the partial bytes stay in the
 * buffer and the existing length/checksum resynchronisation decodes the frame
 * that follows.
 */
void test_partial_frame_within_gap_uses_existing_resync(void)
{
    uint16_t raw[16];
    uint8_t frame[IBUS_FRAME_LEN];
    uint32_t servoBefore;

    for (int i = 0; i < 16; i++) {
        raw[i] = 1420u;
    }
    raw[0] = 1180u;
    (void)buildFrame(raw, frame);

    fakeClockSetUs(1000u);
    servoBefore = ibusSlaveServoCount;
    mockSerialPlatformQueueRx(TEST_PORT, frame, 10);
    rxProcess();

    fakeClockSetUs(1500u);
    mockSerialPlatformQueueRx(TEST_PORT, frame, IBUS_FRAME_LEN);
    rxProcess();

    TEST_ASSERT_EQUAL_UINT32(servoBefore + 1u, ibusSlaveServoCount);
    TEST_ASSERT_TRUE(rxGetRuntimeState()->valid);
    TEST_ASSERT_EQUAL_UINT16(1180, rxGetChannelValue(0u));
}

/*
 * A 4-byte request that spans two service ticks inside the 500 us gap must
 * still parse; the gap only clears the partial buffer when it is exceeded.
 */
void test_request_split_across_service_ticks_is_parsed(void)
{
    uint8_t req[4];
    uint8_t tx[IBUS_SLAVE_RESPONSE4_LEN];
    int len;

    (void)buildRequest((uint8_t)(IBUS_DISCOVER_SENSOR | 1u), req);
    fakeClockSetUs(1000u);
    mockSerialPlatformQueueRx(TEST_PORT, req, 2);
    rxProcess();
    fakeClockSetUs(1200u);
    mockSerialPlatformQueueRx(TEST_PORT, req + 2, 2);
    rxProcess();
    len = mockSerialPlatformTakeTx(TEST_PORT, tx, sizeof(tx));
    TEST_ASSERT_EQUAL_INT(IBUS_SLAVE_REQUEST_LEN, len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(req, tx, IBUS_SLAVE_REQUEST_LEN);
}

static int s_refreshCalls;

static void refreshMeasurements(ibusSlaveState_t *state)
{
    s_refreshCalls++;
    ibusSlaveSetMeasurementState(state, 1u, 0x1234u);
}

/*
 * The owner refresh callback runs when a measurement request is about to be
 * answered, before the response frame is built, so the response carries the
 * refreshed value.  Discovery and type requests do not trigger a refresh.
 */
void test_measurement_refresh_callback_precedes_response(void)
{
    ibusSlaveState_t *state = ibusSlaveDefaultState();
    uint8_t req[4];
    uint8_t tx[IBUS_SLAVE_RESPONSE4_LEN];
    int len;

    ibusSlaveSetMeasurementState(state, 1u, 0x0001u);
    ibusSlaveSetMeasurementRefreshState(state, refreshMeasurements);
    s_refreshCalls = 0;

    (void)buildRequest((uint8_t)(IBUS_SENSOR_TYPE | 1u), req);
    mockSerialPlatformQueueRx(TEST_PORT, req, (int)sizeof(req));
    rxProcess();
    len = mockSerialPlatformTakeTx(TEST_PORT, tx, sizeof(tx));
    TEST_ASSERT_EQUAL_INT(IBUS_SLAVE_RESPONSE_LEN, len);
    TEST_ASSERT_EQUAL_INT(0, s_refreshCalls);

    (void)buildRequest((uint8_t)(IBUS_MEASUREMENT | 1u), req);
    mockSerialPlatformQueueRx(TEST_PORT, req, (int)sizeof(req));
    rxProcess();
    len = mockSerialPlatformTakeTx(TEST_PORT, tx, sizeof(tx));

    TEST_ASSERT_EQUAL_INT(1, s_refreshCalls);
    TEST_ASSERT_EQUAL_INT(IBUS_SLAVE_RESPONSE_LEN, len);
    TEST_ASSERT_EQUAL_HEX8((uint8_t)(IBUS_MEASUREMENT | 1u), tx[1]);
    TEST_ASSERT_EQUAL_HEX8(0x34u, tx[2]);
    TEST_ASSERT_EQUAL_HEX8(0x12u, tx[3]);
    assertFrameChecksum(tx, len);
}

/*
 * Measurement refresh is owned by the RX service, not by IBUS_MASTER, and it
 * only runs when the service parsed a new request (an idle 1 kHz tick must not
 * recompute the 16-address table).
 */
void test_ibus_telemetry_runs_from_rx_service_without_master(void)
{
    uint8_t req[4];

    s_ibusTelemetryCalls = 0;
    (void)buildRequest((uint8_t)(IBUS_MEASUREMENT | 1u), req);
    mockSerialPlatformQueueRx(TEST_PORT, req, (int)sizeof(req));
    rxServiceIbus();
    TEST_ASSERT_EQUAL_INT(1, s_ibusTelemetryCalls);

    rxServiceIbus();
    TEST_ASSERT_EQUAL_INT(1, s_ibusTelemetryCalls);
}

/*
 * IBUS has no frame failsafe flag.  Once no new servo frame arrives inside
 * the generic 100 ms rxSignalTimeoutMs, the RX core invalidates the link; the
 * driver status stays PENDING, never RX_FRAME_FAILSAFE.
 */
void test_no_new_frame_times_out_in_generic_rx_layer(void)
{
    uint16_t raw[16];
    uint8_t frame[IBUS_FRAME_LEN];

    for (int i = 0; i < 16; i++) {
        raw[i] = 1500u;
    }
    raw[0] = 1100u;

    fakeClockSetMs(0);
    (void)buildFrame(raw, frame);
    mockSerialPlatformQueueRx(TEST_PORT, frame, IBUS_FRAME_LEN);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT32(0, rxGetChannels()->lastUpdateMs);

    fakeClockSetMs(150);
    rxProcess();

    TEST_ASSERT_FALSE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT32(0, rxGetChannels()->lastUpdateMs);
    TEST_ASSERT_EQUAL_UINT8(RX_FRAME_PENDING,
                            rxRuntimeConfig.rcFrameStatusFn(&rxRuntimeConfig));
}

void test_two_ibus_instances_keep_independent_channels(void)
{
    uint16_t firstRaw[16];
    uint16_t secondRaw[16];
    uint8_t frame[IBUS_FRAME_LEN];

    selectDualIbus();

    for (int i = 0; i < 16; i++) {
        firstRaw[i] = 1100u;
        secondRaw[i] = 1900u;
    }

    fakeClockSetMs(0u);
    (void)buildFrame(firstRaw, frame);
    mockSerialPlatformQueueRx(0u, frame, IBUS_FRAME_LEN);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT16(1100u, rxGetChannelValue(0u));
    TEST_ASSERT_EQUAL_UINT8(0u, rxGetRuntimeState()->activeInstance);

    fakeClockSetMs(250u);
    (void)buildFrame(secondRaw, frame);
    mockSerialPlatformQueueRx(1u, frame, IBUS_FRAME_LEN);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT16(1900u, rxGetChannelValue(0u));
    TEST_ASSERT_EQUAL_UINT8(1u, rxGetRuntimeState()->activeInstance);

    fakeClockSetMs(300u);
    (void)buildFrame(firstRaw, frame);
    mockSerialPlatformQueueRx(0u, frame, IBUS_FRAME_LEN);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT16(1100u, rxGetChannelValue(0u));
    TEST_ASSERT_EQUAL_UINT8(0u, rxGetRuntimeState()->activeInstance);
}

void test_type_address_two_is_temperature(void)
{
    uint8_t tx[IBUS_SLAVE_RESPONSE4_LEN];
    int len = sendRequest((uint8_t)(IBUS_SENSOR_TYPE | 2u), tx, sizeof(tx));

    TEST_ASSERT_EQUAL_INT(IBUS_SLAVE_RESPONSE_LEN, len);
    TEST_ASSERT_EQUAL_HEX8((uint8_t)(IBUS_SENSOR_TYPE | 2u), tx[1]);
    TEST_ASSERT_EQUAL_HEX8(0x01u, tx[2]);
    TEST_ASSERT_EQUAL_UINT8(2u, tx[3]);
    assertFrameChecksum(tx, len);
}

void test_type_address_fifteen_is_speed_row(void)
{
    uint8_t tx[IBUS_SLAVE_RESPONSE4_LEN];
    int len = sendRequest((uint8_t)(IBUS_SENSOR_TYPE | 15u), tx, sizeof(tx));

    TEST_ASSERT_EQUAL_INT(IBUS_SLAVE_RESPONSE_LEN, len);
    TEST_ASSERT_EQUAL_HEX8((uint8_t)(IBUS_SENSOR_TYPE | 15u), tx[1]);
    TEST_ASSERT_EQUAL_HEX8(0x02u, tx[2]);
    TEST_ASSERT_EQUAL_UINT8(2u, tx[3]);
    assertFrameChecksum(tx, len);
}

void test_measurement_address_fifteen_uses_setter(void)
{
    uint8_t tx[IBUS_SLAVE_RESPONSE4_LEN];
    int len;

    ibusSlaveSetMeasurement(15u, 0x1234u);
    len = sendRequest((uint8_t)(IBUS_MEASUREMENT | 15u), tx, sizeof(tx));

    TEST_ASSERT_EQUAL_INT(IBUS_SLAVE_RESPONSE_LEN, len);
    TEST_ASSERT_EQUAL_HEX8((uint8_t)(IBUS_MEASUREMENT | 15u), tx[1]);
    TEST_ASSERT_EQUAL_HEX8(0x34u, tx[2]);
    TEST_ASSERT_EQUAL_HEX8(0x12u, tx[3]);
    assertFrameChecksum(tx, len);
}

void test_four_byte_measurement_override(void)
{
    uint8_t tx[IBUS_SLAVE_RESPONSE4_LEN];
    int len;

    ibusSlaveSetAddressType(7u, 0x02u, 4u);
    ibusSlaveSetMeasurement(7u, 0x89ABCDEFu);
    len = sendRequest((uint8_t)(IBUS_MEASUREMENT | 7u), tx, sizeof(tx));

    TEST_ASSERT_EQUAL_INT(IBUS_SLAVE_RESPONSE4_LEN, len);
    TEST_ASSERT_EQUAL_HEX8((uint8_t)(IBUS_MEASUREMENT | 7u), tx[1]);
    TEST_ASSERT_EQUAL_HEX8(0xEFu, tx[2]);
    TEST_ASSERT_EQUAL_HEX8(0xCDu, tx[3]);
    TEST_ASSERT_EQUAL_HEX8(0xABu, tx[4]);
    TEST_ASSERT_EQUAL_HEX8(0x89u, tx[5]);
    assertFrameChecksum(tx, len);
}

void test_out_of_range_address_is_ignored(void)
{
    uint8_t tx[IBUS_SLAVE_RESPONSE4_LEN];

    ibusSlaveSetMeasurement(IBUS_SLAVE_ADDRESS_COUNT, 0x1234u);
    ibusSlaveSetAddressType(IBUS_SLAVE_ADDRESS_COUNT, 0x02u, 4u);
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(TEST_PORT));

    (void)sendRequest(0xFFu, tx, sizeof(tx));
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(TEST_PORT));
}

void test_discovery_echo_is_returned(void)
{
    uint8_t tx[IBUS_SLAVE_RESPONSE4_LEN];
    uint8_t expected[4];
    int len;

    (void)buildRequest((uint8_t)(IBUS_DISCOVER_SENSOR | 1u), expected);
    len = sendRequest((uint8_t)(IBUS_DISCOVER_SENSOR | 1u), tx, sizeof(tx));

    TEST_ASSERT_EQUAL_INT(IBUS_SLAVE_REQUEST_LEN, len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, tx, IBUS_SLAVE_REQUEST_LEN);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_frame_passes_microseconds_through);
    RUN_TEST(test_out_of_range_flight_pulse_is_held_then_expires_and_recovers);
    RUN_TEST(test_fragmented_frame_is_reassembled);
    RUN_TEST(test_checksum_error_keeps_previous_frame);
    RUN_TEST(test_initial_state_is_invalid_with_sixteen_channels);
    RUN_TEST(test_two_ibus_instances_keep_independent_channels);
    RUN_TEST(test_telemetry_response_then_servo_frame_parses_without_echo);
    RUN_TEST(test_response_like_bytes_before_servo_frame_are_resynced);
    RUN_TEST(test_partial_response_prefix_does_not_poison_parser);
    RUN_TEST(test_servo_count_advances_across_repeated_telemetry_responses);
    RUN_TEST(test_stalled_partial_frame_is_discarded_after_frame_gap);
    RUN_TEST(test_frame_gap_clears_partial_buffer);
    RUN_TEST(test_frame_gap_is_strictly_greater_than_500us);
    RUN_TEST(test_partial_frame_within_gap_uses_existing_resync);
    RUN_TEST(test_request_split_across_service_ticks_is_parsed);
    RUN_TEST(test_measurement_refresh_callback_precedes_response);
    RUN_TEST(test_ibus_telemetry_runs_from_rx_service_without_master);
    RUN_TEST(test_no_new_frame_times_out_in_generic_rx_layer);
    RUN_TEST(test_type_address_two_is_temperature);
    RUN_TEST(test_type_address_fifteen_is_speed_row);
    RUN_TEST(test_measurement_address_fifteen_uses_setter);
    RUN_TEST(test_four_byte_measurement_override);
    RUN_TEST(test_out_of_range_address_is_ignored);
    RUN_TEST(test_discovery_echo_is_returned);
    return UNITY_END();
}
