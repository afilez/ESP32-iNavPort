/*
 * iBUS receiver provider tests.
 *
 * Frames are assembled byte-by-byte from the IA6B wire format (0x20 0x40,
 * 14 little-endian channels, channels 15/16 in high nibbles, 16-bit
 * checksum) so the test owns the encoding instead of reusing the decoder.
 */

#include "unity.h"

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
    TEST_ASSERT_EQUAL_UINT16(1000, channels->us[0]);
    TEST_ASSERT_EQUAL_UINT16(1100, channels->us[1]);
    TEST_ASSERT_EQUAL_UINT16(2000, channels->us[2]);
    TEST_ASSERT_EQUAL_UINT16(1900, channels->us[3]);
    TEST_ASSERT_EQUAL_UINT16(1057, channels->us[14]);
    TEST_ASSERT_EQUAL_UINT16(1100, channels->us[15]);
    TEST_ASSERT_EQUAL_UINT16(1000, rxGetChannelValue(0u));
    TEST_ASSERT_EQUAL_UINT16(1900, rxGetChannelValue(3u));
}

/*
 * The iBUS wire value is microseconds and must reach the generic validity
 * layer unclamped: 0 us and 2200 us are receiver-failsafe values, not valid
 * 1000/2000 us pulses.  They hold the last good value, invalidate the AETR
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
    TEST_ASSERT_EQUAL_UINT16(1000, channels->us[0]);
    TEST_ASSERT_EQUAL_UINT16(1500, channels->us[1]);

    raw[0] = 2200u;
    raw[1] = 0u;
    fakeClockSetMs(100);
    (void)buildFrame(raw, frame);
    mockSerialPlatformQueueRx(TEST_PORT, frame, IBUS_FRAME_LEN);
    rxProcess();
    channels = rxGetChannels();
    TEST_ASSERT_TRUE(channels->valid);
    TEST_ASSERT_EQUAL_UINT16(1000, channels->us[0]);
    TEST_ASSERT_EQUAL_UINT16(1500, channels->us[1]);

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
    TEST_ASSERT_EQUAL_UINT16(1000, channels->us[0]);
    TEST_ASSERT_EQUAL_UINT16(1500, channels->us[1]);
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
    TEST_ASSERT_EQUAL_UINT16(1000, rxGetChannelValue(0u));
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
    RUN_TEST(test_type_address_two_is_temperature);
    RUN_TEST(test_type_address_fifteen_is_speed_row);
    RUN_TEST(test_measurement_address_fifteen_uses_setter);
    RUN_TEST(test_four_byte_measurement_override);
    RUN_TEST(test_out_of_range_address_is_ignored);
    RUN_TEST(test_discovery_echo_is_returned);
    return UNITY_END();
}
