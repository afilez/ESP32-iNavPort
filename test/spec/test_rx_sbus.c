/*
 * S.BUS receiver provider tests.
 *
 * The frame builder packs 16 eleven-bit channels LSB-first and sets the flags
 * and end bytes explicitly, so the tests exercise the wire format rather than
 * the decoder's own helpers.
 */

#include "unity.h"

#include "config/pg.h"
#include "config/port_config.h"
#include "fake_uart.h"
#include "mock_serial_platform.h"
#include "rx/rx.h"

#include <stdint.h>
#include <string.h>

#define TEST_PORT 1
#define SBUS_FRAME_LEN 25

static int32_t s_paramReceiver2Type;
static rxInputConfig_t s_rxInput;

/* S.BUS wire frames are A,E,T,R; map AETR so the result is canonical AERT. */
const rxInputConfig_t *rxInputConfigGet(void)
{
    return &s_rxInput;
}

static int32_t s_paramProviderRx2 = PORT_PROVIDER_SBUS;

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

static void packChannels(const uint16_t raw[16], uint8_t flags,
                         uint8_t endByte, uint8_t *out)
{
    uint32_t bit = 0;

    memset(out, 0, SBUS_FRAME_LEN);
    out[0] = 0x0Fu;
    for (int ch = 0; ch < 16; ch++) {
        uint32_t value = (uint32_t)raw[ch] & 0x7FFu;

        for (int b = 0; b < 11; b++) {
            if ((value & (1u << b)) != 0u) {
                out[1 + (bit >> 3)] |= (uint8_t)(1u << (bit & 7u));
            }
            ++bit;
        }
    }
    out[23] = flags;
    out[24] = endByte;
}

static void selectSbus(uint8_t uart, bool invert)
{
    portConfig_t cfg;

    memset(&cfg, 0, sizeof(cfg));
    cfg.serialRxProvider = PORT_PROVIDER_SBUS;
    cfg.serialRxUart = uart;
    cfg.serialRxInvert = invert;
    cfg.ports[uart].function = PORT_FUNCTION_SERIAL_RX;
    cfg.ports[uart].invertSupported = true;
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());
}

static void selectDualSbus(uint8_t primaryPort, uint8_t backupPort)
{
    portConfig_t cfg;

    memset(&cfg, 0, sizeof(cfg));
    cfg.serialRxProvider = PORT_PROVIDER_SBUS;
    cfg.serialRxUart = primaryPort;
    cfg.ports[primaryPort].function = PORT_FUNCTION_SERIAL_RX;
    cfg.ports[primaryPort].invertSupported = true;
    cfg.ports[backupPort].function = PORT_FUNCTION_SERIAL_RX;
    cfg.ports[backupPort].invertSupported = true;
    s_paramReceiver2Type = 1;
    s_paramProviderRx2 = PORT_PROVIDER_SBUS;
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());
}

static void fillRaw(uint16_t raw[16], uint16_t value)
{
    for (int i = 0; i < 16; i++) {
        raw[i] = value;
    }
}

void setUp(void)
{
    fakeUartReset();
    mockSerialPlatformReset();
    fakeClockSetMs(0);
    s_paramReceiver2Type = 0;
    s_paramProviderRx2 = PORT_PROVIDER_SBUS;
    memset(&s_rxInput, 0, sizeof(s_rxInput));
    for (uint8_t i = 0; i < RX_MAP_COUNT; i++) {
        s_rxInput.channelMap[i] = (uint8_t)(i + 1u);
    }
    for (uint8_t i = 0; i < RX_RANGE_CHANNEL_COUNT; i++) {
        s_rxInput.rxrangeMin[i] = 1000u;
        s_rxInput.rxrangeMax[i] = 2000u;
    }
    s_rxInput.channelMap[2] = 4;
    s_rxInput.channelMap[3] = 3;
    selectSbus(TEST_PORT, false);
}

void tearDown(void)
{
}

void test_frame_unpacks_eleven_bit_channels(void)
{
    uint16_t raw[16];
    uint8_t frame[SBUS_FRAME_LEN];

    fillRaw(raw, 991u);
    raw[0] = 172u;
    raw[1] = 991u;
    raw[2] = 1811u;
    raw[3] = 172u;
    raw[4] = 1811u;

    fakeClockSetMs(700);
    packChannels(raw, 0x00u, 0x00u, frame);
    fakeUartQueueRx(TEST_PORT, frame, SBUS_FRAME_LEN);
    rxProcess();

    const rcChannels_t *channels = rxGetChannels();
    const rxRuntimeState_t *state = rxGetRuntimeState();

    TEST_ASSERT_TRUE(channels->valid);
    TEST_ASSERT_EQUAL_UINT8(16, channels->count);
    TEST_ASSERT_EQUAL_UINT32(700, channels->lastUpdateMs);
    TEST_ASSERT_EQUAL_UINT8(100, channels->linkQuality);
    TEST_ASSERT_EQUAL_UINT16(1000, channels->channel[0].data);
    TEST_ASSERT_EQUAL_UINT16(1500, channels->channel[1].data);
    TEST_ASSERT_EQUAL_UINT16(1000, channels->channel[2].data); /* yaw wire slot 4 */
    TEST_ASSERT_EQUAL_UINT16(2000, channels->channel[3].data); /* throttle wire slot 3 */
    TEST_ASSERT_EQUAL_UINT16(2000, channels->channel[4].data);
    TEST_ASSERT_EQUAL_UINT8(16, state->channelCount);
    TEST_ASSERT_TRUE(state->valid);
}

/*
 * S.BUS wire values 0 and 2047 expand outside the default 885..2115 us pulse
 * window.  They must not be saturated to 1000/2000 before validity runs, so
 * the affected channel holds, expires after 300 ms and recovers.
 */
void test_out_of_range_flight_pulse_is_held_then_expires_and_recovers(void)
{
    uint16_t raw[16];
    uint8_t frame[SBUS_FRAME_LEN];
    const rcChannels_t *channels;

    fillRaw(raw, 991u);
    fakeClockSetMs(0);
    packChannels(raw, 0x00u, 0x00u, frame);
    fakeUartQueueRx(TEST_PORT, frame, SBUS_FRAME_LEN);
    rxProcess();
    channels = rxGetChannels();
    TEST_ASSERT_TRUE(channels->valid);
    TEST_ASSERT_EQUAL_UINT16(1500, channels->channel[0].data);
    TEST_ASSERT_EQUAL_UINT16(1500, channels->channel[1].data);

    raw[0] = 2047u;
    raw[1] = 0u;
    fakeClockSetMs(100);
    packChannels(raw, 0x00u, 0x00u, frame);
    fakeUartQueueRx(TEST_PORT, frame, SBUS_FRAME_LEN);
    rxProcess();
    channels = rxGetChannels();
    TEST_ASSERT_TRUE(channels->valid);
    TEST_ASSERT_EQUAL_UINT16(1500, channels->channel[0].data);
    TEST_ASSERT_EQUAL_UINT16(1500, channels->channel[1].data);

    fakeClockSetMs(250);
    packChannels(raw, 0x00u, 0x00u, frame);
    fakeUartQueueRx(TEST_PORT, frame, SBUS_FRAME_LEN);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);

    fakeClockSetMs(301);
    packChannels(raw, 0x00u, 0x00u, frame);
    fakeUartQueueRx(TEST_PORT, frame, SBUS_FRAME_LEN);
    rxProcess();
    TEST_ASSERT_FALSE(rxGetChannels()->valid);
    TEST_ASSERT_FALSE(rxGetRuntimeState()->valid);

    fillRaw(raw, 991u);
    fakeClockSetMs(302);
    packChannels(raw, 0x00u, 0x00u, frame);
    fakeUartQueueRx(TEST_PORT, frame, SBUS_FRAME_LEN);
    rxProcess();
    channels = rxGetChannels();
    TEST_ASSERT_TRUE(channels->valid);
    TEST_ASSERT_EQUAL_UINT16(1500, channels->channel[0].data);
}

void test_all_footer_values_are_accepted(void)
{
    static const uint8_t footers[] = {0x00u, 0x04u, 0x14u, 0x24u, 0x34u};
    uint16_t raw[16];
    uint8_t frame[SBUS_FRAME_LEN];

    fillRaw(raw, 991u);
    for (size_t i = 0; i < sizeof(footers) / sizeof(footers[0]); i++) {
        fakeUartReset();
        selectSbus(TEST_PORT, false);
        packChannels(raw, 0x00u, footers[i], frame);
        fakeUartQueueRx(TEST_PORT, frame, SBUS_FRAME_LEN);
        rxProcess();
        TEST_ASSERT_TRUE(rxGetRuntimeState()->valid);
    }
}

void test_failsafe_flag_marks_frame_invalid(void)
{
    uint16_t raw[16];
    uint8_t frame[SBUS_FRAME_LEN];

    fillRaw(raw, 1200u);
    packChannels(raw, 0x04u, 0x04u, frame);
    fakeUartQueueRx(TEST_PORT, frame, SBUS_FRAME_LEN);
    rxProcess();

    TEST_ASSERT_FALSE(rxGetRuntimeState()->valid);
    TEST_ASSERT_FALSE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT8(0, rxGetRuntimeState()->linkQuality);
    /* The invalid instance keeps the initial centred default, exactly as
     * iNav retains rcChannels[].data (1500) until a valid frame commits. */
    TEST_ASSERT_EQUAL_UINT16(1500, rxGetChannelValue(0u));
}

void test_frame_lost_flag_keeps_frame_valid(void)
{
    uint16_t raw[16];
    uint8_t frame[SBUS_FRAME_LEN];

    fillRaw(raw, 1300u);
    packChannels(raw, 0x02u, 0x00u, frame);
    fakeUartQueueRx(TEST_PORT, frame, SBUS_FRAME_LEN);
    rxProcess();

    TEST_ASSERT_TRUE(rxGetRuntimeState()->valid);
    TEST_ASSERT_EQUAL_UINT8(0, rxGetRuntimeState()->linkQuality);
}

void test_bad_footer_is_ignored(void)
{
    uint16_t raw[16];
    uint8_t frame[SBUS_FRAME_LEN];

    fillRaw(raw, 1000u);
    packChannels(raw, 0x00u, 0xAAu, frame);
    fakeUartQueueRx(TEST_PORT, frame, SBUS_FRAME_LEN);
    rxProcess();

    TEST_ASSERT_FALSE(rxGetRuntimeState()->valid);
}

void test_leading_noise_is_ignored(void)
{
    uint16_t raw[16];
    uint8_t frame[SBUS_FRAME_LEN];
    static const uint8_t noise[] = {0xFFu, 0x55u, 0x00u, 0xAAu};

    fillRaw(raw, 1111u);
    packChannels(raw, 0x00u, 0x00u, frame);
    fakeUartQueueRx(TEST_PORT, noise, (int)sizeof(noise));
    fakeUartQueueRx(TEST_PORT, frame, SBUS_FRAME_LEN);
    rxProcess();

    TEST_ASSERT_TRUE(rxGetRuntimeState()->valid);
    TEST_ASSERT_EQUAL_UINT16(1573, rxGetChannelValue(0u));
}

void test_inverted_request_is_rejected(void)
{
    portConfig_t cfg;

    memset(&cfg, 0, sizeof(cfg));
    cfg.serialRxProvider = PORT_PROVIDER_SBUS;
    cfg.serialRxUart = TEST_PORT;
    cfg.serialRxInvert = true;
    cfg.ports[TEST_PORT].function = PORT_FUNCTION_SERIAL_RX;

    TEST_ASSERT_FALSE(rxApplyConfig(&cfg));
}

void test_two_sbus_instances_have_independent_decoders(void)
{
    uint16_t rawLow[16];
    uint16_t rawHigh[16];
    uint8_t frame[SBUS_FRAME_LEN];

    selectDualSbus(0u, 1u);

    fillRaw(rawLow, 172u);
    fillRaw(rawHigh, 1811u);

    fakeClockSetMs(0u);
    packChannels(rawLow, 0x00u, 0x00u, frame);
    fakeUartQueueRx(0u, frame, SBUS_FRAME_LEN);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT16(1000, rxGetChannelValue(0u));
    TEST_ASSERT_EQUAL_UINT8(0u, rxGetRuntimeState()->activeInstance);

    fakeClockSetMs(250u);
    packChannels(rawHigh, 0x00u, 0x00u, frame);
    fakeUartQueueRx(1u, frame, SBUS_FRAME_LEN);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT16(2000, rxGetChannelValue(0u));
    TEST_ASSERT_EQUAL_UINT8(1u, rxGetRuntimeState()->activeInstance);

    fakeClockSetMs(300u);
    packChannels(rawLow, 0x00u, 0x00u, frame);
    fakeUartQueueRx(0u, frame, SBUS_FRAME_LEN);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT16(1000, rxGetChannelValue(0u));
    TEST_ASSERT_EQUAL_UINT8(0u, rxGetRuntimeState()->activeInstance);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_frame_unpacks_eleven_bit_channels);
    RUN_TEST(test_out_of_range_flight_pulse_is_held_then_expires_and_recovers);
    RUN_TEST(test_all_footer_values_are_accepted);
    RUN_TEST(test_failsafe_flag_marks_frame_invalid);
    RUN_TEST(test_frame_lost_flag_keeps_frame_valid);
    RUN_TEST(test_bad_footer_is_ignored);
    RUN_TEST(test_leading_noise_is_ignored);
    RUN_TEST(test_inverted_request_is_rejected);
    RUN_TEST(test_two_sbus_instances_have_independent_decoders);
    return UNITY_END();
}
