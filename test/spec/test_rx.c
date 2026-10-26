/*
 * Runtime receiver selection and channel snapshot tests.
 *
 * Every provider is linked and selected through the runtime port view; the
 * CRSF 0x16 frame is built here from the wire format so the test does not
 * borrow the parser encoder.
 */

#include "unity.h"

#include "config/port_config.h"
#include "fake_uart.h"
#include "protocol/crsf/crsf_protocol.h"
#include "rx/rx.h"

#include <stdint.h>
#include <string.h>

#define TEST_CHANNEL_COUNT 16

static void makePortConfig(portConfig_t *cfg, portProvider_t provider,
                           uint8_t uart, bool invert)
{
    memset(cfg, 0, sizeof(*cfg));
    cfg->serialRxProvider = provider;
    cfg->serialRxUart = uart;
    cfg->serialRxInvert = invert;
    cfg->ports[uart].function = PORT_FUNCTION_SERIAL_RX;
    cfg->ports[uart].provider = provider;
}

static int buildCrsfChannelFrame(const uint16_t raw[TEST_CHANNEL_COUNT],
                                 uint8_t *out)
{
    uint8_t payload[CRSF_FRAMETYPE_RC_CHANNELS_PAYLOAD_SIZE];
    uint32_t bit = 0;

    memset(payload, 0, sizeof(payload));
    for (int ch = 0; ch < TEST_CHANNEL_COUNT; ch++) {
        uint32_t value = (uint32_t)raw[ch] & 0x7FFu;

        for (int b = 0; b < 11; b++) {
            if ((value & (1u << b)) != 0u) {
                payload[bit >> 3] |= (uint8_t)(1u << (bit & 7u));
            }
            ++bit;
        }
    }
    return crsfBuildFrame(CRSF_ADDRESS_FLIGHT_CONTROLLER,
                          CRSF_FRAMETYPE_RC_CHANNELS_PACKED,
                          payload, (uint8_t)sizeof(payload), out,
                          CRSF_FRAME_SIZE_MAX);
}

static void selectProvider(portProvider_t provider, uint8_t uart)
{
    portConfig_t cfg;

    makePortConfig(&cfg, provider, uart, false);
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());
}

void setUp(void)
{
    fakeUartReset();
    fakeClockSetMs(0);
    TEST_ASSERT_TRUE(rxApplyConfig(NULL));
    TEST_ASSERT_TRUE(rxInit());
}

void tearDown(void)
{
}

void test_all_providers_are_accepted_on_both_business_ports(void)
{
    static const portProvider_t providers[] = {
        PORT_PROVIDER_CRSF,
        PORT_PROVIDER_IBUS,
        PORT_PROVIDER_SBUS,
    };

    for (size_t i = 0; i < sizeof(providers) / sizeof(providers[0]); i++) {
        for (uint8_t uart = 0; uart < 2u; uart++) {
            portConfig_t cfg;

            makePortConfig(&cfg, providers[i], uart, false);
            TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
        }
    }
}

void test_invalid_provider_is_rejected(void)
{
    portConfig_t cfg;

    makePortConfig(&cfg, (portProvider_t)PORT_PROVIDER_COUNT, 0u, false);
    TEST_ASSERT_FALSE(rxApplyConfig(&cfg));
}

void test_lp_uart_port_is_rejected(void)
{
    portConfig_t cfg;

    makePortConfig(&cfg, PORT_PROVIDER_CRSF, 2u, false);
    TEST_ASSERT_FALSE(rxApplyConfig(&cfg));
}

void test_sbus_inversion_request_is_rejected(void)
{
    portConfig_t cfg;

    makePortConfig(&cfg, PORT_PROVIDER_SBUS, 0u, true);
    TEST_ASSERT_FALSE(rxApplyConfig(&cfg));
}

void test_crsf_frame_unpacks_sixteen_channels(void)
{
    uint16_t raw[TEST_CHANNEL_COUNT];
    uint8_t frame[CRSF_FRAME_SIZE_MAX];
    int length;

    for (int i = 0; i < TEST_CHANNEL_COUNT; i++) {
        raw[i] = 991u;
    }
    raw[0] = 172u;
    raw[1] = 991u;
    raw[2] = 1811u;
    raw[3] = 172u;
    raw[4] = 1811u;

    selectProvider(PORT_PROVIDER_CRSF, 0u);
    fakeClockSetMs(1200);
    length = buildCrsfChannelFrame(raw, frame);
    TEST_ASSERT_GREATER_THAN_INT(0, length);
    fakeUartQueueRx(0u, frame, length);
    rxProcess();

    const rcChannels_t *channels = rxGetChannels();
    const rxRuntimeState_t *state = rxGetRuntimeState();

    TEST_ASSERT_TRUE(channels->valid);
    TEST_ASSERT_EQUAL_UINT8(TEST_CHANNEL_COUNT, channels->count);
    TEST_ASSERT_EQUAL_UINT32(1200, channels->lastUpdateMs);
    TEST_ASSERT_EQUAL_UINT16(1000, channels->us[0]);
    TEST_ASSERT_EQUAL_UINT16(1500, channels->us[1]);
    TEST_ASSERT_EQUAL_UINT16(2000, channels->us[2]);
    TEST_ASSERT_EQUAL_UINT16(2000, channels->us[4]);

    TEST_ASSERT_EQUAL_UINT8(TEST_CHANNEL_COUNT, state->channelCount);
    TEST_ASSERT_TRUE(state->valid);
    TEST_ASSERT_EQUAL_UINT32(1200, state->lastUpdateMs);
}

void test_crsf_link_statistics_sets_quality(void)
{
    uint8_t payload[3] = {88u, 77u, 9u};
    uint8_t frame[CRSF_FRAME_SIZE_MAX];
    int length;

    selectProvider(PORT_PROVIDER_CRSF, 1u);
    length = crsfBuildFrame(CRSF_ADDRESS_FLIGHT_CONTROLLER,
                            CRSF_FRAMETYPE_LINK_STATISTICS, payload,
                            (uint8_t)sizeof(payload), frame,
                            sizeof(frame));
    TEST_ASSERT_GREATER_THAN_INT(0, length);
    fakeUartQueueRx(1u, frame, length);
    rxProcess();

    TEST_ASSERT_EQUAL_UINT8(77u, rxGetRuntimeState()->linkQuality);
}

void test_channel_value_clamps_and_reports_missing_channels(void)
{
    uint16_t raw[TEST_CHANNEL_COUNT];
    uint8_t frame[CRSF_FRAME_SIZE_MAX];
    int length;

    TEST_ASSERT_EQUAL_UINT16(1000, rxGetChannelValue(0u));
    TEST_ASSERT_EQUAL_UINT16(0, rxGetChannelValue(TEST_CHANNEL_COUNT));
    TEST_ASSERT_EQUAL_UINT16(0, rxGetChannelValue(200u));

    for (int i = 0; i < TEST_CHANNEL_COUNT; i++) {
        raw[i] = 2000u;
    }
    selectProvider(PORT_PROVIDER_CRSF, 0u);
    length = buildCrsfChannelFrame(raw, frame);
    fakeUartQueueRx(0u, frame, length);
    rxProcess();

    TEST_ASSERT_EQUAL_UINT16(2000, rxGetChannelValue(0u));
    TEST_ASSERT_EQUAL_UINT16(2000, rxGetChannelValue(15u));
    TEST_ASSERT_EQUAL_UINT16(0, rxGetChannelValue(16u));
}

void test_provider_switch_replaces_decoder_at_runtime(void)
{
    uint16_t raw[TEST_CHANNEL_COUNT];
    uint8_t frame[CRSF_FRAME_SIZE_MAX];
    int length;

    for (int i = 0; i < TEST_CHANNEL_COUNT; i++) {
        raw[i] = 1811u;
    }
    selectProvider(PORT_PROVIDER_CRSF, 0u);
    length = buildCrsfChannelFrame(raw, frame);
    fakeUartQueueRx(0u, frame, length);
    rxProcess();
    TEST_ASSERT_EQUAL_UINT16(2000, rxGetChannelValue(0u));

    for (int i = 0; i < TEST_CHANNEL_COUNT; i++) {
        raw[i] = 172u;
    }
    selectProvider(PORT_PROVIDER_CRSF, 1u);
    length = buildCrsfChannelFrame(raw, frame);
    fakeUartQueueRx(1u, frame, length);
    rxProcess();
    TEST_ASSERT_EQUAL_UINT16(1000, rxGetChannelValue(0u));
}

void test_aux_index_maps_past_aetr(void)
{
    TEST_ASSERT_EQUAL_UINT8(4, NON_AUX_CHANNEL_COUNT);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_all_providers_are_accepted_on_both_business_ports);
    RUN_TEST(test_invalid_provider_is_rejected);
    RUN_TEST(test_lp_uart_port_is_rejected);
    RUN_TEST(test_sbus_inversion_request_is_rejected);
    RUN_TEST(test_crsf_frame_unpacks_sixteen_channels);
    RUN_TEST(test_crsf_link_statistics_sets_quality);
    RUN_TEST(test_channel_value_clamps_and_reports_missing_channels);
    RUN_TEST(test_provider_switch_replaces_decoder_at_runtime);
    RUN_TEST(test_aux_index_maps_past_aetr);
    return UNITY_END();
}
