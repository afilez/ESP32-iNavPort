/*
 * Runtime receiver selection and channel snapshot tests.
 *
 * Every provider is linked and selected through the runtime port view; the
 * CRSF 0x16 frame is built here from the wire format so the test does not
 * borrow the parser encoder.
 */

#include "unity.h"

#include "config/pg.h"
#include "config/port_config.h"
#include "fake_uart.h"
#include "mock_serial_platform.h"
#include "uart/serial_port.h"
#include "protocol/crsf/crsf_protocol.h"
#include "rc/failsafe.h"
#include "rx/rx.h"

#include <stdint.h>
#include <string.h>

#define TEST_CHANNEL_COUNT 16

extern char g_fcLogLast[256];

static int32_t s_paramReceiverType = RX_TYPE_SERIAL;
static int32_t s_paramReceiver2Type;
static int32_t s_paramProviderRx2 = PORT_PROVIDER_CRSF;
static int32_t s_paramFailsafeChannel;
static int32_t s_paramFailsafeMin;
static int32_t s_paramFailsafeMax;
static int32_t s_paramFailsafeChannelRx2;
static int32_t s_paramFailsafeMinRx2;
static int32_t s_paramFailsafeMaxRx2;
static int32_t s_paramMinCheck = 1100;
static int32_t s_paramMaxCheck = 1900;
static int32_t s_paramRxMinUs = 885;
static int32_t s_paramRxMaxUs = 2115;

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
    if (strcmp(name, "failsafe_channel") == 0) {
        *value = s_paramFailsafeChannel;
        return true;
    }
    if (strcmp(name, "failsafe_min") == 0) {
        *value = s_paramFailsafeMin;
        return true;
    }
    if (strcmp(name, "failsafe_max") == 0) {
        *value = s_paramFailsafeMax;
        return true;
    }
    if (strcmp(name, "failsafe_channel_rx2") == 0) {
        *value = s_paramFailsafeChannelRx2;
        return true;
    }
    if (strcmp(name, "failsafe_min_rx2") == 0) {
        *value = s_paramFailsafeMinRx2;
        return true;
    }
    if (strcmp(name, "failsafe_max_rx2") == 0) {
        *value = s_paramFailsafeMaxRx2;
        return true;
    }
    if (strcmp(name, "min_check") == 0) {
        *value = s_paramMinCheck;
        return true;
    }
    if (strcmp(name, "max_check") == 0) {
        *value = s_paramMaxCheck;
        return true;
    }
    if (strcmp(name, "rx_min_usec") == 0) {
        *value = s_paramRxMinUs;
        return true;
    }
    if (strcmp(name, "rx_max_usec") == 0) {
        *value = s_paramRxMaxUs;
        return true;
    }
    return false;
}

/*
 * The firmware always provides rxInputConfigGet(); the narrow host fixture
 * did not, so the rxrange path ran only on the board.  Standing it up here
 * with the same defaults exercises applyRxRange() under the validity tests.
 */
static rxInputConfig_t s_rxInput;

const rxInputConfig_t *rxInputConfigGet(void)
{
    return &s_rxInput;
}

static void resetRxInputConfig(void)
{
    memset(&s_rxInput, 0, sizeof(s_rxInput));
    for (uint8_t i = 0; i < RX_MAP_COUNT; i++) {
        s_rxInput.channelMap[i] = (uint8_t)(i + 1u);
    }
    for (uint8_t i = 0; i < RX_RANGE_CHANNEL_COUNT; i++) {
        s_rxInput.rxrangeMin[i] = 1000u;
        s_rxInput.rxrangeMax[i] = 2000u;
    }
}

static void makePortConfig(portConfig_t *cfg, portProvider_t provider,
                           uint8_t uart, bool invert)
{
    memset(cfg, 0, sizeof(*cfg));
    cfg->serialRxProvider = provider;
    cfg->serialRxUart = uart;
    cfg->serialRxInvert = invert;
    cfg->ports[uart].function = PORT_FUNCTION_SERIAL_RX;
    cfg->ports[uart].provider = provider;
    cfg->ports[uart].invertSupported = true;
}

static void makeDualPortConfig(portConfig_t *cfg, portProvider_t primary,
                               uint8_t primaryPort, portProvider_t backup,
                               uint8_t backupPort, uint8_t receiver2Type,
                               uint8_t rx2FailsafeChannel)
{
    memset(cfg, 0, sizeof(*cfg));
    cfg->serialRxProvider = primary;
    cfg->serialRxUart = primaryPort;
    cfg->ports[primaryPort].function = PORT_FUNCTION_SERIAL_RX;
    cfg->ports[primaryPort].provider = primary;
    cfg->ports[primaryPort].invertSupported = true;
    cfg->ports[backupPort].function = PORT_FUNCTION_SERIAL_RX;
    cfg->ports[backupPort].provider = backup;
    cfg->ports[backupPort].invertSupported = true;
    s_paramReceiver2Type = (int32_t)receiver2Type;
    s_paramProviderRx2 = (int32_t)backup;
    s_paramFailsafeChannelRx2 = (int32_t)rx2FailsafeChannel;
}

static int buildCrsfChannelFrame(const uint16_t raw[TEST_CHANNEL_COUNT],
                                 uint8_t *out);

static void fillRaw(uint16_t raw[TEST_CHANNEL_COUNT], uint16_t value)
{
    for (int channel = 0; channel < TEST_CHANNEL_COUNT; channel++) {
        raw[channel] = value;
    }
}

static void queueCrsfFrame(uint8_t port, uint16_t value)
{
    uint16_t raw[TEST_CHANNEL_COUNT];
    uint8_t frame[CRSF_FRAME_SIZE_MAX];
    int length;

    fillRaw(raw, value);
    length = buildCrsfChannelFrame(raw, frame);
    TEST_ASSERT_GREATER_THAN_INT(0, length);
    fakeUartQueueRx(port, frame, length);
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
    mockSerialPlatformReset();
    resetRxInputConfig();
    g_fcLogLast[0] = '\0';
    serialInit();
    fakeClockSetMs(0);
    s_paramReceiverType = RX_TYPE_SERIAL;
    s_paramReceiver2Type = 0;
    s_paramProviderRx2 = PORT_PROVIDER_CRSF;
    s_paramFailsafeChannel = 0;
    s_paramFailsafeMin = 0;
    s_paramFailsafeMax = 0;
    s_paramFailsafeChannelRx2 = 0;
    s_paramFailsafeMinRx2 = 0;
    s_paramFailsafeMaxRx2 = 0;
    s_paramMinCheck = 1100;
    s_paramMaxCheck = 1900;
    s_paramRxMinUs = 885;
    s_paramRxMaxUs = 2115;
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
        PORT_PROVIDER_JETIEXBUS,
    };

    for (size_t i = 0; i < sizeof(providers) / sizeof(providers[0]); i++) {
        for (uint8_t uart = 0; uart < 2u; uart++) {
            portConfig_t cfg;

            makePortConfig(&cfg, providers[i], uart, false);
            TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
        }
    }
}

void test_receiver_type_none_keeps_the_serial_backend_idle(void)
{
    portConfig_t cfg;

    s_paramReceiverType = RX_TYPE_NONE;
    makePortConfig(&cfg, PORT_PROVIDER_IBUS, 0u, false);
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());
    TEST_ASSERT_EQUAL_UINT8(RX_PROVIDER_NONE, rxGetRuntimeState()->provider);
    TEST_ASSERT_EQUAL_UINT8(0u, rxGetRuntimeState()->channelCount);
    TEST_ASSERT_FALSE(rxGetRuntimeState()->valid);
}

void test_invalid_provider_is_rejected(void)
{
    portConfig_t cfg;

    makePortConfig(&cfg, (portProvider_t)PORT_PROVIDER_COUNT, 0u, false);
    TEST_ASSERT_FALSE(rxApplyConfig(&cfg));
}

void test_lp_uart_port_is_accepted_as_serial_rx(void)
{
    portConfig_t cfg;

    makePortConfig(&cfg, PORT_PROVIDER_CRSF, 2u, false);
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(2u));
    TEST_ASSERT_EQUAL_UINT32(420000u, mockSerialPlatformBaud(2u));
}

void test_uart2_rx_opens_port_1_when_port_0_is_idle(void)
{
    portConfig_t cfg;

    /* Physical UART1 (port 0) is idle; physical UART2 (port 1) is the RX. */
    makePortConfig(&cfg, PORT_PROVIDER_CRSF, 1u, false);
    cfg.ports[0].function = PORT_FUNCTION_NONE;
    TEST_ASSERT_EQUAL_UINT8(1u, cfg.serialRxUart);
    TEST_ASSERT_EQUAL_UINT8(PORT_FUNCTION_NONE, cfg.ports[0].function);
    TEST_ASSERT_EQUAL_UINT8(PORT_FUNCTION_SERIAL_RX, cfg.ports[1].function);

    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());
    TEST_ASSERT_FALSE(mockSerialPlatformIsOpen(0u));
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(1u));
    TEST_ASSERT_EQUAL_UINT32(420000u, mockSerialPlatformBaud(1u));
}

void test_sbus_inversion_requires_platform_support(void)
{
    portConfig_t cfg;

    makePortConfig(&cfg, PORT_PROVIDER_SBUS, 0u, true);
    cfg.ports[0].invertSupported = false;
    TEST_ASSERT_FALSE(rxApplyConfig(&cfg));

    makePortConfig(&cfg, PORT_PROVIDER_SBUS, 0u, false);
    cfg.ports[0].invertSupported = false;
    TEST_ASSERT_FALSE(rxApplyConfig(&cfg));
}

void test_sbus_opens_inverted_8e2_at_100000(void)
{
    portConfig_t cfg;
    uartFrameFormat_t frame;

    makePortConfig(&cfg, PORT_PROVIDER_SBUS, 1u, false);
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(1u));
    TEST_ASSERT_EQUAL_UINT32(100000u, mockSerialPlatformBaud(1u));
    TEST_ASSERT_TRUE(mockSerialPlatformRxInvert(1u));
    frame = mockSerialPlatformFrame(1u);
    TEST_ASSERT_EQUAL_UINT8(HAL_UART_PARITY_EVEN, frame.parity);
    TEST_ASSERT_EQUAL_UINT8(HAL_UART_STOP_BITS_2, frame.stopBits);
}

void test_crsf_and_ibus_open_at_provider_baud(void)
{
    portConfig_t cfg;

    makePortConfig(&cfg, PORT_PROVIDER_CRSF, 0u, false);
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());
    TEST_ASSERT_EQUAL_UINT32(420000u, mockSerialPlatformBaud(0u));
    TEST_ASSERT_FALSE(mockSerialPlatformIsOpen(1u));

    makePortConfig(&cfg, PORT_PROVIDER_IBUS, 1u, false);
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());
    TEST_ASSERT_FALSE(mockSerialPlatformIsOpen(0u));
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(1u));
    TEST_ASSERT_EQUAL_UINT32(115200u, mockSerialPlatformBaud(1u));
}

void test_provider_swap_same_port_then_other_port(void)
{
    portConfig_t cfg;

    makePortConfig(&cfg, PORT_PROVIDER_CRSF, 0u, false);
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(0u));
    TEST_ASSERT_EQUAL_UINT32(420000u, mockSerialPlatformBaud(0u));

    makePortConfig(&cfg, PORT_PROVIDER_SBUS, 0u, false);
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(0u));
    TEST_ASSERT_EQUAL_UINT32(100000u, mockSerialPlatformBaud(0u));
    TEST_ASSERT_TRUE(mockSerialPlatformRxInvert(0u));

    makePortConfig(&cfg, PORT_PROVIDER_IBUS, 1u, false);
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());
    TEST_ASSERT_FALSE(mockSerialPlatformIsOpen(0u));
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(1u));
    TEST_ASSERT_EQUAL_UINT32(115200u, mockSerialPlatformBaud(1u));
}

void test_rx_port_occupied_by_msp_is_refused(void)
{
    portConfig_t cfg;
    uartFrameFormat_t frame = { HAL_UART_DATA_BITS_8, HAL_UART_PARITY_NONE,
                                HAL_UART_STOP_BITS_1 };

    TEST_ASSERT_TRUE(serialOpen(1u, PORT_FUNCTION_MSP, 115200u, frame, false,
                                false, SERIAL_COMM_FULL_DUPLEX, NULL));
    makePortConfig(&cfg, PORT_PROVIDER_CRSF, 1u, false);
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_FALSE(rxInit());
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_MSP, serialFindUsage(1u)->function);

    serialClose(1u);
    TEST_ASSERT_TRUE(rxInit());
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_SERIAL_RX,
                          serialFindUsage(1u)->function);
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

    /* CRSF wire order is A,E,T,R, so the matching map names raw slots
     * AETR.  The canonical result is A,E,R,T. */
    s_rxInput.channelMap[2] = 4; /* yaw <- raw slot 4 */
    s_rxInput.channelMap[3] = 3; /* throttle <- raw slot 3 */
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
    TEST_ASSERT_EQUAL_UINT16(1000, channels->channel[0].data);
    TEST_ASSERT_EQUAL_UINT16(1500, channels->channel[1].data);
    TEST_ASSERT_EQUAL_UINT16(1000, channels->channel[2].data); /* yaw from raw 4 */
    TEST_ASSERT_EQUAL_UINT16(2000, channels->channel[3].data); /* throttle from raw 3 */
    TEST_ASSERT_EQUAL_UINT16(2000, channels->channel[4].data);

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

    /* No valid frame yet: iNav publishes the centred default, not 0. */
    TEST_ASSERT_EQUAL_UINT16(1500, rxGetChannelValue(0u));
    TEST_ASSERT_EQUAL_UINT16(1500, rxGetChannelValue(TEST_CHANNEL_COUNT));
    TEST_ASSERT_EQUAL_UINT16(1500, rxGetChannelValue(200u));

    for (int i = 0; i < TEST_CHANNEL_COUNT; i++) {
        raw[i] = 1811u; /* CRSF raw maximum maps to 2000 us */
    }
    selectProvider(PORT_PROVIDER_CRSF, 0u);
    length = buildCrsfChannelFrame(raw, frame);
    fakeUartQueueRx(0u, frame, length);
    rxProcess();

    TEST_ASSERT_EQUAL_UINT16(2000, rxGetChannelValue(0u));
    TEST_ASSERT_EQUAL_UINT16(2000, rxGetChannelValue(15u));
    /* Index beyond the published count has no history: centred default. */
    TEST_ASSERT_EQUAL_UINT16(1500, rxGetChannelValue(16u));
}

void test_failsafe_hooks_follow_aggregation(void)
{
    uint16_t raw[TEST_CHANNEL_COUNT];
    uint8_t frame[CRSF_FRAME_SIZE_MAX];
    int length;

    failsafeInit();
    failsafeReset();
    failsafeStartMonitoring();
    fakeClockSetMs(1000u);

    fillRaw(raw, 1200u);
    selectProvider(PORT_PROVIDER_CRSF, 0u);
    length = buildCrsfChannelFrame(raw, frame);
    fakeUartQueueRx(0u, frame, length);
    rxProcess();
    TEST_ASSERT_TRUE(failsafeIsReceivingRxData());

    /* No new frame past the signal timeout: the aggregation calls Failed once
     * and the service leaves FAILSAFE_RXLINK_UP after the failure period. */
    fakeClockSetMs(2000u);
    rxProcess();
    TEST_ASSERT_FALSE(failsafeIsReceivingRxData());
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

void test_aux_index_maps_past_aert(void)
{
    TEST_ASSERT_EQUAL_UINT8(4, NON_AUX_CHANNEL_COUNT);
}

void test_channel_map_permutes_receiver_inputs(void)
{
    uint16_t raw[TEST_CHANNEL_COUNT];
    uint8_t frame[CRSF_FRAME_SIZE_MAX];
    int length;

    /* AERT map: yaw<-raw slot 4, throttle<-raw slot 3, roll/pitch swapped. */
    s_rxInput.channelMap[0] = 2;
    s_rxInput.channelMap[1] = 1;
    s_rxInput.channelMap[2] = 4;
    s_rxInput.channelMap[3] = 3;

    fillRaw(raw, 991u); /* 1500 us */
    raw[0] = 172u;      /* 1000 us on physical channel 1 */
    raw[1] = 1811u;     /* 2000 us on physical channel 2 */
    raw[2] = 991u;      /* 1500 us on physical channel 3 */
    raw[3] = 1811u;     /* 2000 us on physical channel 4 */

    selectProvider(PORT_PROVIDER_CRSF, 0u);
    length = buildCrsfChannelFrame(raw, frame);
    TEST_ASSERT_GREATER_THAN_INT(0, length);
    fakeUartQueueRx(0u, frame, length);
    rxProcess();

    const rcChannels_t *channels = rxGetChannels();

    TEST_ASSERT_TRUE(channels->valid);
    TEST_ASSERT_EQUAL_UINT16(2000, channels->channel[0].data);
    TEST_ASSERT_EQUAL_UINT16(1000, channels->channel[1].data);
    TEST_ASSERT_EQUAL_UINT16(2000, channels->channel[2].data);
    TEST_ASSERT_EQUAL_UINT16(1500, channels->channel[3].data);
}


/* The map is a pure permutation of raw slots over canonical A,E,R,T. */
void test_channel_map_supports_arbitrary_aert_permutations(void)
{
    static const struct {
        const char *name;
        uint8_t map[4];
    } cases[] = {
        { "AETR", { 1, 2, 4, 3 } },
        { "ATER", { 1, 3, 4, 2 } },
        { "ARTE", { 1, 4, 2, 3 } },
        { "TEAR", { 3, 2, 4, 1 } },
    };
    uint16_t raw[TEST_CHANNEL_COUNT];
    uint8_t frame[CRSF_FRAME_SIZE_MAX];
    uint16_t rawUs[4];
    int length;

    fillRaw(raw, 991u);
    raw[0] = 200u;
    raw[1] = 400u;
    raw[2] = 600u;
    raw[3] = 800u;

    resetRxInputConfig();
    selectProvider(PORT_PROVIDER_CRSF, 0u);
    length = buildCrsfChannelFrame(raw, frame);
    TEST_ASSERT_GREATER_THAN_INT(0, length);
    fakeUartQueueRx(0u, frame, length);
    rxProcess();
    for (uint8_t i = 0; i < 4; i++) {
        rawUs[i] = rxGetChannelValue(i);
    }
    TEST_ASSERT_TRUE(rawUs[0] < rawUs[1] && rawUs[1] < rawUs[2] &&
                     rawUs[2] < rawUs[3]);

    for (size_t c = 0; c < sizeof(cases) / sizeof(cases[0]); c++) {
        resetRxInputConfig();
        for (uint8_t i = 0; i < 4; i++) {
            s_rxInput.channelMap[i] = cases[c].map[i];
        }
        fakeUartQueueRx(0u, frame, length);
        rxProcess();

        TEST_ASSERT_EQUAL_UINT16(
            rawUs[cases[c].map[RC_CHANNEL_THROTTLE] - 1u],
            rxGetChannelValue(RC_CHANNEL_THROTTLE));
    }
}

void test_two_crsf_instances_bind_by_ascending_port_and_take_over(void)
{
    portConfig_t cfg;

    makeDualPortConfig(&cfg, PORT_PROVIDER_CRSF, 0u, PORT_PROVIDER_CRSF, 1u,
                       1u, 0u);
    cfg.serialRxUart = 1u;
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(0u));
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(1u));
    TEST_ASSERT_EQUAL_UINT32(420000u, mockSerialPlatformBaud(0u));
    TEST_ASSERT_EQUAL_UINT32(420000u, mockSerialPlatformBaud(1u));
    TEST_ASSERT_EQUAL_UINT8(0u, rxGetRuntimeState()->activeInstance);

    fakeClockSetMs(0u);
    queueCrsfFrame(0u, 172u);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT16(1000u, rxGetChannelValue(0u));
    TEST_ASSERT_EQUAL_UINT8(0u, rxGetRuntimeState()->activeInstance);

    fakeClockSetMs(100u);
    queueCrsfFrame(1u, 1811u);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT16(1000u, rxGetChannelValue(0u));
    TEST_ASSERT_EQUAL_UINT8(0u, rxGetRuntimeState()->activeInstance);

    fakeClockSetMs(150u);
    queueCrsfFrame(1u, 1811u);
    rxProcess();
    TEST_ASSERT_FALSE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT16(1000u, rxGetChannelValue(0u));

    fakeClockSetMs(250u);
    queueCrsfFrame(1u, 1811u);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT16(2000u, rxGetChannelValue(0u));
    TEST_ASSERT_EQUAL_UINT8(1u, rxGetRuntimeState()->activeInstance);

    fakeClockSetMs(300u);
    queueCrsfFrame(0u, 172u);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT16(1000u, rxGetChannelValue(0u));
    TEST_ASSERT_EQUAL_UINT8(0u, rxGetRuntimeState()->activeInstance);

    fakeClockSetMs(550u);
    queueCrsfFrame(1u, 1811u);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT16(2000u, rxGetChannelValue(0u));
    TEST_ASSERT_EQUAL_UINT8(1u, rxGetRuntimeState()->activeInstance);
}

void test_receiver2_type_gates_the_second_instance(void)
{
    portConfig_t cfg;

    makeDualPortConfig(&cfg, PORT_PROVIDER_CRSF, 0u, PORT_PROVIDER_CRSF, 1u,
                       0u, 0u);
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(0u));
    TEST_ASSERT_FALSE(mockSerialPlatformIsOpen(1u));

    s_paramReceiver2Type = 1;
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(0u));
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(1u));
}

void test_backup_requires_a_second_serial_rx_port(void)
{
    portConfig_t cfg;

    makePortConfig(&cfg, PORT_PROVIDER_CRSF, 0u, false);
    s_paramReceiver2Type = 1;
    s_paramProviderRx2 = PORT_PROVIDER_CRSF;
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(0u));
    TEST_ASSERT_FALSE(mockSerialPlatformIsOpen(1u));
}

void test_backup_provider_controls_rate_and_frame(void)
{
    portConfig_t cfg;
    uartFrameFormat_t frame;

    makeDualPortConfig(&cfg, PORT_PROVIDER_CRSF, 0u, PORT_PROVIDER_SBUS, 1u,
                       1u, 0u);
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(0u));
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(1u));
    TEST_ASSERT_EQUAL_UINT32(420000u, mockSerialPlatformBaud(0u));
    TEST_ASSERT_FALSE(mockSerialPlatformRxInvert(0u));
    TEST_ASSERT_EQUAL_UINT32(100000u, mockSerialPlatformBaud(1u));
    TEST_ASSERT_TRUE(mockSerialPlatformRxInvert(1u));
    frame = mockSerialPlatformFrame(1u);
    TEST_ASSERT_EQUAL_UINT8(HAL_UART_PARITY_EVEN, frame.parity);
    TEST_ASSERT_EQUAL_UINT8(HAL_UART_STOP_BITS_2, frame.stopBits);
}

void test_invalid_backup_provider_keeps_primary_running(void)
{
    portConfig_t cfg;

    makeDualPortConfig(&cfg, PORT_PROVIDER_CRSF, 0u, PORT_PROVIDER_CRSF, 1u,
                       1u, 0u);
    s_paramProviderRx2 = PORT_PROVIDER_COUNT;
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(0u));
    TEST_ASSERT_FALSE(mockSerialPlatformIsOpen(1u));
}

void test_failsafe_channel_default_window_keeps_backup_eligible(void)
{
    portConfig_t cfg;

    makeDualPortConfig(&cfg, PORT_PROVIDER_CRSF, 0u, PORT_PROVIDER_CRSF, 1u,
                       1u, 1u);
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());

    fakeClockSetMs(0u);
    queueCrsfFrame(0u, 172u);
    rxProcess();

    fakeClockSetMs(250u);
    queueCrsfFrame(1u, 1811u);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT16(2000u, rxGetChannelValue(0u));
    TEST_ASSERT_EQUAL_UINT8(1u, rxGetRuntimeState()->activeInstance);
}

/*
 * The fork indexes rcStaging[] with the configured channel directly, so
 * failsafe_channel is zero-based and channel 0 is a real selector, not a
 * "disabled" sentinel.  The window only becomes active when min/max are set.
 * Channel 2 holds 1500 us here while channel 3 stays at 1000 us, so a
 * one-based lookup would read the wrong channel and accept the instance.
 */
void test_primary_failsafe_window_uses_zero_based_channel(void)
{
    portConfig_t cfg;
    uint16_t raw[TEST_CHANNEL_COUNT];
    uint8_t frame[CRSF_FRAME_SIZE_MAX];
    int length;

    makePortConfig(&cfg, PORT_PROVIDER_CRSF, 0u, false);
    s_paramFailsafeChannel = 2;
    s_paramFailsafeMin = 1400;
    s_paramFailsafeMax = 1600;
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());

    fillRaw(raw, 172u);
    raw[2] = 991u; /* channel 2 = 1500 us, inside the failsafe window */
    fakeClockSetMs(0u);
    length = buildCrsfChannelFrame(raw, frame);
    fakeUartQueueRx(0u, frame, length);
    rxProcess();
    TEST_ASSERT_FALSE(rxGetChannels()->valid);

    fillRaw(raw, 991u);
    raw[2] = 172u; /* channel 2 = 1000 us, outside the window */
    fakeClockSetMs(100u);
    length = buildCrsfChannelFrame(raw, frame);
    fakeUartQueueRx(0u, frame, length);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT8(0u, rxGetRuntimeState()->activeInstance);
}

/* Channel 0 is a usable selector: only a 0/0 window is inert. */
void test_primary_failsafe_channel_zero_is_evaluated(void)
{
    portConfig_t cfg;
    uint16_t raw[TEST_CHANNEL_COUNT];
    uint8_t frame[CRSF_FRAME_SIZE_MAX];
    int length;

    makePortConfig(&cfg, PORT_PROVIDER_CRSF, 0u, false);
    s_paramFailsafeChannel = 0;
    s_paramFailsafeMin = 1400;
    s_paramFailsafeMax = 1600;
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());

    fillRaw(raw, 172u);
    raw[0] = 991u; /* channel 0 = 1500 us, inside the window */
    fakeClockSetMs(0u);
    length = buildCrsfChannelFrame(raw, frame);
    fakeUartQueueRx(0u, frame, length);
    rxProcess();
    TEST_ASSERT_FALSE(rxGetChannels()->valid);

    fillRaw(raw, 991u);
    raw[0] = 172u; /* channel 0 = 1000 us, outside the window */
    fakeClockSetMs(100u);
    length = buildCrsfChannelFrame(raw, frame);
    fakeUartQueueRx(0u, frame, length);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);
}

/* iNav's defaults keep min/max at zero, which leaves the window inert. */
void test_primary_failsafe_zero_window_is_inert(void)
{
    portConfig_t cfg;
    uint16_t raw[TEST_CHANNEL_COUNT];
    uint8_t frame[CRSF_FRAME_SIZE_MAX];
    int length;

    makePortConfig(&cfg, PORT_PROVIDER_CRSF, 0u, false);
    s_paramFailsafeChannel = 3;
    s_paramFailsafeMin = 0;
    s_paramFailsafeMax = 0;
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());

    fillRaw(raw, 991u); /* channel 3 = 1500 us */
    fakeClockSetMs(0u);
    length = buildCrsfChannelFrame(raw, frame);
    fakeUartQueueRx(0u, frame, length);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT16(1500u, rxGetChannelValue(3u));
}

/*
 * The back-up reads failsafe_channel_rx2/failsafe_min_rx2/failsafe_max_rx2,
 * not the primary window.  Its channel 5 sits inside its own 1400..1600 band
 * at t=250 ms, so it must not take over; moving it outside the band at
 * t=550 ms makes it eligible again.
 */
void test_backup_rx2_failsafe_window_uses_own_channel_and_bounds(void)
{
    portConfig_t cfg;
    uint16_t raw[TEST_CHANNEL_COUNT];
    uint8_t frame[CRSF_FRAME_SIZE_MAX];
    int length;

    makeDualPortConfig(&cfg, PORT_PROVIDER_CRSF, 0u, PORT_PROVIDER_CRSF, 1u,
                       1u, 5u);
    s_paramFailsafeChannel = 0;
    s_paramFailsafeMin = 0;
    s_paramFailsafeMax = 0;
    s_paramFailsafeMinRx2 = 1400;
    s_paramFailsafeMaxRx2 = 1600;
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());

    fakeClockSetMs(0u);
    queueCrsfFrame(0u, 991u);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT8(0u, rxGetRuntimeState()->activeInstance);

    fillRaw(raw, 991u);
    raw[5] = 991u; /* channel 5 = 1500 us, inside the rx2 window */
    fakeClockSetMs(250u);
    length = buildCrsfChannelFrame(raw, frame);
    fakeUartQueueRx(1u, frame, length);
    rxProcess();
    TEST_ASSERT_FALSE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT8(0u, rxGetRuntimeState()->activeInstance);

    fillRaw(raw, 991u);
    raw[5] = 172u; /* channel 5 = 1000 us, outside the rx2 window */
    fakeClockSetMs(550u);
    length = buildCrsfChannelFrame(raw, frame);
    fakeUartQueueRx(1u, frame, length);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT8(1u, rxGetRuntimeState()->activeInstance);
}

static void test_mincheck_reads_min_check_and_follows_updates(void)
{
    TEST_ASSERT_EQUAL_UINT16(1100, rxConfigMincheck());
    TEST_ASSERT_EQUAL_UINT16(1900, rxConfigMaxcheck());
    TEST_ASSERT_EQUAL_UINT16(885, rxConfigMinUs());
    TEST_ASSERT_EQUAL_UINT16(2115, rxConfigMaxUs());
    rxConfigSetMincheck(1200);
    rxConfigSetMaxcheck(1800);
    rxConfigSetMinUs(950);
    rxConfigSetMaxUs(2050);
    TEST_ASSERT_EQUAL_UINT16(1200, rxConfigMincheck());
    TEST_ASSERT_EQUAL_UINT16(1800, rxConfigMaxcheck());
    TEST_ASSERT_EQUAL_UINT16(950, rxConfigMinUs());
    TEST_ASSERT_EQUAL_UINT16(2050, rxConfigMaxUs());
    TEST_ASSERT_TRUE(rxApplyConfig(NULL));
    TEST_ASSERT_EQUAL_UINT16(1100, rxConfigMincheck());
    TEST_ASSERT_EQUAL_UINT16(1900, rxConfigMaxcheck());
    TEST_ASSERT_EQUAL_UINT16(885, rxConfigMinUs());
    TEST_ASSERT_EQUAL_UINT16(2115, rxConfigMaxUs());
}

static void test_min_check_parameter_drives_mincheck(void)
{
    s_paramMinCheck = 1250;
    TEST_ASSERT_TRUE(rxApplyConfig(NULL));
    TEST_ASSERT_EQUAL_UINT16(1250, rxConfigMincheck());
    TEST_ASSERT_EQUAL_UINT16(885, rxConfigMinUs());
    TEST_ASSERT_EQUAL_UINT16(2115, rxConfigMaxUs());
}

static void test_min_check_does_not_change_the_pulse_window(void)
{
    uint16_t raw[TEST_CHANNEL_COUNT];
    uint8_t frame[CRSF_FRAME_SIZE_MAX];
    int length;

    selectProvider(PORT_PROVIDER_CRSF, 0u);
    s_paramMinCheck = 1200;
    s_paramRxMinUs = 885;
    TEST_ASSERT_TRUE(rxApplyConfig(NULL));

    /* 1100 us is inside rx_min_usec..rx_max_usec (885..2115), so it is a
     * valid pulse even though it is below min_check. */
    fillRaw(raw, 991u);
    raw[0] = 336u; /* 1100 us */
    fakeClockSetMs(0u);
    length = buildCrsfChannelFrame(raw, frame);
    fakeUartQueueRx(0u, frame, length);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT16(1100u, rxGetChannelValue(0u));
}

/*
 * A pulse below rx_min_usec is not a usable flight pulse.  iNav holds the
 * last good value for MAX_INVALID_RX_PULSE_TIME (300 ms, rx.c:237-240,715-725)
 * and only then marks the receiver invalid.  A later valid pulse recovers.
 * This uses the low bound only, so it exercises the generic receiver path and
 * not a protocol-specific rule.
 */
void test_invalid_low_flight_pulse_is_held_then_expires_and_recovers(void)
{
    uint16_t raw[TEST_CHANNEL_COUNT];
    uint8_t frame[CRSF_FRAME_SIZE_MAX];
    int length;

    selectProvider(PORT_PROVIDER_CRSF, 0u);
    rxConfigSetMinUs(1200);

    fillRaw(raw, 991u); /* 1500 us */
    fakeClockSetMs(0u);
    length = buildCrsfChannelFrame(raw, frame);
    TEST_ASSERT_GREATER_THAN_INT(0, length);
    fakeUartQueueRx(0u, frame, length);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT16(1500u, rxGetChannelValue(0u));

    /* ch0 falls to 1000 us, below the 1200 us bound; the last good pulse is
     * held and the receiver stays valid inside the 300 ms window. */
    fillRaw(raw, 991u);
    raw[0] = 172u; /* 1000 us */
    fakeClockSetMs(100u);
    length = buildCrsfChannelFrame(raw, frame);
    fakeUartQueueRx(0u, frame, length);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT16(1500u, rxGetChannelValue(0u));

    fillRaw(raw, 991u);
    raw[0] = 172u;
    fakeClockSetMs(250u);
    length = buildCrsfChannelFrame(raw, frame);
    fakeUartQueueRx(0u, frame, length);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT16(1500u, rxGetChannelValue(0u));

    /* Past the last valid pulse at t=0 plus 300 ms. */
    fillRaw(raw, 991u);
    raw[0] = 172u;
    fakeClockSetMs(301u);
    length = buildCrsfChannelFrame(raw, frame);
    fakeUartQueueRx(0u, frame, length);
    rxProcess();
    TEST_ASSERT_FALSE(rxGetChannels()->valid);
    TEST_ASSERT_FALSE(rxGetRuntimeState()->valid);

    /* Recovery: one valid frame restores the flight channels. */
    fillRaw(raw, 991u);
    raw[0] = 664u; /* 1300 us */
    fakeClockSetMs(302u);
    length = buildCrsfChannelFrame(raw, frame);
    fakeUartQueueRx(0u, frame, length);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT16(1300u, rxGetChannelValue(0u));
}

/*
 * The upper bound is a configured limit like the lower one: a pulse above
 * rx_max_usec is held, then invalidates the flight channels after 300 ms.
 */
void test_invalid_high_flight_pulse_is_held_then_expires(void)
{
    uint16_t raw[TEST_CHANNEL_COUNT];
    uint8_t frame[CRSF_FRAME_SIZE_MAX];
    int length;

    selectProvider(PORT_PROVIDER_CRSF, 0u);
    rxConfigSetMaxUs(1800);

    fillRaw(raw, 991u); /* 1500 us */
    fakeClockSetMs(0u);
    length = buildCrsfChannelFrame(raw, frame);
    fakeUartQueueRx(0u, frame, length);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);

    fillRaw(raw, 991u);
    raw[2] = 1811u; /* 2000 us, above the 1800 us bound */
    fakeClockSetMs(100u);
    length = buildCrsfChannelFrame(raw, frame);
    fakeUartQueueRx(0u, frame, length);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT16(1500u, rxGetChannelValue(2u));

    fakeClockSetMs(301u);
    length = buildCrsfChannelFrame(raw, frame);
    fakeUartQueueRx(0u, frame, length);
    rxProcess();
    TEST_ASSERT_FALSE(rxGetChannels()->valid);
}

/*
 * Auxiliary channels hold their last good value as well, but an invalid or
 * expired auxiliary pulse must never invalidate the four flight channels.
 */
void test_invalid_aux_pulse_does_not_invalidate_flight_channels(void)
{
    uint16_t raw[TEST_CHANNEL_COUNT];
    uint8_t frame[CRSF_FRAME_SIZE_MAX];
    int length;

    selectProvider(PORT_PROVIDER_CRSF, 0u);
    rxConfigSetMinUs(1200);

    fillRaw(raw, 991u); /* 1500 us on canonical/aux channels */
    fakeClockSetMs(0u);
    length = buildCrsfChannelFrame(raw, frame);
    fakeUartQueueRx(0u, frame, length);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT16(1500u, rxGetChannelValue(4u));

    /* Flight channel still updates; the invalid aux pulse is held. */
    fillRaw(raw, 991u);
    raw[0] = 664u;  /* 1300 us, valid */
    raw[4] = 172u;  /* 1000 us, below the aux validity bound */
    fakeClockSetMs(100u);
    length = buildCrsfChannelFrame(raw, frame);
    fakeUartQueueRx(0u, frame, length);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT16(1300u, rxGetChannelValue(0u));
    TEST_ASSERT_EQUAL_UINT16(1500u, rxGetChannelValue(4u));

    /* Past the aux pulse's own 300 ms expiry it is still not a flight
     * channel, so the receiver stays valid. */
    fillRaw(raw, 991u);
    raw[4] = 172u;
    fakeClockSetMs(350u);
    length = buildCrsfChannelFrame(raw, frame);
    fakeUartQueueRx(0u, frame, length);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT16(1500u, rxGetChannelValue(4u));
}

/*
 * CRSF wire 0/2047 expand to 828/2236 us, outside the default pulse window.
 * The provider must not saturate them to 1000/2000, so the flight channel
 * holds, then expires after 300 ms, then recovers.
 */
void test_crsf_out_of_range_flight_pulse_is_held_then_expires(void)
{
    uint16_t raw[TEST_CHANNEL_COUNT];
    uint8_t frame[CRSF_FRAME_SIZE_MAX];
    int length;

    selectProvider(PORT_PROVIDER_CRSF, 0u);

    fillRaw(raw, 991u);
    fakeClockSetMs(0u);
    length = buildCrsfChannelFrame(raw, frame);
    fakeUartQueueRx(0u, frame, length);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT16(1500u, rxGetChannelValue(0u));

    fillRaw(raw, 991u);
    raw[0] = 2047u;
    raw[1] = 0u;
    fakeClockSetMs(100u);
    length = buildCrsfChannelFrame(raw, frame);
    fakeUartQueueRx(0u, frame, length);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT16(1500u, rxGetChannelValue(0u));
    TEST_ASSERT_EQUAL_UINT16(1500u, rxGetChannelValue(1u));

    fakeClockSetMs(250u);
    length = buildCrsfChannelFrame(raw, frame);
    fakeUartQueueRx(0u, frame, length);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);

    fakeClockSetMs(301u);
    length = buildCrsfChannelFrame(raw, frame);
    fakeUartQueueRx(0u, frame, length);
    rxProcess();
    TEST_ASSERT_FALSE(rxGetChannels()->valid);

    fillRaw(raw, 991u);
    fakeClockSetMs(302u);
    length = buildCrsfChannelFrame(raw, frame);
    fakeUartQueueRx(0u, frame, length);
    rxProcess();
    TEST_ASSERT_TRUE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT16(1500u, rxGetChannelValue(0u));
}

void test_valid_flight_pulses_stay_valid_at_default_bounds(void)
{
    uint16_t raw[TEST_CHANNEL_COUNT];
    uint8_t frame[CRSF_FRAME_SIZE_MAX];
    int length;

    selectProvider(PORT_PROVIDER_CRSF, 0u);

    fillRaw(raw, 991u);
    raw[0] = 172u;  /* 1000 us, above the 885 us minimum */
    raw[1] = 1811u; /* 2000 us, below the 2115 us maximum */
    fakeClockSetMs(0u);
    length = buildCrsfChannelFrame(raw, frame);
    fakeUartQueueRx(0u, frame, length);
    rxProcess();

    TEST_ASSERT_TRUE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT16(1000u, rxGetChannelValue(0u));
    TEST_ASSERT_EQUAL_UINT16(2000u, rxGetChannelValue(1u));
    TEST_ASSERT_EQUAL_UINT16(1500u, rxGetChannelValue(2u));
}

void test_crsf_instances_do_not_share_parser_state(void)
{
    portConfig_t cfg;
    uint16_t raw[TEST_CHANNEL_COUNT];
    uint8_t frame[CRSF_FRAME_SIZE_MAX];
    int length;

    makeDualPortConfig(&cfg, PORT_PROVIDER_CRSF, 0u, PORT_PROVIDER_CRSF, 1u,
                       1u, 0u);
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());

    fillRaw(raw, 172u);
    length = buildCrsfChannelFrame(raw, frame);
    TEST_ASSERT_GREATER_THAN_INT(8, length);
    fakeUartQueueRx(0u, frame, 8);

    fillRaw(raw, 1811u);
    length = buildCrsfChannelFrame(raw, frame);
    TEST_ASSERT_GREATER_THAN_INT(0, length);
    fakeUartQueueRx(1u, frame, length);

    fakeClockSetMs(0u);
    rxProcess();

    TEST_ASSERT_TRUE(rxGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT16(2000u, rxGetChannelValue(0u));
    TEST_ASSERT_EQUAL_UINT8(1u, rxGetRuntimeState()->activeInstance);
}

void test_jetiexbus_opens_125000_half_duplex_without_inversion(void)
{
    portConfig_t cfg;
    uartFrameFormat_t frame;

    makePortConfig(&cfg, PORT_PROVIDER_JETIEXBUS, 0u, false);
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(0u));
    TEST_ASSERT_EQUAL_UINT32(125000u, mockSerialPlatformBaud(0u));
    TEST_ASSERT_FALSE(mockSerialPlatformRxInvert(0u));
    TEST_ASSERT_EQUAL_INT(SERIAL_COMM_HALF_DUPLEX,
                          mockSerialPlatformCommMode(0u));
    frame = mockSerialPlatformFrame(0u);
    TEST_ASSERT_EQUAL_UINT8(HAL_UART_DATA_BITS_8, frame.dataBits);
    TEST_ASSERT_EQUAL_UINT8(HAL_UART_PARITY_NONE, frame.parity);
    TEST_ASSERT_EQUAL_UINT8(HAL_UART_STOP_BITS_1, frame.stopBits);
}

void test_jetiexbus_rx2_provider_is_rejected_and_keeps_single_rx(void)
{
    portConfig_t cfg;

    makeDualPortConfig(&cfg, PORT_PROVIDER_CRSF, 0u, PORT_PROVIDER_JETIEXBUS,
                       1u, 1u, 0u);
    g_fcLogLast[0] = '\0';
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_NOT_NULL(strstr(g_fcLogLast, "RX2 config rejected"));
    TEST_ASSERT_NOT_NULL(strstr(g_fcLogLast, "JETIEXBUS"));
    TEST_ASSERT_TRUE(rxInit());
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(0u));
    TEST_ASSERT_FALSE(mockSerialPlatformIsOpen(1u));
}

void test_jetiexbus_primary_accepts_a_different_backup_provider(void)
{
    portConfig_t cfg;

    makeDualPortConfig(&cfg, PORT_PROVIDER_JETIEXBUS, 0u, PORT_PROVIDER_CRSF,
                       1u, 1u, 0u);
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(0u));
    TEST_ASSERT_EQUAL_UINT32(125000u, mockSerialPlatformBaud(0u));
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(1u));
    TEST_ASSERT_EQUAL_UINT32(420000u, mockSerialPlatformBaud(1u));
    TEST_ASSERT_FALSE(mockSerialPlatformRxInvert(1u));
}

void test_crsf_primary_and_ibus_backup_use_their_own_rate(void)
{
    portConfig_t cfg;

    makeDualPortConfig(&cfg, PORT_PROVIDER_CRSF, 0u, PORT_PROVIDER_IBUS, 1u,
                       1u, 0u);
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(0u));
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(1u));
    TEST_ASSERT_EQUAL_UINT32(420000u, mockSerialPlatformBaud(0u));
    TEST_ASSERT_EQUAL_UINT32(115200u, mockSerialPlatformBaud(1u));
    TEST_ASSERT_FALSE(mockSerialPlatformRxInvert(0u));
    TEST_ASSERT_FALSE(mockSerialPlatformRxInvert(1u));
}

void test_dropping_the_receiver_keeps_a_rebound_msp_port_open(void)
{
    portConfig_t cfg;
    uartFrameFormat_t frame = { HAL_UART_DATA_BITS_8, HAL_UART_PARITY_NONE,
                                HAL_UART_STOP_BITS_1 };

    makePortConfig(&cfg, PORT_PROVIDER_CRSF, 1u, false);
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(1u));

    serialClose(1u);
    TEST_ASSERT_TRUE(serialOpen(1u, PORT_FUNCTION_MSP, 115200u, frame, false,
                                false, SERIAL_COMM_FULL_DUPLEX, NULL));

    s_paramReceiverType = RX_TYPE_NONE;
    memset(&cfg, 0, sizeof(cfg));
    TEST_ASSERT_TRUE(rxApplyConfig(&cfg));
    TEST_ASSERT_TRUE(rxInit());
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_MSP, serialFindUsage(1u)->function);
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(1u));
    TEST_ASSERT_EQUAL_UINT32(115200u, mockSerialPlatformBaud(1u));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_all_providers_are_accepted_on_both_business_ports);
    RUN_TEST(test_mincheck_reads_min_check_and_follows_updates);
    RUN_TEST(test_min_check_parameter_drives_mincheck);
    RUN_TEST(test_min_check_does_not_change_the_pulse_window);
    RUN_TEST(test_valid_flight_pulses_stay_valid_at_default_bounds);
    RUN_TEST(test_invalid_low_flight_pulse_is_held_then_expires_and_recovers);
    RUN_TEST(test_invalid_high_flight_pulse_is_held_then_expires);
    RUN_TEST(test_invalid_aux_pulse_does_not_invalidate_flight_channels);
    RUN_TEST(test_crsf_out_of_range_flight_pulse_is_held_then_expires);
    RUN_TEST(test_receiver_type_none_keeps_the_serial_backend_idle);
    RUN_TEST(test_invalid_provider_is_rejected);
    RUN_TEST(test_lp_uart_port_is_accepted_as_serial_rx);
    RUN_TEST(test_uart2_rx_opens_port_1_when_port_0_is_idle);
    RUN_TEST(test_sbus_inversion_requires_platform_support);
    RUN_TEST(test_sbus_opens_inverted_8e2_at_100000);
    RUN_TEST(test_provider_swap_same_port_then_other_port);
    RUN_TEST(test_rx_port_occupied_by_msp_is_refused);
    RUN_TEST(test_crsf_and_ibus_open_at_provider_baud);
    RUN_TEST(test_crsf_frame_unpacks_sixteen_channels);
    RUN_TEST(test_crsf_link_statistics_sets_quality);
    RUN_TEST(test_channel_value_clamps_and_reports_missing_channels);
    RUN_TEST(test_failsafe_hooks_follow_aggregation);
    RUN_TEST(test_provider_switch_replaces_decoder_at_runtime);
    RUN_TEST(test_aux_index_maps_past_aert);
    RUN_TEST(test_channel_map_permutes_receiver_inputs);
    RUN_TEST(test_channel_map_supports_arbitrary_aert_permutations);
    RUN_TEST(test_two_crsf_instances_bind_by_ascending_port_and_take_over);
    RUN_TEST(test_crsf_instances_do_not_share_parser_state);
    RUN_TEST(test_receiver2_type_gates_the_second_instance);
    RUN_TEST(test_backup_requires_a_second_serial_rx_port);
    RUN_TEST(test_backup_provider_controls_rate_and_frame);
    RUN_TEST(test_invalid_backup_provider_keeps_primary_running);
    RUN_TEST(test_failsafe_channel_default_window_keeps_backup_eligible);
    RUN_TEST(test_primary_failsafe_window_uses_zero_based_channel);
    RUN_TEST(test_primary_failsafe_channel_zero_is_evaluated);
    RUN_TEST(test_primary_failsafe_zero_window_is_inert);
    RUN_TEST(test_backup_rx2_failsafe_window_uses_own_channel_and_bounds);
    RUN_TEST(test_jetiexbus_opens_125000_half_duplex_without_inversion);
    RUN_TEST(test_jetiexbus_rx2_provider_is_rejected_and_keeps_single_rx);
    RUN_TEST(test_jetiexbus_primary_accepts_a_different_backup_provider);
    RUN_TEST(test_crsf_primary_and_ibus_backup_use_their_own_rate);
    RUN_TEST(test_dropping_the_receiver_keeps_a_rebound_msp_port_open);
    return UNITY_END();
}
