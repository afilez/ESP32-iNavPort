/*
 * P3 bridge-base host test.
 *
 * The FC bridge is a protocol-agnostic routing table: channel sources are
 * pulled by role, sensor/telemetry endpoints are passed through, and several
 * valid channel sources are arbitrated.
 *
 * Contract: docs/fc/components/p3-bridge-base.md sections 3, 4 and 7.
 */
#include "unity.h"

#include "fc_bridge.h"
#include "uart/serial_port.h"
#include "mock_serial_platform.h"

#include <stdint.h>
#include <string.h>

static rcChannels_t s_sourceA;
static rcChannels_t s_sourceB;
static bool s_readA;
static bool s_readB;
static char s_log[16];
static uint8_t s_logCount;

static void logEvent(char event)
{
    if (s_logCount < (uint8_t)sizeof(s_log)) {
        s_log[s_logCount++] = event;
    }
}

static void resetLog(void)
{
    memset(s_log, 0, sizeof(s_log));
    s_logCount = 0;
}

static void makeChannels(rcChannels_t *channels, uint16_t baseUs,
                         uint32_t timestampMs)
{
    memset(channels, 0, sizeof(*channels));
    channels->count = RC_CHANNEL_COUNT;
    for (uint8_t i = 0; i < RC_CHANNEL_COUNT; i++) {
        channels->channel[i].data = (uint16_t)(baseUs + i);
    }
    channels->valid = true;
    channels->lastUpdateMs = timestampMs;
    channels->linkQuality = 80;
}

static bool readA(rcChannels_t *out)
{
    logEvent('A');
    *out = s_sourceA;
    return s_readA;
}

static bool readB(rcChannels_t *out)
{
    logEvent('B');
    *out = s_sourceB;
    return s_readB;
}

static void writeSensor(void)
{
    logEvent('S');
}

static void writeTelemetry(void)
{
    logEvent('T');
}

static const fcBridgeEndpoint_t s_channelA = {
    .role = FC_BRIDGE_ROLE_CHANNELS,
    .port = 0u,
    .readChannels = readA,
    .process = NULL,
};

static const fcBridgeEndpoint_t s_channelB = {
    .role = FC_BRIDGE_ROLE_CHANNELS,
    .port = 1u,
    .readChannels = readB,
    .process = NULL,
};

static uartFrameFormat_t frame8n1(void)
{
    uartFrameFormat_t frame = {
        HAL_UART_DATA_BITS_8,
        HAL_UART_PARITY_NONE,
        HAL_UART_STOP_BITS_1,
    };
    return frame;
}

static bool openPort(uint8_t identifier, portFunction_t function)
{
    return serialOpen(identifier, function, 115200u, frame8n1(), false, false, SERIAL_COMM_FULL_DUPLEX,
                      NULL);
}

void setUp(void)
{
    memset(&s_sourceA, 0, sizeof(s_sourceA));
    memset(&s_sourceB, 0, sizeof(s_sourceB));
    s_readA = true;
    s_readB = true;
    resetLog();
    mockSerialPlatformReset();
    serialInit();
    (void)fcBridgeConfigure(NULL, 0u);
}

void tearDown(void)
{
}

static void test_channel_role_routes_whole_channel_set(void)
{
    const fcBridgeEndpoint_t endpoints[] = { s_channelA };
    const rcChannels_t *routed;

    makeChannels(&s_sourceA, 1100u, 42u);
    TEST_ASSERT_TRUE(fcBridgeConfigure(endpoints, 1u));

    fcBridgeProcess();
    routed = fcBridgeGetChannels();

    TEST_ASSERT_EQUAL_MEMORY(&s_sourceA, routed, sizeof(s_sourceA));
}

static void test_sensor_and_telemetry_endpoints_run_in_registration_order(void)
{
    const fcBridgeEndpoint_t endpoints[] = {
        { .role = FC_BRIDGE_ROLE_SENSOR, .port = 0u, .process = writeSensor },
        { .role = FC_BRIDGE_ROLE_TELEMETRY, .port = 1u,
          .process = writeTelemetry },
        s_channelA,
    };

    makeChannels(&s_sourceA, 1000u, 10u);
    TEST_ASSERT_TRUE(fcBridgeConfigure(endpoints, 3u));

    fcBridgeProcess();
    fcBridgeProcess();

    TEST_ASSERT_EQUAL_UINT8(6u, s_logCount);
    TEST_ASSERT_EQUAL_CHAR('S', s_log[0]);
    TEST_ASSERT_EQUAL_CHAR('T', s_log[1]);
    TEST_ASSERT_EQUAL_CHAR('A', s_log[2]);
    TEST_ASSERT_EQUAL_CHAR('S', s_log[3]);
    TEST_ASSERT_EQUAL_CHAR('T', s_log[4]);
    TEST_ASSERT_EQUAL_CHAR('A', s_log[5]);
}

static void test_freshest_valid_source_wins(void)
{
    const fcBridgeEndpoint_t endpoints[] = { s_channelA, s_channelB };

    makeChannels(&s_sourceA, 1100u, 100u);
    makeChannels(&s_sourceB, 1200u, 200u);
    TEST_ASSERT_TRUE(fcBridgeConfigure(endpoints, 2u));

    fcBridgeProcess();
    TEST_ASSERT_EQUAL_UINT16(1200u, fcBridgeGetChannels()->channel[0].data);

    makeChannels(&s_sourceA, 1300u, 300u);
    fcBridgeProcess();
    TEST_ASSERT_EQUAL_UINT16(1300u, fcBridgeGetChannels()->channel[0].data);
}

static void test_timestamp_wrap_selects_newer_source(void)
{
    const fcBridgeEndpoint_t endpoints[] = { s_channelA, s_channelB };

    makeChannels(&s_sourceA, 1100u, UINT32_MAX - 5u);
    makeChannels(&s_sourceB, 1200u, 3u);
    TEST_ASSERT_TRUE(fcBridgeConfigure(endpoints, 2u));

    fcBridgeProcess();

    TEST_ASSERT_EQUAL_UINT16(1200u, fcBridgeGetChannels()->channel[0].data);
}

static void test_equal_timestamp_prefers_lower_port(void)
{
    const fcBridgeEndpoint_t endpoints[] = {
        { .role = FC_BRIDGE_ROLE_CHANNELS, .port = 1u,
          .readChannels = readB },
        { .role = FC_BRIDGE_ROLE_CHANNELS, .port = 2u,
          .readChannels = readA },
    };

    makeChannels(&s_sourceA, 1100u, 500u);
    makeChannels(&s_sourceB, 1200u, 500u);
    TEST_ASSERT_TRUE(fcBridgeConfigure(endpoints, 2u));

    fcBridgeProcess();

    TEST_ASSERT_EQUAL_UINT16(1200u, fcBridgeGetChannels()->channel[0].data);
}

static void test_invalid_source_is_skipped(void)
{
    const fcBridgeEndpoint_t endpoints[] = { s_channelA, s_channelB };

    makeChannels(&s_sourceA, 1100u, 900u);
    makeChannels(&s_sourceB, 1200u, 100u);
    s_readA = false;
    TEST_ASSERT_TRUE(fcBridgeConfigure(endpoints, 2u));

    fcBridgeProcess();
    TEST_ASSERT_EQUAL_UINT16(1200u, fcBridgeGetChannels()->channel[0].data);

    s_readA = true;
    s_sourceA.valid = false;
    fcBridgeProcess();
    TEST_ASSERT_EQUAL_UINT16(1200u, fcBridgeGetChannels()->channel[0].data);
}

static void test_lost_sources_keep_last_frame(void)
{
    const fcBridgeEndpoint_t endpoints[] = { s_channelA };

    makeChannels(&s_sourceA, 1100u, 10u);
    TEST_ASSERT_TRUE(fcBridgeConfigure(endpoints, 1u));
    fcBridgeProcess();
    TEST_ASSERT_TRUE(fcBridgeGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT16(1100u, fcBridgeGetChannels()->channel[0].data);

    s_readA = false;
    fcBridgeProcess();

    TEST_ASSERT_TRUE(fcBridgeGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT8(RC_CHANNEL_COUNT, fcBridgeGetChannels()->count);
    TEST_ASSERT_EQUAL_UINT16(1100u, fcBridgeGetChannels()->channel[0].data);

    s_readA = true;
    s_sourceA.valid = false;
    fcBridgeProcess();

    TEST_ASSERT_TRUE(fcBridgeGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT16(1100u, fcBridgeGetChannels()->channel[0].data);
}

static void test_empty_configuration_is_invalid(void)
{
    makeChannels(&s_sourceA, 1100u, 10u);
    TEST_ASSERT_TRUE(fcBridgeConfigure(NULL, 0u));

    fcBridgeProcess();

    TEST_ASSERT_FALSE(fcBridgeGetChannels()->valid);
    TEST_ASSERT_EQUAL_UINT8(RC_CHANNEL_COUNT, fcBridgeGetChannels()->count);
    for (uint8_t i = 0; i < RC_CHANNEL_COUNT; i++) {
        TEST_ASSERT_EQUAL_UINT16(0,
                                 fcBridgeGetChannels()->channel[i].raw);
        TEST_ASSERT_EQUAL_UINT16(0,
                                 fcBridgeGetChannels()->channel[i].data);
    }
}

static void test_process_callback_precedes_channel_read(void)
{
    const fcBridgeEndpoint_t endpoints[] = {
        { .role = FC_BRIDGE_ROLE_CHANNELS, .port = 0u,
          .readChannels = readA, .process = writeSensor },
    };

    makeChannels(&s_sourceA, 1000u, 10u);
    TEST_ASSERT_TRUE(fcBridgeConfigure(endpoints, 1u));

    fcBridgeProcess();

    TEST_ASSERT_EQUAL_UINT8(2u, s_logCount);
    TEST_ASSERT_EQUAL_CHAR('S', s_log[0]);
    TEST_ASSERT_EQUAL_CHAR('A', s_log[1]);
}

static void test_configure_rejects_malformed_tables(void)
{
    const fcBridgeEndpoint_t badRole = {
        .role = FC_BRIDGE_ROLE_COUNT,
        .port = 0u,
    };
    const fcBridgeEndpoint_t missingRead = {
        .role = FC_BRIDGE_ROLE_CHANNELS,
        .port = 0u,
        .readChannels = NULL,
    };
    const fcBridgeEndpoint_t missingProcess = {
        .role = FC_BRIDGE_ROLE_SENSOR,
        .port = 0u,
        .process = NULL,
    };
    const fcBridgeEndpoint_t good = s_channelA;

    TEST_ASSERT_FALSE(fcBridgeConfigure(NULL, 1u));
    TEST_ASSERT_FALSE(fcBridgeConfigure(&badRole, 1u));
    TEST_ASSERT_FALSE(fcBridgeConfigure(&missingRead, 1u));
    TEST_ASSERT_FALSE(fcBridgeConfigure(&missingProcess, 1u));
    TEST_ASSERT_FALSE(fcBridgeConfigure(&good,
                                        (uint8_t)(FC_BRIDGE_MAX_ENDPOINTS + 1u)));
}

static void test_sensor_port_is_resolved_from_msp_function(void)
{
    uint8_t port = 0xFFu;

    TEST_ASSERT_TRUE(openPort(0u, PORT_FUNCTION_GNSS));
    TEST_ASSERT_TRUE(openPort(2u, PORT_FUNCTION_MSP));

    TEST_ASSERT_TRUE(fcBridgeFindRuntimePort(FC_BRIDGE_ROLE_SENSOR, &port));
    TEST_ASSERT_EQUAL_UINT8(2u, port);
}

static void test_missing_msp_function_disables_sensor_endpoint(void)
{
    uint8_t port = 0xFFu;

    TEST_ASSERT_TRUE(openPort(0u, PORT_FUNCTION_SERIAL_RX));

    TEST_ASSERT_FALSE(fcBridgeFindRuntimePort(FC_BRIDGE_ROLE_SENSOR, &port));
    TEST_ASSERT_EQUAL_UINT8(0xFFu, port);
}

static void test_rc_port_is_resolved_from_serial_rx_function(void)
{
    uint8_t channelsPort = 0xFFu;
    uint8_t telemetryPort = 0xFFu;

    TEST_ASSERT_TRUE(openPort(0u, PORT_FUNCTION_MSP));
    TEST_ASSERT_TRUE(openPort(1u, PORT_FUNCTION_SERIAL_RX));

    TEST_ASSERT_TRUE(fcBridgeFindRuntimePort(FC_BRIDGE_ROLE_CHANNELS,
                                             &channelsPort));
    TEST_ASSERT_TRUE(fcBridgeFindRuntimePort(FC_BRIDGE_ROLE_TELEMETRY,
                                             &telemetryPort));
    TEST_ASSERT_EQUAL_UINT8(1u, channelsPort);
    TEST_ASSERT_EQUAL_UINT8(1u, telemetryPort);
}

static void test_missing_serial_rx_function_disables_rc_endpoints(void)
{
    uint8_t channelsPort = 0xFFu;
    uint8_t telemetryPort = 0xFFu;

    TEST_ASSERT_TRUE(openPort(0u, PORT_FUNCTION_MSP));

    TEST_ASSERT_FALSE(fcBridgeFindRuntimePort(FC_BRIDGE_ROLE_CHANNELS,
                                              &channelsPort));
    TEST_ASSERT_FALSE(fcBridgeFindRuntimePort(FC_BRIDGE_ROLE_TELEMETRY,
                                              &telemetryPort));
}

static void test_runtime_selection_does_not_use_a_target_port(void)
{
    uint8_t sensorPort = 0xFFu;
    uint8_t rcPort = 0xFFu;

    TEST_ASSERT_TRUE(openPort(2u, PORT_FUNCTION_MSP));
    TEST_ASSERT_TRUE(openPort(1u, PORT_FUNCTION_SERIAL_RX));

    TEST_ASSERT_TRUE(fcBridgeFindRuntimePort(FC_BRIDGE_ROLE_SENSOR,
                                             &sensorPort));
    TEST_ASSERT_TRUE(fcBridgeFindRuntimePort(FC_BRIDGE_ROLE_CHANNELS, &rcPort));
    TEST_ASSERT_EQUAL_UINT8(2u, sensorPort);
    TEST_ASSERT_EQUAL_UINT8(1u, rcPort);
}

static void test_runtime_port_lookup_rejects_unknown_role(void)
{
    uint8_t port = 0xFFu;

    TEST_ASSERT_TRUE(openPort(0u, PORT_FUNCTION_MSP));
    TEST_ASSERT_FALSE(fcBridgeFindRuntimePort(FC_BRIDGE_ROLE_COUNT, &port));
    TEST_ASSERT_FALSE(fcBridgeFindRuntimePort(FC_BRIDGE_ROLE_SENSOR, NULL));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_sensor_port_is_resolved_from_msp_function);
    RUN_TEST(test_missing_msp_function_disables_sensor_endpoint);
    RUN_TEST(test_rc_port_is_resolved_from_serial_rx_function);
    RUN_TEST(test_missing_serial_rx_function_disables_rc_endpoints);
    RUN_TEST(test_runtime_selection_does_not_use_a_target_port);
    RUN_TEST(test_runtime_port_lookup_rejects_unknown_role);
    RUN_TEST(test_channel_role_routes_whole_channel_set);
    RUN_TEST(test_sensor_and_telemetry_endpoints_run_in_registration_order);
    RUN_TEST(test_freshest_valid_source_wins);
    RUN_TEST(test_timestamp_wrap_selects_newer_source);
    RUN_TEST(test_equal_timestamp_prefers_lower_port);
    RUN_TEST(test_invalid_source_is_skipped);
    RUN_TEST(test_lost_sources_keep_last_frame);
    RUN_TEST(test_empty_configuration_is_invalid);
    RUN_TEST(test_process_callback_precedes_channel_read);
    RUN_TEST(test_configure_rejects_malformed_tables);
    return UNITY_END();
}
