/*
 * FC_C6_NOGYRO production bridge path test (no TEST_MODE).
 */
#include "unity.h"

#if defined(CONFIG_TARGET_FC_C6_GY87)
#error "NOGYRO test must not inherit FC_C6_GY87"
#endif
#if !defined(CONFIG_TARGET_FC_C6_NOGYRO) || !CONFIG_TARGET_FC_C6_NOGYRO
#error "NOGYRO test requires CONFIG_TARGET_FC_C6_NOGYRO=1"
#endif

#include "fc_bridge.h"
#include "mock_serial_platform.h"
#include "msp_sensor.h"
#include "rx/rx.h"
#include "uart/serial_port.h"

#include <stdint.h>
#include <string.h>

static bool s_mspSensorInitCalled;
static bool s_bridgeMspInitCalled;
static bool s_rxInitCalled;
static bool s_crsfBridgeInitCalled;
static int s_bridgeMspProcessCalls;
static int s_crsfBridgeProcessCalls;
static rcChannels_t s_rxChannels;

bool mspSensorInit(void)
{
    s_mspSensorInitCalled = true;
    return true;
}

bool bridgeMspToCrsfInitialize(void)
{
    s_bridgeMspInitCalled = true;
    return true;
}

void bridgeMspToCrsfProcess(void)
{
    ++s_bridgeMspProcessCalls;
}

bool rxInit(void)
{
    s_rxInitCalled = true;
    return true;
}

const rcChannels_t *rxGetChannels(void)
{
    return &s_rxChannels;
}

bool crsfBridgeInit(void)
{
    s_crsfBridgeInitCalled = true;
    return true;
}

void crsfBridgeProcess(void)
{
    ++s_crsfBridgeProcessCalls;
}

static uartFrameFormat_t sbusFrame(void)
{
    uartFrameFormat_t frame = {
        HAL_UART_DATA_BITS_8,
        HAL_UART_PARITY_EVEN,
        HAL_UART_STOP_BITS_2,
    };
    return frame;
}

void setUp(void)
{
    s_mspSensorInitCalled = false;
    s_bridgeMspInitCalled = false;
    s_rxInitCalled = false;
    s_crsfBridgeInitCalled = false;
    s_bridgeMspProcessCalls = 0;
    s_crsfBridgeProcessCalls = 0;
    memset(&s_rxChannels, 0, sizeof(s_rxChannels));
    mockSerialPlatformReset();
    serialInit();
    (void)fcBridgeConfigure(NULL, 0u);
}

void tearDown(void)
{
}

static void makeChannels(uint16_t baseUs, uint32_t timeMs)
{
    memset(&s_rxChannels, 0, sizeof(s_rxChannels));
    s_rxChannels.count = RC_CHANNEL_COUNT;
    for (uint8_t i = 0; i < RC_CHANNEL_COUNT; ++i) {
        s_rxChannels.channel[i].data = (uint16_t)(baseUs + i);
    }
    s_rxChannels.valid = true;
    s_rxChannels.lastUpdateMs = timeMs;
    s_rxChannels.linkQuality = 77u;
}

static void test_init_installs_channels_and_telemetry_endpoints(void)
{
    const rcChannels_t *channels;

    TEST_ASSERT_TRUE(serialOpen(0u, PORT_FUNCTION_SERIAL_RX, 100000u,
                                sbusFrame(), true, false,
                                SERIAL_COMM_SIMPLEX_RX, NULL));
    TEST_ASSERT_TRUE(fcBridgeInit());
    TEST_ASSERT_TRUE(s_mspSensorInitCalled);
    TEST_ASSERT_TRUE(s_bridgeMspInitCalled);
    TEST_ASSERT_TRUE(s_rxInitCalled);
    TEST_ASSERT_TRUE(s_crsfBridgeInitCalled);

    makeChannels(1100u, 4242u);
    fcBridgeProcess();
    TEST_ASSERT_EQUAL_INT(1, s_bridgeMspProcessCalls);
    TEST_ASSERT_EQUAL_INT(1, s_crsfBridgeProcessCalls);
    channels = fcBridgeGetChannels();
    TEST_ASSERT_EQUAL_MEMORY(&s_rxChannels, channels, sizeof(s_rxChannels));
    TEST_ASSERT_TRUE(channels->valid);
    TEST_ASSERT_EQUAL_UINT32(4242u, channels->lastUpdateMs);
    TEST_ASSERT_EQUAL_UINT16(1100u, channels->channel[0].data);
}

static void test_init_without_rx_port_leaves_channels_invalid(void)
{
    const rcChannels_t *channels;

    TEST_ASSERT_TRUE(fcBridgeInit());
    TEST_ASSERT_TRUE(s_mspSensorInitCalled);
    TEST_ASSERT_TRUE(s_bridgeMspInitCalled);
    TEST_ASSERT_TRUE(s_rxInitCalled);
    TEST_ASSERT_TRUE(s_crsfBridgeInitCalled);

    fcBridgeProcess();
    TEST_ASSERT_EQUAL_INT(1, s_bridgeMspProcessCalls);
    TEST_ASSERT_EQUAL_INT(0, s_crsfBridgeProcessCalls);
    channels = fcBridgeGetChannels();
    TEST_ASSERT_FALSE(channels->valid);
    TEST_ASSERT_EQUAL_UINT8(RC_CHANNEL_COUNT, channels->count);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_init_installs_channels_and_telemetry_endpoints);
    RUN_TEST(test_init_without_rx_port_leaves_channels_invalid);
    return UNITY_END();
}
