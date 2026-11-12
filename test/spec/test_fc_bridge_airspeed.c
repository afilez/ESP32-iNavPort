/*
 * Port-agnostic MSP airspeed bridge test.
 *
 * The passive MSPv2 airspeed stream does not own a bridge endpoint: it is
 * consumed on every runtime PORT_FUNCTION_MSP port by mspSerialProcess() and
 * fcBridgeProcess() refreshes the MSP-to-CRSF cache every control cycle.  This
 * test compiles the target code path (no TEST_MODE) and proves the refresh
 * happens even when no MSP port existed when fcBridgeInit() ran.
 */
#include "unity.h"

#include "bridge/crsf_bridge.h"
#include "bridge/msp_to_crsf.h"
#include "fc_bridge.h"
#include "hal_uart.h"
#include "msp_protocol.h"
#include "msp_sensor.h"
#include "rx/rx.h"
#include "uart/serial_port.h"
#include "mock_serial_platform.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

static uint32_t s_nowMs;

uint32_t platformMillis(void)
{
    return s_nowMs;
}

bool rxInit(void)
{
    return true;
}

void rxProcess(void)
{
}

const rcChannels_t *rxGetChannels(void)
{
    return NULL;
}

bool crsfBridgeInit(void)
{
    return true;
}

void crsfBridgeProcess(void)
{
}

static uartFrameFormat_t frame8n1(void)
{
    uartFrameFormat_t frame = {
        HAL_UART_DATA_BITS_8,
        HAL_UART_PARITY_NONE,
        HAL_UART_STOP_BITS_1,
    };
    return frame;
}

static void injectAirspeed(float diffPressurePa)
{
    mspPacket_t packet;
    mspSensorAirspeedMessage_t message;

    memset(&packet, 0, sizeof(packet));
    memset(&message, 0, sizeof(message));
    message.instance = 1;
    message.timeMs = s_nowMs;
    message.diffPressurePa = diffPressurePa;
    message.temperature = 3000;

    packet.version = 2;
    packet.cmd = MSP2_SENSOR_AIRSPEED;
    packet.dataSize = (uint16_t)sizeof(message);
    memcpy(packet.payload, &message, sizeof(message));

    TEST_ASSERT_TRUE(mspSensorProcessPacket(&packet));
}

static void calibrateAtZeroPressure(float zeroPa)
{
    s_nowMs = 0;
    injectAirspeed(zeroPa);
    s_nowMs = 4100;
    injectAirspeed(zeroPa);
}

void setUp(void)
{
    s_nowMs = 0;
    mockSerialPlatformReset();
    serialInit();
    (void)mspSensorInit();
    (void)bridgeMspToCrsfInitialize();
    (void)fcBridgeConfigure(NULL, 0u);
}

void tearDown(void)
{
}

static void expectFreshAirspeed(void)
{
    const float expectedKmh = sqrtf(2.0f * 200.0f / 1.225f) * 3.6f;

    /*
     * The PT1 filter advances once per bridge process.  Feed the 300 Pa step
     * at the 100 Hz control-slot rate until it converges, then the bridge must
     * report the Bernoulli result for 300 - 100 Pa, not the transient.
     */
    s_nowMs = 4200;
    for (int i = 0; i < 200; i++) {
        injectAirspeed(300.0f);
        fcBridgeProcess();
        s_nowMs += 100;
    }

    TEST_ASSERT_TRUE(bridgeHasValidReading());
    TEST_ASSERT_FLOAT_WITHIN(0.5f, expectedKmh, bridgeGetAirspeedKmh());
}

static void test_process_refreshes_airspeed_without_any_endpoint(void)
{
    calibrateAtZeroPressure(100.0f);

    TEST_ASSERT_TRUE(fcBridgeConfigure(NULL, 0u));
    expectFreshAirspeed();
}

static void test_init_without_msp_port_refreshes_later_airspeed(void)
{
    TEST_ASSERT_TRUE(serialOpen(1u, PORT_FUNCTION_SERIAL_RX, 420000u,
                                frame8n1(), false, false,
                                SERIAL_COMM_FULL_DUPLEX, NULL));
    TEST_ASSERT_TRUE(fcBridgeInit());

    /*
     * No MSP port was open at init; the sensor stream arrives later on some
     * runtime MSP port and lands in the sensor cache before the bridge pump.
     */
    calibrateAtZeroPressure(100.0f);
    expectFreshAirspeed();
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_process_refreshes_airspeed_without_any_endpoint);
    RUN_TEST(test_init_without_msp_port_refreshes_later_airspeed);
    return UNITY_END();
}
