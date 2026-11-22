/*
 * IBUS accessory-master gating host test.
 *
 * The master/ESC/telemetry entry points are stubbed so the assertions observe
 * whether the 1 kHz "ibus-master" slot reaches the bus.  The receiver service
 * and the measurement refresh are separate owners; this module must never call
 * them, which the zero counters pin down.
 */
#include "unity.h"

#include "protocol/ibus/ibus_master_service.h"
#include "rc/rc_channels.h"

#include <string.h>

static int s_masterInitCalls;
static int s_masterProcessCalls;
static int s_escProcessCalls;
static int s_telemetryCalls;
static int s_rxServiceCalls;
static bool s_armed;
static rcChannels_t s_channels;
static bool s_escArmed;
static const rcChannels_t *s_escChannels;

bool ibusMasterInit(void)
{
    s_masterInitCalls++;
    return true;
}

void ibusMasterProcess(void)
{
    s_masterProcessCalls++;
}

void ibusEscProcess(const rcChannels_t *channels, bool armed)
{
    s_escProcessCalls++;
    s_escChannels = channels;
    s_escArmed = armed;
}

void ibusTelemetryProcess(void)
{
    s_telemetryCalls++;
}

void rxServiceIbus(void)
{
    s_rxServiceCalls++;
}

const rcChannels_t *fcBridgeGetChannels(void)
{
    return &s_channels;
}

bool rcOutputIsArmed(void)
{
    return s_armed;
}

static void resetCalls(void)
{
    s_masterInitCalls = 0;
    s_masterProcessCalls = 0;
    s_escProcessCalls = 0;
    s_telemetryCalls = 0;
    s_rxServiceCalls = 0;
    s_escChannels = NULL;
    s_escArmed = false;
}

void setUp(void)
{
    resetCalls();
    memset(&s_channels, 0, sizeof(s_channels));
    s_armed = false;
    ibusMasterServiceConfigure(false);
}

void tearDown(void)
{
}

static void test_no_master_port_keeps_every_service_off(void)
{
    TEST_ASSERT_FALSE(ibusMasterServiceActive());

    ibusMasterServiceInit();
    ibusMasterServiceProcess();

    TEST_ASSERT_EQUAL_INT(0, s_masterInitCalls);
    TEST_ASSERT_EQUAL_INT(0, s_masterProcessCalls);
    TEST_ASSERT_EQUAL_INT(0, s_escProcessCalls);
    TEST_ASSERT_EQUAL_INT(0, s_telemetryCalls);
    TEST_ASSERT_EQUAL_INT(0, s_rxServiceCalls);
}

static void test_master_port_runs_the_accessory_chain(void)
{
    ibusMasterServiceConfigure(true);

    ibusMasterServiceInit();
    ibusMasterServiceProcess();

    TEST_ASSERT_TRUE(ibusMasterServiceActive());
    TEST_ASSERT_EQUAL_INT(1, s_masterInitCalls);
    TEST_ASSERT_EQUAL_INT(1, s_masterProcessCalls);
    TEST_ASSERT_EQUAL_INT(1, s_escProcessCalls);
    TEST_ASSERT_EQUAL_PTR(&s_channels, s_escChannels);
    TEST_ASSERT_EQUAL_INT(0, s_telemetryCalls);
    TEST_ASSERT_EQUAL_INT(0, s_rxServiceCalls);
}

static void test_receiver_only_gate_never_reaches_the_accessory_chain(void)
{
    /* A port that only provides IBUS RX leaves the accessory flag false; the
     * master slot must stay off and the RX service belongs to its own task. */
    ibusMasterServiceConfigure(false);

    ibusMasterServiceInit();
    ibusMasterServiceProcess();

    TEST_ASSERT_EQUAL_INT(0, s_masterInitCalls);
    TEST_ASSERT_EQUAL_INT(0, s_masterProcessCalls);
    TEST_ASSERT_EQUAL_INT(0, s_escProcessCalls);
    TEST_ASSERT_EQUAL_INT(0, s_telemetryCalls);
    TEST_ASSERT_EQUAL_INT(0, s_rxServiceCalls);
}

static void test_esc_process_receives_the_current_arm_state(void)
{
    ibusMasterServiceConfigure(true);
    s_armed = true;

    ibusMasterServiceProcess();

    TEST_ASSERT_EQUAL_INT(1, s_escProcessCalls);
    TEST_ASSERT_TRUE(s_escArmed);
}

static void test_reconfigure_disables_the_accessory_chain_again(void)
{
    ibusMasterServiceConfigure(true);
    ibusMasterServiceProcess();
    TEST_ASSERT_EQUAL_INT(1, s_escProcessCalls);

    resetCalls();
    ibusMasterServiceConfigure(false);
    ibusMasterServiceInit();
    ibusMasterServiceProcess();

    TEST_ASSERT_EQUAL_INT(0, s_masterInitCalls);
    TEST_ASSERT_EQUAL_INT(0, s_escProcessCalls);
    TEST_ASSERT_EQUAL_INT(0, s_rxServiceCalls);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_no_master_port_keeps_every_service_off);
    RUN_TEST(test_master_port_runs_the_accessory_chain);
    RUN_TEST(test_receiver_only_gate_never_reaches_the_accessory_chain);
    RUN_TEST(test_esc_process_receives_the_current_arm_state);
    RUN_TEST(test_reconfigure_disables_the_accessory_chain_again);
    return UNITY_END();
}