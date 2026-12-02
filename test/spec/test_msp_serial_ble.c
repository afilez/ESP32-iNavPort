#include "unity.h"

#include <stdbool.h>
#include <stdint.h>

#include "msp_protocol.h"
#include "msp_serial.h"
#include "mock_msp_serial_platform.h"
#include "uart/serial_port.h"

static uint32_t s_nowMs;
static int s_enteredCliIdentifier;

uint32_t platformMillis(void)
{
    return s_nowMs;
}

bool mspFcHandle(const mspPacket_t *request, uint8_t *reply, int replySize,
                 int *replyLen)
{
    (void)request;
    (void)reply;
    (void)replySize;
    if (replyLen != NULL) {
        *replyLen = 0;
    }
    return false;
}

bool consoleEnterUart(int identifier)
{
    s_enteredCliIdentifier = identifier;
    return true;
}

bool consoleIsActive(void)
{
    return s_enteredCliIdentifier != SERIAL_PORT_NONE;
}

bool rcOutputIsArmed(void)
{
    return false;
}

static void enterBleCli(void)
{
    const uint8_t hash = '#';

    mockMspSerialFeed(SERIAL_PORT_BLE, &hash, 1);
    mspSerialProcess();
    s_nowMs += 100u;
    mspSerialProcess();
}

void setUp(void)
{
    s_nowMs = 0u;
    s_enteredCliIdentifier = SERIAL_PORT_NONE;
    mockMspSerialReset();
    serialInit();
    serialClose(SERIAL_PORT_BLE);
    mspSerialInit();
}

void tearDown(void)
{
}

void test_init_attaches_one_ble_context(void)
{
    TEST_ASSERT_TRUE(mockMspSerialIsOpen(SERIAL_PORT_BLE));
    TEST_ASSERT_EQUAL_UINT8(1, mspSerialPortCount());

    mspSerialAllocatePorts();
    TEST_ASSERT_EQUAL_UINT8(1, mspSerialPortCount());
}

void test_cli_on_ble_is_not_reattached_by_reallocate(void)
{
    enterBleCli();

    TEST_ASSERT_EQUAL_INT(SERIAL_PORT_BLE, s_enteredCliIdentifier);
    TEST_ASSERT_EQUAL_UINT8(0, mspSerialPortCount());

    mspSerialAllocatePorts();

    TEST_ASSERT_EQUAL_UINT8(0, mspSerialPortCount());
    for (uint8_t i = 0; i < MAX_MSP_PORT_COUNT; ++i) {
        if (mspPorts[i].transport == MSP_TRANSPORT_UART) {
            TEST_ASSERT_NOT_EQUAL(SERIAL_PORT_BLE, mspPorts[i].identifier);
        }
    }
    TEST_ASSERT_TRUE(mockMspSerialIsOpen(SERIAL_PORT_BLE));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_init_attaches_one_ble_context);
    RUN_TEST(test_cli_on_ble_is_not_reattached_by_reallocate);
    return UNITY_END();
}
