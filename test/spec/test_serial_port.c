/*
 * Runtime serial-port usage table tests against the platform mock.
 */
#include "unity.h"

#include "mock_serial_platform.h"
#include "uart/serial_port.h"

void setUp(void)
{
    serialInit();
    mockSerialPlatformReset();
}

void tearDown(void)
{
}

static uartFrameFormat_t frame8n1(void)
{
    uartFrameFormat_t frame = { HAL_UART_DATA_BITS_8, HAL_UART_PARITY_NONE,
                                HAL_UART_STOP_BITS_1 };

    return frame;
}

void test_open_close_and_reentrant_close(void)
{
    serialPortUsage_t *usage = NULL;

    TEST_ASSERT_TRUE(serialOpen(0u, PORT_FUNCTION_MSP, 115200u, frame8n1(),
                                false, false, &usage));
    TEST_ASSERT_NOT_NULL(usage);
    TEST_ASSERT_EQUAL_UINT8(0u, usage->identifier);
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_MSP, usage->function);
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(0u));
    TEST_ASSERT_EQUAL_UINT32(115200u, mockSerialPlatformBaud(0u));

    serialClose(0u);
    serialClose(0u);
    TEST_ASSERT_FALSE(mockSerialPlatformIsOpen(0u));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_NONE, serialFindUsage(0u)->function);
    TEST_ASSERT_EQUAL_INT(SERIAL_PORT_NONE, serialFindUsage(0u)->handle);
}

void test_failed_open_leaves_slot_empty(void)
{
    serialPortUsage_t *usage = NULL;

    mockSerialPlatformSetOpenFailure(true);
    TEST_ASSERT_FALSE(serialOpen(1u, PORT_FUNCTION_SERIAL_RX, 420000u,
                                 frame8n1(), false, false, &usage));
    TEST_ASSERT_NULL(usage);
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_NONE, serialFindUsage(1u)->function);
    TEST_ASSERT_EQUAL_INT(SERIAL_PORT_NONE, serialFindUsage(1u)->handle);
}

void test_same_function_returns_existing_handle(void)
{
    serialPortUsage_t *first = NULL;
    serialPortUsage_t *second = NULL;

    TEST_ASSERT_TRUE(serialOpen(0u, PORT_FUNCTION_MSP, 115200u, frame8n1(),
                                false, false, &first));
    TEST_ASSERT_TRUE(serialOpen(0u, PORT_FUNCTION_MSP, 115200u, frame8n1(),
                                false, false, &second));
    TEST_ASSERT_EQUAL_PTR(first, second);
}

void test_msp_and_ibus_telemetry_share_a_port(void)
{
    serialPortUsage_t *first = NULL;
    serialPortUsage_t *shared = NULL;

    TEST_ASSERT_TRUE(serialOpen(0u, PORT_FUNCTION_MSP, 115200u, frame8n1(),
                                false, false, &first));
    TEST_ASSERT_TRUE(serialOpen(0u, PORT_FUNCTION_IBUS_ESC, 115200u,
                                frame8n1(), false, false, &shared));
    TEST_ASSERT_EQUAL_PTR(first, shared);
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_MSP, serialFindUsage(0u)->function);
}

void test_other_pairs_are_rejected(void)
{
    TEST_ASSERT_TRUE(serialOpen(0u, PORT_FUNCTION_SERIAL_RX, 420000u,
                                frame8n1(), false, false, NULL));
    TEST_ASSERT_FALSE(serialOpen(0u, PORT_FUNCTION_MSP, 115200u, frame8n1(),
                                 false, false, NULL));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_SERIAL_RX,
                          serialFindUsage(0u)->function);
}

void test_read_write_route_by_identifier(void)
{
    uint8_t data[4] = { 1u, 2u, 3u, 4u };
    uint8_t out[4];

    TEST_ASSERT_TRUE(serialOpen(1u, PORT_FUNCTION_SERIAL_RX, 115200u,
                                frame8n1(), false, false, NULL));
    TEST_ASSERT_EQUAL_INT(4, serialWrite(1u, data, 4));
    TEST_ASSERT_EQUAL_INT(0, serialRead(1u, out, 4, 1));
    TEST_ASSERT_EQUAL_INT(0, serialWrite(0u, data, 4));

    serialClose(1u);
    TEST_ASSERT_EQUAL_INT(0, serialWrite(1u, data, 4));
}

void test_bad_identifier_is_rejected(void)
{
    TEST_ASSERT_FALSE(serialOpen(PORT_CONFIG_PORT_COUNT, PORT_FUNCTION_MSP,
                                 115200u, frame8n1(), false, false, NULL));
    TEST_ASSERT_FALSE(serialOpen(0u, PORT_FUNCTION_NONE, 115200u, frame8n1(),
                                 false, false, NULL));
    TEST_ASSERT_NULL(serialFindUsage(PORT_CONFIG_PORT_COUNT));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_open_close_and_reentrant_close);
    RUN_TEST(test_failed_open_leaves_slot_empty);
    RUN_TEST(test_same_function_returns_existing_handle);
    RUN_TEST(test_msp_and_ibus_telemetry_share_a_port);
    RUN_TEST(test_other_pairs_are_rejected);
    RUN_TEST(test_read_write_route_by_identifier);
    RUN_TEST(test_bad_identifier_is_rejected);
    return UNITY_END();
}
