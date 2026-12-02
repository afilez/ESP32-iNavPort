#include "unity.h"

#include <string.h>

#include "mock_serial_platform.h"
#include "uart/serial_port.h"

void setUp(void)
{
    serialInit();
    serialClose(SERIAL_PORT_BLE);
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

void test_ble_is_the_extra_slot_after_usb(void)
{
    TEST_ASSERT_EQUAL_INT(PORT_CONFIG_PORT_COUNT + 1, SERIAL_PORT_BLE);
    TEST_ASSERT_EQUAL_INT(PORT_CONFIG_PORT_COUNT + 2, SERIAL_PORT_COUNT);
}

void test_open_ble_routes_through_platform(void)
{
    serialPortUsage_t *usage = NULL;

    TEST_ASSERT_TRUE(serialOpen(SERIAL_PORT_BLE, PORT_FUNCTION_MSP, 0u,
                                frame8n1(), false, false,
                                SERIAL_COMM_FULL_DUPLEX, &usage));
    TEST_ASSERT_NOT_NULL(usage);
    TEST_ASSERT_EQUAL_UINT8(SERIAL_PORT_BLE, usage->identifier);
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_MSP, usage->function);
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(SERIAL_PORT_BLE));
}

void test_ble_read_write_and_try_write_use_mock(void)
{
    uint8_t rx[3] = { 0x11u, 0x22u, 0x33u };
    uint8_t out[4];
    uint8_t tx[4] = { 0xA0u, 0xA1u, 0xA2u, 0xA3u };

    TEST_ASSERT_TRUE(serialOpen(SERIAL_PORT_BLE, PORT_FUNCTION_MSP, 0u,
                                frame8n1(), false, false,
                                SERIAL_COMM_FULL_DUPLEX, NULL));
    mockSerialPlatformQueueRx(SERIAL_PORT_BLE, rx, (int)sizeof(rx));
    TEST_ASSERT_EQUAL_INT(3, serialRead(SERIAL_PORT_BLE, out, (int)sizeof(rx), 0));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(rx, out, sizeof(rx));

    TEST_ASSERT_EQUAL_INT(4, serialWrite(SERIAL_PORT_BLE, tx, (int)sizeof(tx)));
    TEST_ASSERT_EQUAL_INT(4,
                          mockSerialPlatformTakeTx(SERIAL_PORT_BLE, out, (int)sizeof(out)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(tx, out, sizeof(out));

    TEST_ASSERT_EQUAL_INT(4,
                          serialTryWrite(SERIAL_PORT_BLE, tx, (int)sizeof(tx)));
    TEST_ASSERT_EQUAL_INT(4,
                          mockSerialPlatformTakeTx(SERIAL_PORT_BLE, out, (int)sizeof(out)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(tx, out, sizeof(out));
}

void test_serial_init_preserves_open_ble_slot(void)
{
    serialPortUsage_t *usage = NULL;

    TEST_ASSERT_TRUE(serialOpen(SERIAL_PORT_BLE, PORT_FUNCTION_MSP, 0u,
                                frame8n1(), false, false,
                                SERIAL_COMM_FULL_DUPLEX, &usage));
    serialInit();
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_MSP,
                          serialFindUsage(SERIAL_PORT_BLE)->function);
    TEST_ASSERT_NOT_EQUAL(SERIAL_PORT_NONE,
                          serialFindUsage(SERIAL_PORT_BLE)->handle);
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(SERIAL_PORT_BLE));
    TEST_ASSERT_EQUAL_UINT32(1u, mockSerialPlatformOpenCount(SERIAL_PORT_BLE));
}

void test_apply_config_does_not_touch_ble_slot(void)
{
    portConfig_t view;

    memset(&view, 0, sizeof(view));
    for (uint8_t i = 0; i < PORT_CONFIG_PORT_COUNT; ++i) {
        view.ports[i].function = PORT_FUNCTION_NONE;
    }

    TEST_ASSERT_TRUE(serialOpen(SERIAL_PORT_BLE, PORT_FUNCTION_MSP, 0u,
                                frame8n1(), false, false,
                                SERIAL_COMM_FULL_DUPLEX, NULL));
    TEST_ASSERT_TRUE(serialApplyConfig(&view));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_MSP,
                          serialFindUsage(SERIAL_PORT_BLE)->function);
    TEST_ASSERT_TRUE(mockSerialPlatformIsOpen(SERIAL_PORT_BLE));
    TEST_ASSERT_EQUAL_UINT32(0u, mockSerialPlatformCloseCount(SERIAL_PORT_BLE));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_ble_is_the_extra_slot_after_usb);
    RUN_TEST(test_open_ble_routes_through_platform);
    RUN_TEST(test_ble_read_write_and_try_write_use_mock);
    RUN_TEST(test_serial_init_preserves_open_ble_slot);
    RUN_TEST(test_apply_config_does_not_touch_ble_slot);
    return UNITY_END();
}
