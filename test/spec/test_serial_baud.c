/*
 * T5: runtime baud-rate change through the serial usage table.
 */
#include "unity.h"

#include <stdbool.h>
#include <stdint.h>

#include "mock_serial_platform.h"
#include "uart/serial_port.h"

static const uartFrameFormat_t kFrame = { 8u, 0u, 1u };

void setUp(void)
{
    serialInit();
    mockSerialPlatformReset();
}

void tearDown(void)
{
}

static void openPort(uint8_t identifier, uint32_t baud)
{
    serialPortUsage_t *usage = NULL;

    TEST_ASSERT_TRUE(serialOpen(identifier, PORT_FUNCTION_GNSS, baud, kFrame,
                                false, false, SERIAL_COMM_FULL_DUPLEX,
                                &usage));
    TEST_ASSERT_NOT_NULL(usage);
    TEST_ASSERT_EQUAL_UINT32(baud, usage->baud);
}

static void test_set_baud_updates_open_port(void)
{
    serialPortUsage_t *usage;
    int32_t value = 0;

    openPort(1u, 9600u);
    TEST_ASSERT_TRUE(serialSetBaudRate(1u, 115200u));
    TEST_ASSERT_EQUAL_UINT32(115200u, mockSerialPlatformBaud(1u));
    TEST_ASSERT_EQUAL_UINT32(1u, mockSerialPlatformSetBaudCount(1u));
    usage = serialFindUsage(1u);
    TEST_ASSERT_NOT_NULL(usage);
    TEST_ASSERT_EQUAL_UINT32(115200u, usage->baud);

    (void)value;
}

static void test_set_baud_rejects_unopened_port(void)
{
    TEST_ASSERT_FALSE(serialSetBaudRate(0u, 9600u));
    TEST_ASSERT_EQUAL_UINT32(0u, mockSerialPlatformSetBaudCount(0u));
}

static void test_set_baud_rejects_zero_and_platform_failure(void)
{
    serialPortUsage_t *usage;

    openPort(1u, 9600u);
    TEST_ASSERT_FALSE(serialSetBaudRate(1u, 0u));

    mockSerialPlatformSetBaudFailure(1u, true);
    TEST_ASSERT_FALSE(serialSetBaudRate(1u, 115200u));
    TEST_ASSERT_EQUAL_UINT32(0u, mockSerialPlatformSetBaudCount(1u));
    usage = serialFindUsage(1u);
    TEST_ASSERT_NOT_NULL(usage);
    TEST_ASSERT_EQUAL_UINT32(9600u, usage->baud);
    TEST_ASSERT_EQUAL_UINT32(9600u, mockSerialPlatformBaud(1u));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_set_baud_updates_open_port);
    RUN_TEST(test_set_baud_rejects_unopened_port);
    RUN_TEST(test_set_baud_rejects_zero_and_platform_failure);
    return UNITY_END();
}
