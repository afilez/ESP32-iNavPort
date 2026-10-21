#include "unity.h"
#include "ibus_master.h"

#include <stdint.h>
#include <string.h>

#define TEST_MAX_SENSORS 16
#define TEST_RX_SIZE 128

static uint32_t s_nowMs;
static uint8_t s_present[TEST_MAX_SENSORS];
static uint8_t s_type[TEST_MAX_SENSORS];
static uint8_t s_size[TEST_MAX_SENSORS];
static uint16_t s_value[TEST_MAX_SENSORS];
static uint8_t s_rxQueue[TEST_RX_SIZE];
static int s_rxQueued;
static int s_rxRead;

static uint16_t checksum(const uint8_t *data, int len)
{
    uint16_t sum = 0;
    for (int i = 0; i < len; i++) {
        sum = (uint16_t)(sum + data[i]);
    }
    return (uint16_t)(0xFFFF - sum);
}

static void queueFrame(const uint8_t *frame, int len)
{
    if (s_rxQueued + len > (int)sizeof(s_rxQueue)) {
        return;
    }
    memcpy(s_rxQueue + s_rxQueued, frame, len);
    s_rxQueued += len;
}

static void queueType(uint8_t address)
{
    uint8_t frame[6] = {
        0x06,
        (uint8_t)(0x90 | address),
        s_type[address],
        s_size[address],
        0x00,
        0x00,
    };
    uint16_t chk = checksum(frame, 4);
    frame[4] = (uint8_t)(chk & 0xFF);
    frame[5] = (uint8_t)(chk >> 8);
    queueFrame(frame, sizeof(frame));
}

static void queueMeasurement(uint8_t address)
{
    uint8_t frame[6] = {
        0x06,
        (uint8_t)(0xA0 | address),
        (uint8_t)(s_value[address] & 0xFF),
        (uint8_t)(s_value[address] >> 8),
        0x00,
        0x00,
    };
    uint16_t chk = checksum(frame, 4);
    frame[4] = (uint8_t)(chk & 0xFF);
    frame[5] = (uint8_t)(chk >> 8);
    queueFrame(frame, sizeof(frame));
}

uint32_t platformMillis(void)
{
    return s_nowMs;
}

int uartWriteIBUS(const uint8_t *data, int len)
{
    if (len != 4) {
        return len;
    }
    uint8_t command = data[1] & 0xF0;
    uint8_t address = data[1] & 0x0F;
    if (address == 0 || address >= TEST_MAX_SENSORS || !s_present[address]) {
        return len;
    }

    if (command == 0x80) {
        queueFrame(data, 4);
    } else if (command == 0x90) {
        queueType(address);
        if (address == 1) {
            queueType(2);
        }
    } else if (command == 0xA0) {
        queueMeasurement(address);
        if (address == 1) {
            queueMeasurement(2);
        }
    }
    return len;
}

int uartReadIBUS(uint8_t *buf, int timeoutMs)
{
    (void)timeoutMs;
    int available = s_rxQueued - s_rxRead;
    if (available <= 0) {
        return 0;
    }
    if (available > 64) {
        available = 64;
    }
    memcpy(buf, s_rxQueue + s_rxRead, (size_t)available);
    s_rxRead += available;
    if (s_rxRead == s_rxQueued) {
        s_rxRead = 0;
        s_rxQueued = 0;
    }
    return available;
}

void setUp(void)
{
    memset(s_present, 0, sizeof(s_present));
    memset(s_type, 0, sizeof(s_type));
    memset(s_size, 0, sizeof(s_size));
    memset(s_value, 0, sizeof(s_value));
    s_rxQueued = 0;
    s_rxRead = 0;
    s_nowMs = 0;

    s_present[1] = 1;
    s_type[1] = 0x02;
    s_size[1] = 2;
    s_value[1] = 5000;

    s_present[2] = 0;
    s_type[2] = 0x03;
    s_size[2] = 2;
    s_value[2] = 1234;

    ibusMasterInit();
}

void tearDown(void) {}

void test_ibus_master_chain_aggregation(void)
{
    for (int i = 0; i < 300; i++) {
        ibusMasterProcess();
        s_nowMs++;
    }

    TEST_ASSERT_GREATER_OR_EQUAL_UINT8(2, ibusMasterGetSensorCount());

    uint32_t value = 0;
    TEST_ASSERT_TRUE(ibusMasterGetValue(0x02, &value));
    TEST_ASSERT_EQUAL_UINT32(5000, value);
    TEST_ASSERT_TRUE(ibusMasterGetValue(0x03, &value));
    TEST_ASSERT_EQUAL_UINT32(1234, value);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_ibus_master_chain_aggregation);
    return UNITY_END();
}
