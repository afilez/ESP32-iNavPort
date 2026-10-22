/*
 * Host unit tests for the IBUS receiver-side slave (ibus_slave.c).
 *
 * Builds IA6B servo frames and telemetry requests by hand, uses the fake UART
 * to feed them and inspects the immediate responses.
 */

#include "unity.h"

#include "fake_uart.h"
#include "ibus_protocol.h"
#include "ibus_slave.h"

#include <stdint.h>
#include <string.h>

#define TEST_SLAVE_PORT 0
#define SERVO_FRAME_LEN 32
#define REQUEST_LEN 4
#define RESPONSE_LEN 6
#define DIRECT_CHANNELS 14
#define TOTAL_CHANNELS 16

static uint16_t frameChecksum(const uint8_t *data, int len)
{
    uint16_t sum = 0;
    for (int i = 0; i < len; i++) {
        sum = (uint16_t)(sum + data[i]);
    }
    return (uint16_t)(0xFFFF - sum);
}

static void putChecksum(uint8_t *frame, int payloadLen)
{
    uint16_t chk = frameChecksum(frame, payloadLen);
    frame[payloadLen] = (uint8_t)(chk & 0xFF);
    frame[payloadLen + 1] = (uint8_t)(chk >> 8);
}

static void buildServoFrame(const uint16_t channels[TOTAL_CHANNELS],
                            uint8_t frame[SERVO_FRAME_LEN])
{
    memset(frame, 0, SERVO_FRAME_LEN);
    frame[0] = 0x20;
    frame[1] = 0x40;

    for (int i = 0; i < DIRECT_CHANNELS; i++) {
        frame[2 + 2 * i] = (uint8_t)(channels[i] & 0xFF);
        frame[3 + 2 * i] = (uint8_t)((channels[i] >> 8) & 0x0F);
    }

    frame[3] |= (uint8_t)((channels[14] & 0x0F) << 4);
    frame[5] |= (uint8_t)(channels[14] & 0xF0);
    frame[7] |= (uint8_t)(((channels[14] >> 8) & 0x0F) << 4);

    frame[9] |= (uint8_t)((channels[15] & 0x0F) << 4);
    frame[11] |= (uint8_t)(channels[15] & 0xF0);
    frame[13] |= (uint8_t)(((channels[15] >> 8) & 0x0F) << 4);

    putChecksum(frame, SERVO_FRAME_LEN - 2);
}

static void buildRequest(uint8_t command, uint8_t address,
                         uint8_t frame[REQUEST_LEN])
{
    frame[0] = REQUEST_LEN;
    frame[1] = (uint8_t)(command | address);
    putChecksum(frame, REQUEST_LEN - 2);
}

static void buildSensorResponse(uint8_t command, uint8_t address,
                                uint8_t first, uint8_t second,
                                uint8_t frame[RESPONSE_LEN])
{
    frame[0] = RESPONSE_LEN;
    frame[1] = (uint8_t)(command | address);
    frame[2] = first;
    frame[3] = second;
    putChecksum(frame, RESPONSE_LEN - 2);
}

static void makeDefaultChannels(uint16_t channels[TOTAL_CHANNELS])
{
    for (int i = 0; i < DIRECT_CHANNELS; i++) {
        channels[i] = (uint16_t)(1000 + i * 50);
    }
    channels[14] = 1750;
    channels[15] = 1999;
}

static int takeResponse(uint8_t *buf, int maxLen)
{
    return fakeUartTakeTx(TEST_SLAVE_PORT, buf, maxLen);
}

static void feedServoFrame(const uint16_t channels[TOTAL_CHANNELS])
{
    uint8_t frame[SERVO_FRAME_LEN];
    buildServoFrame(channels, frame);
    fakeUartQueueRx(TEST_SLAVE_PORT, frame, SERVO_FRAME_LEN);
    ibusSlaveProcess();
}

static void feedRequest(uint8_t command, uint8_t address)
{
    uint8_t request[REQUEST_LEN];
    buildRequest(command, address, request);
    fakeUartQueueRx(TEST_SLAVE_PORT, request, REQUEST_LEN);
    ibusSlaveProcess();
}

void setUp(void)
{
    fakeUartReset();
    ibusSlaveInit();
}

void tearDown(void)
{
}

void test_servo_frame_parses_16_channels(void)
{
    uint16_t channels[TOTAL_CHANNELS];
    makeDefaultChannels(channels);
    fakeClockSetMs(1234);

    feedServoFrame(channels);

    const ibusSlaveChannels_t *out = ibusSlaveGetChannels();
    TEST_ASSERT_EQUAL_UINT8(TOTAL_CHANNELS, out->count);
    TEST_ASSERT_TRUE(out->valid);
    TEST_ASSERT_EQUAL_UINT32(1234, out->lastUpdateMs);

    for (int i = 0; i < DIRECT_CHANNELS; i++) {
        TEST_ASSERT_EQUAL_UINT16(channels[i] & 0x0FFF, out->raw[i]);
    }
    TEST_ASSERT_EQUAL_UINT16(channels[14], out->raw[14]);
    TEST_ASSERT_EQUAL_UINT16(channels[15], out->raw[15]);
}

void test_servo_frame_ignores_channels_17_18(void)
{
    uint16_t channels[TOTAL_CHANNELS];
    makeDefaultChannels(channels);
    channels[14] = 0x642;
    channels[15] = 0x753;

    uint8_t frame[SERVO_FRAME_LEN];
    buildServoFrame(channels, frame);

    static const uint8_t offsets[] = {15, 17, 19, 21, 23, 25};
    for (size_t i = 0; i < sizeof(offsets); i++) {
        frame[offsets[i]] |= 0xA0;
    }
    putChecksum(frame, SERVO_FRAME_LEN - 2);

    fakeUartQueueRx(TEST_SLAVE_PORT, frame, SERVO_FRAME_LEN);
    ibusSlaveProcess();

    const ibusSlaveChannels_t *out = ibusSlaveGetChannels();
    TEST_ASSERT_EQUAL_UINT8(TOTAL_CHANNELS, out->count);
    TEST_ASSERT_TRUE(out->valid);
    TEST_ASSERT_EQUAL_UINT16(0x642, out->raw[14]);
    TEST_ASSERT_EQUAL_UINT16(0x753, out->raw[15]);
    TEST_ASSERT_EQUAL_UINT16(channels[6] & 0x0FFF, out->raw[6]);
}

void test_servo_frame_bad_checksum_rejected(void)
{
    uint16_t channels[TOTAL_CHANNELS];
    makeDefaultChannels(channels);

    uint8_t frame[SERVO_FRAME_LEN];
    buildServoFrame(channels, frame);
    frame[SERVO_FRAME_LEN - 1] ^= 0x55;

    fakeUartQueueRx(TEST_SLAVE_PORT, frame, SERVO_FRAME_LEN);
    ibusSlaveProcess();

    TEST_ASSERT_FALSE(ibusSlaveGetChannels()->valid);

    buildServoFrame(channels, frame);
    fakeUartQueueRx(TEST_SLAVE_PORT, frame, SERVO_FRAME_LEN);
    ibusSlaveProcess();

    TEST_ASSERT_TRUE(ibusSlaveGetChannels()->valid);
}

void test_servo_frame_truncated_then_completed(void)
{
    uint16_t channels[TOTAL_CHANNELS];
    makeDefaultChannels(channels);

    uint8_t frame[SERVO_FRAME_LEN];
    buildServoFrame(channels, frame);

    fakeUartQueueRx(TEST_SLAVE_PORT, frame, 20);
    ibusSlaveProcess();
    TEST_ASSERT_FALSE(ibusSlaveGetChannels()->valid);

    fakeUartQueueRx(TEST_SLAVE_PORT, frame + 20, SERVO_FRAME_LEN - 20);
    ibusSlaveProcess();

    const ibusSlaveChannels_t *out = ibusSlaveGetChannels();
    TEST_ASSERT_TRUE(out->valid);
    TEST_ASSERT_EQUAL_UINT16(channels[0], out->raw[0]);
    TEST_ASSERT_EQUAL_UINT16(channels[15], out->raw[15]);
}

void test_servo_frame_wrong_header_rejected(void)
{
    uint16_t channels[TOTAL_CHANNELS];
    makeDefaultChannels(channels);

    uint8_t frame[SERVO_FRAME_LEN];
    buildServoFrame(channels, frame);
    frame[1] = 0x41;
    putChecksum(frame, SERVO_FRAME_LEN - 2);

    fakeUartQueueRx(TEST_SLAVE_PORT, frame, SERVO_FRAME_LEN);
    ibusSlaveProcess();

    TEST_ASSERT_FALSE(ibusSlaveGetChannels()->valid);
}

void test_servo_frame_resync_after_garbage(void)
{
    uint16_t channels[TOTAL_CHANNELS];
    makeDefaultChannels(channels);

    static const uint8_t garbage[] = {0xAA, 0x13, 0x77, 0x05};
    fakeUartQueueRx(TEST_SLAVE_PORT, garbage, (int)sizeof(garbage));

    uint8_t frame[SERVO_FRAME_LEN];
    buildServoFrame(channels, frame);
    fakeUartQueueRx(TEST_SLAVE_PORT, frame, SERVO_FRAME_LEN);
    ibusSlaveProcess();

    const ibusSlaveChannels_t *out = ibusSlaveGetChannels();
    TEST_ASSERT_TRUE(out->valid);
    TEST_ASSERT_EQUAL_UINT16(channels[3], out->raw[3]);
}

void test_discovery_echoes_request_address(void)
{
    uint8_t request1[REQUEST_LEN];
    uint8_t request2[REQUEST_LEN];
    buildRequest(IBUS_DISCOVER_SENSOR, 1, request1);
    buildRequest(IBUS_DISCOVER_SENSOR, 2, request2);

    uint8_t response[REQUEST_LEN];

    fakeUartQueueRx(TEST_SLAVE_PORT, request1, REQUEST_LEN);
    ibusSlaveProcess();
    TEST_ASSERT_EQUAL_INT(REQUEST_LEN, takeResponse(response, sizeof(response)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(request1, response, REQUEST_LEN);

    fakeUartQueueRx(TEST_SLAVE_PORT, request2, REQUEST_LEN);
    ibusSlaveProcess();
    TEST_ASSERT_EQUAL_INT(REQUEST_LEN, takeResponse(response, sizeof(response)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(request2, response, REQUEST_LEN);
    TEST_ASSERT_EQUAL_HEX8(0x82, response[1]);
}

void test_discovery_address3_ignored(void)
{
    feedRequest(IBUS_DISCOVER_SENSOR, 3);

    uint8_t response[RESPONSE_LEN];
    TEST_ASSERT_EQUAL_INT(0, takeResponse(response, sizeof(response)));
}

void test_type_response_voltage_and_airspeed(void)
{
    uint8_t request[REQUEST_LEN];
    uint8_t expected[RESPONSE_LEN];
    uint8_t response[RESPONSE_LEN];

    buildRequest(IBUS_SENSOR_TYPE, 1, request);
    buildSensorResponse(IBUS_SENSOR_TYPE, 1, 0x03, 2, expected);
    fakeUartQueueRx(TEST_SLAVE_PORT, request, REQUEST_LEN);
    ibusSlaveProcess();
    TEST_ASSERT_EQUAL_INT(RESPONSE_LEN, takeResponse(response, sizeof(response)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, response, RESPONSE_LEN);

    buildRequest(IBUS_SENSOR_TYPE, 2, request);
    buildSensorResponse(IBUS_SENSOR_TYPE, 2, 0x7E, 2, expected);
    fakeUartQueueRx(TEST_SLAVE_PORT, request, REQUEST_LEN);
    ibusSlaveProcess();
    TEST_ASSERT_EQUAL_INT(RESPONSE_LEN, takeResponse(response, sizeof(response)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, response, RESPONSE_LEN);
}

void test_measurement_responses_use_stored_values(void)
{
    ibusSlaveSetMeasurements(1234, true, 55, true);

    uint8_t request[REQUEST_LEN];
    uint8_t expected[RESPONSE_LEN];
    uint8_t response[RESPONSE_LEN];

    buildRequest(IBUS_MEASUREMENT, 1, request);
    buildSensorResponse(IBUS_MEASUREMENT, 1, 0xD2, 0x04, expected);
    fakeUartQueueRx(TEST_SLAVE_PORT, request, REQUEST_LEN);
    ibusSlaveProcess();
    TEST_ASSERT_EQUAL_INT(RESPONSE_LEN, takeResponse(response, sizeof(response)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, response, RESPONSE_LEN);

    buildRequest(IBUS_MEASUREMENT, 2, request);
    buildSensorResponse(IBUS_MEASUREMENT, 2, 0x37, 0x00, expected);
    fakeUartQueueRx(TEST_SLAVE_PORT, request, REQUEST_LEN);
    ibusSlaveProcess();
    TEST_ASSERT_EQUAL_INT(RESPONSE_LEN, takeResponse(response, sizeof(response)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, response, RESPONSE_LEN);
}

void test_measurement_invalid_sentinels(void)
{
    uint8_t request[REQUEST_LEN];
    uint8_t expected[RESPONSE_LEN];
    uint8_t response[RESPONSE_LEN];

    buildRequest(IBUS_MEASUREMENT, 1, request);
    buildSensorResponse(IBUS_MEASUREMENT, 1, 0x00, 0x80, expected);
    fakeUartQueueRx(TEST_SLAVE_PORT, request, REQUEST_LEN);
    ibusSlaveProcess();
    TEST_ASSERT_EQUAL_INT(RESPONSE_LEN, takeResponse(response, sizeof(response)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, response, RESPONSE_LEN);

    buildRequest(IBUS_MEASUREMENT, 2, request);
    buildSensorResponse(IBUS_MEASUREMENT, 2, 0x00, 0x00, expected);
    fakeUartQueueRx(TEST_SLAVE_PORT, request, REQUEST_LEN);
    ibusSlaveProcess();
    TEST_ASSERT_EQUAL_INT(RESPONSE_LEN, takeResponse(response, sizeof(response)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, response, RESPONSE_LEN);
}

void test_response_emitted_in_same_process_call(void)
{
    uint8_t request[REQUEST_LEN];
    uint8_t response[RESPONSE_LEN];
    buildRequest(IBUS_MEASUREMENT, 1, request);

    fakeUartQueueRx(TEST_SLAVE_PORT, request, REQUEST_LEN);
    ibusSlaveProcess();

    TEST_ASSERT_EQUAL_INT(RESPONSE_LEN, takeResponse(response, sizeof(response)));
    TEST_ASSERT_EQUAL_HEX8(0x06, response[0]);
    TEST_ASSERT_EQUAL_HEX8(0xA1, response[1]);
}

void test_echo_loopback_not_double_answered(void)
{
    uint8_t request[REQUEST_LEN];
    uint8_t response[REQUEST_LEN];
    buildRequest(IBUS_DISCOVER_SENSOR, 1, request);

    fakeUartQueueRx(TEST_SLAVE_PORT, request, REQUEST_LEN);
    ibusSlaveProcess();
    TEST_ASSERT_EQUAL_INT(REQUEST_LEN, takeResponse(response, sizeof(response)));

    fakeUartQueueRx(TEST_SLAVE_PORT, response, REQUEST_LEN);
    ibusSlaveProcess();

    uint8_t extra[RESPONSE_LEN];
    TEST_ASSERT_EQUAL_INT(0, takeResponse(extra, sizeof(extra)));
}

void test_full_duplex_next_request_still_parsed(void)
{
    uint8_t discovery[REQUEST_LEN];
    uint8_t typeRequest[REQUEST_LEN];
    uint8_t response[RESPONSE_LEN];

    buildRequest(IBUS_DISCOVER_SENSOR, 1, discovery);
    fakeUartQueueRx(TEST_SLAVE_PORT, discovery, REQUEST_LEN);
    ibusSlaveProcess();
    TEST_ASSERT_EQUAL_INT(REQUEST_LEN, takeResponse(response, sizeof(response)));

    buildRequest(IBUS_SENSOR_TYPE, 1, typeRequest);
    fakeUartQueueRx(TEST_SLAVE_PORT, typeRequest, REQUEST_LEN);
    ibusSlaveProcess();

    TEST_ASSERT_EQUAL_INT(RESPONSE_LEN, takeResponse(response, sizeof(response)));
    TEST_ASSERT_EQUAL_HEX8(0x06, response[0]);
    TEST_ASSERT_EQUAL_HEX8(0x91, response[1]);
    TEST_ASSERT_EQUAL_HEX8(0x03, response[2]);
    TEST_ASSERT_EQUAL_HEX8(2, response[3]);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_servo_frame_parses_16_channels);
    RUN_TEST(test_servo_frame_ignores_channels_17_18);
    RUN_TEST(test_servo_frame_bad_checksum_rejected);
    RUN_TEST(test_servo_frame_truncated_then_completed);
    RUN_TEST(test_servo_frame_wrong_header_rejected);
    RUN_TEST(test_servo_frame_resync_after_garbage);
    RUN_TEST(test_discovery_echoes_request_address);
    RUN_TEST(test_discovery_address3_ignored);
    RUN_TEST(test_type_response_voltage_and_airspeed);
    RUN_TEST(test_measurement_responses_use_stored_values);
    RUN_TEST(test_measurement_invalid_sentinels);
    RUN_TEST(test_response_emitted_in_same_process_call);
    RUN_TEST(test_echo_loopback_not_double_answered);
    RUN_TEST(test_full_duplex_next_request_still_parsed);
    return UNITY_END();
}
