/*
 * Host unit tests for the IBUS ESC-side master (ibus_esc.c).
 *
 * Drives the fake clock millisecond by millisecond and inspects the TX queue
 * to verify servo scheduling, scan states, poll cadence, timeouts, and
 * failsafe/disarm channel policy.
 */

#include "unity.h"

#include "fake_uart.h"
#include "ibus_esc.h"
#include "rc_channels.h"

#include <stdint.h>
#include <string.h>

#define ESC_PORT 1
#define SERVO_FRAME_LEN 32
#define REQUEST_LEN 4
#define RESPONSE_LEN 6
#define SERVO_CHANNELS 14
#define SCAN_FIRST_ADDRESS 1
#define SCAN_LAST_ADDRESS 15
#define THROTTLE_INDEX 2
#define ARM_INDEX 4

static rcChannels_t s_channels;
static bool s_armed;
static uint8_t s_lastServo[SERVO_FRAME_LEN];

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

static void buildTypeFrame(uint8_t address, uint8_t type,
                           uint8_t frame[RESPONSE_LEN])
{
    frame[0] = RESPONSE_LEN;
    frame[1] = (uint8_t)(0x90 | address);
    frame[2] = type;
    frame[3] = 2;
    putChecksum(frame, RESPONSE_LEN - 2);
}

static void buildMeasurementFrame(uint8_t address, uint16_t value,
                                  uint8_t frame[RESPONSE_LEN])
{
    frame[0] = RESPONSE_LEN;
    frame[1] = (uint8_t)(0xA0 | address);
    frame[2] = (uint8_t)(value & 0xFF);
    frame[3] = (uint8_t)(value >> 8);
    putChecksum(frame, RESPONSE_LEN - 2);
}

static uint16_t servoChannel(const uint8_t *frame, int index)
{
    return (uint16_t)(frame[2 + 2 * index] |
                      ((uint16_t)frame[3 + 2 * index] << 8));
}

static int popFrame(uint8_t *out, int maxLen)
{
    uint8_t head;
    if (fakeUartTakeTx(ESC_PORT, &head, 1) != 1) {
        return 0;
    }
    int len = head;
    if (len < 1 || len > maxLen) {
        return -1;
    }
    out[0] = head;
    int got = fakeUartTakeTx(ESC_PORT, out + 1, len - 1);
    if (got != len - 1) {
        return -1;
    }
    return len;
}

static void clockAt(uint32_t ms)
{
    fakeClockSetMs(ms);
    fakeClockSetUs(ms * 1000u);
}

static void tick(uint32_t ms)
{
    clockAt(ms);
    ibusEscProcess(&s_channels, s_armed);
}

static void makeChannels(uint16_t throttleUs, uint16_t armUs)
{
    memset(&s_channels, 0, sizeof(s_channels));
    s_channels.count = RC_CHANNEL_COUNT;
    for (int i = 0; i < RC_CHANNEL_COUNT; i++) {
        s_channels.us[i] = RC_CHANNEL_CENTER_US;
    }
    s_channels.us[THROTTLE_INDEX] = throttleUs;
    s_channels.us[ARM_INDEX] = armUs;
    s_channels.valid = true;
    s_channels.lastUpdateMs = fakeClockGetMs();
    s_channels.linkQuality = 0;
}

static void expectServoAndSave(uint32_t ms)
{
    uint8_t frame[64];
    tick(ms);
    TEST_ASSERT_EQUAL_INT(SERVO_FRAME_LEN, popFrame(frame, sizeof(frame)));
    memcpy(s_lastServo, frame, SERVO_FRAME_LEN);
}

static void establishVoltageSensor(uint16_t value)
{
    uint8_t frame[64];
    int len;

    expectServoAndSave(7);

    tick(10);
    len = popFrame(frame, sizeof(frame));
    TEST_ASSERT_EQUAL_INT(REQUEST_LEN, len);
    TEST_ASSERT_EQUAL_HEX8(0x81, frame[1]);

    uint8_t type[RESPONSE_LEN];
    uint8_t measurement[RESPONSE_LEN];
    buildTypeFrame(1, 0x03, type);
    buildMeasurementFrame(1, value, measurement);

    fakeUartQueueRx(ESC_PORT, frame, REQUEST_LEN);
    fakeUartQueueRx(ESC_PORT, type, RESPONSE_LEN);
    fakeUartQueueRx(ESC_PORT, measurement, RESPONSE_LEN);
    tick(11);

    ibusEscVoltage_t voltage;
    TEST_ASSERT_TRUE(ibusEscGetVoltage(&voltage));
    TEST_ASSERT_EQUAL_UINT16(value, voltage.voltage01V);
    TEST_ASSERT_EQUAL_UINT32(11, voltage.lastUpdateMs);
}

void setUp(void)
{
    fakeUartReset();
    s_armed = true;
    memset(&s_channels, 0, sizeof(s_channels));
    memset(s_lastServo, 0, sizeof(s_lastServo));
    makeChannels(1600, 2000);
    TEST_ASSERT_TRUE(ibusEscInit());
}

void tearDown(void)
{
}

void test_servo_frame_encoding(void)
{
    uint8_t frame[64];
    clockAt(7);
    ibusEscProcess(&s_channels, s_armed);

    TEST_ASSERT_EQUAL_INT(SERVO_FRAME_LEN, popFrame(frame, sizeof(frame)));
    TEST_ASSERT_EQUAL_HEX8(0x20, frame[0]);
    TEST_ASSERT_EQUAL_HEX8(0x40, frame[1]);

    for (int i = 0; i < SERVO_CHANNELS; i++) {
        uint16_t expected = RC_CHANNEL_CENTER_US;
        if (i == THROTTLE_INDEX) {
            expected = 1600;
        } else if (i == ARM_INDEX) {
            expected = 2000;
        }
        TEST_ASSERT_EQUAL_UINT16(expected, servoChannel(frame, i));
    }

    uint16_t received = (uint16_t)((uint16_t)frame[SERVO_FRAME_LEN - 2] |
                                   ((uint16_t)frame[SERVO_FRAME_LEN - 1] << 8));
    TEST_ASSERT_EQUAL_UINT16(frameChecksum(frame, SERVO_FRAME_LEN - 2),
                             received);
}

void test_first_servo_waits_seven_ms(void)
{
    uint8_t frame[64];

    for (uint32_t ms = 1; ms <= 6; ms++) {
        tick(ms);
        TEST_ASSERT_EQUAL_INT(0, popFrame(frame, sizeof(frame)));
    }

    tick(7);
    TEST_ASSERT_EQUAL_INT(SERVO_FRAME_LEN, popFrame(frame, sizeof(frame)));
}

void test_servo_period_is_seven_ms(void)
{
    uint8_t frame[64];
    uint32_t times[16];
    int count = 0;

    for (uint32_t ms = 1; ms <= 49; ms++) {
        tick(ms);
        int len = popFrame(frame, sizeof(frame));
        if (len == SERVO_FRAME_LEN) {
            TEST_ASSERT_TRUE(count < (int)(sizeof(times) / sizeof(times[0])));
            times[count++] = ms;
        }
    }

    TEST_ASSERT_EQUAL_INT(7, count);
    for (int i = 0; i < count; i++) {
        TEST_ASSERT_EQUAL_UINT32((uint32_t)(7 * (i + 1)), times[i]);
    }
}

void test_request_delayed_three_ms_after_servo(void)
{
    uint8_t frame[64];

    expectServoAndSave(7);

    tick(8);
    TEST_ASSERT_EQUAL_INT(0, popFrame(frame, sizeof(frame)));
    tick(9);
    TEST_ASSERT_EQUAL_INT(0, popFrame(frame, sizeof(frame)));

    tick(10);
    TEST_ASSERT_EQUAL_INT(REQUEST_LEN, popFrame(frame, sizeof(frame)));
    TEST_ASSERT_EQUAL_HEX8(0x04, frame[0]);
    TEST_ASSERT_EQUAL_HEX8(0x81, frame[1]);
}

void test_request_timeout_advances_scan_after_four_ms(void)
{
    uint8_t frame[64];

    expectServoAndSave(7);

    tick(10);
    TEST_ASSERT_EQUAL_INT(REQUEST_LEN, popFrame(frame, sizeof(frame)));
    TEST_ASSERT_EQUAL_HEX8(0x81, frame[1]);

    tick(11);
    TEST_ASSERT_EQUAL_INT(0, popFrame(frame, sizeof(frame)));
    tick(12);
    TEST_ASSERT_EQUAL_INT(0, popFrame(frame, sizeof(frame)));
    tick(13);
    TEST_ASSERT_EQUAL_INT(0, popFrame(frame, sizeof(frame)));

    tick(14);
    TEST_ASSERT_EQUAL_INT(SERVO_FRAME_LEN, popFrame(frame, sizeof(frame)));

    tick(15);
    TEST_ASSERT_EQUAL_INT(0, popFrame(frame, sizeof(frame)));
    tick(16);
    TEST_ASSERT_EQUAL_INT(0, popFrame(frame, sizeof(frame)));

    tick(17);
    TEST_ASSERT_EQUAL_INT(REQUEST_LEN, popFrame(frame, sizeof(frame)));
    TEST_ASSERT_EQUAL_HEX8(0x91, frame[1]);
}

void test_discovery_echo_is_consumed_without_extra_request(void)
{
    uint8_t frame[64];

    expectServoAndSave(7);

    tick(10);
    TEST_ASSERT_EQUAL_INT(REQUEST_LEN, popFrame(frame, sizeof(frame)));
    TEST_ASSERT_EQUAL_HEX8(0x81, frame[1]);

    fakeUartQueueRx(ESC_PORT, frame, REQUEST_LEN);
    tick(11);
    TEST_ASSERT_EQUAL_INT(0, popFrame(frame, sizeof(frame)));

    tick(14);
    TEST_ASSERT_EQUAL_INT(SERVO_FRAME_LEN, popFrame(frame, sizeof(frame)));

    tick(17);
    TEST_ASSERT_EQUAL_INT(REQUEST_LEN, popFrame(frame, sizeof(frame)));
    TEST_ASSERT_EQUAL_HEX8(0x91, frame[1]);
}

void test_silent_address_skipped_by_type_timeout(void)
{
    uint8_t frame[64];

    expectServoAndSave(7);

    tick(10);
    TEST_ASSERT_EQUAL_INT(REQUEST_LEN, popFrame(frame, sizeof(frame)));
    TEST_ASSERT_EQUAL_HEX8(0x81, frame[1]);

    for (uint32_t ms = 11; ms <= 20; ms++) {
        tick(ms);
        int len = popFrame(frame, sizeof(frame));
        if (ms == 14) {
            TEST_ASSERT_EQUAL_INT(SERVO_FRAME_LEN, len);
        } else if (ms == 17) {
            TEST_ASSERT_EQUAL_INT(REQUEST_LEN, len);
            TEST_ASSERT_EQUAL_HEX8(0x91, frame[1]);
        } else {
            TEST_ASSERT_EQUAL_INT(0, len);
        }
    }

    tick(21);
    TEST_ASSERT_EQUAL_INT(SERVO_FRAME_LEN, popFrame(frame, sizeof(frame)));

    tick(24);
    TEST_ASSERT_EQUAL_INT(REQUEST_LEN, popFrame(frame, sizeof(frame)));
    TEST_ASSERT_EQUAL_HEX8(0x82, frame[1]);
}

void test_silent_scan_covers_all_addresses_within_500_ms(void)
{
    uint8_t frame[64];
    uint8_t discoveryOrder[64];
    int discoveryCount = 0;

    for (uint32_t ms = 1; ms <= 500; ms++) {
        tick(ms);
        int len;
        while ((len = popFrame(frame, sizeof(frame))) > 0) {
            if (len == REQUEST_LEN && (frame[1] & 0xF0) == 0x80) {
                TEST_ASSERT_TRUE(discoveryCount <
                                 (int)(sizeof(discoveryOrder) /
                                       sizeof(discoveryOrder[0])));
                discoveryOrder[discoveryCount++] = frame[1] & 0x0F;
            }
        }
    }

    TEST_ASSERT_GREATER_OR_EQUAL_INT(16, discoveryCount);
    for (int i = 0; i < SCAN_LAST_ADDRESS; i++) {
        TEST_ASSERT_EQUAL_UINT8((uint8_t)(i + SCAN_FIRST_ADDRESS),
                                discoveryOrder[i]);
    }
    TEST_ASSERT_EQUAL_UINT8(SCAN_FIRST_ADDRESS, discoveryOrder[15]);
}

void test_extv_type_selected_and_measurement_stored(void)
{
    uint8_t frame[64];
    int len;

    expectServoAndSave(7);

    tick(10);
    len = popFrame(frame, sizeof(frame));
    TEST_ASSERT_EQUAL_INT(REQUEST_LEN, len);
    TEST_ASSERT_EQUAL_HEX8(0x81, frame[1]);

    uint8_t type1[RESPONSE_LEN];
    uint8_t type2[RESPONSE_LEN];
    uint8_t measurement1[RESPONSE_LEN];
    uint8_t measurement2[RESPONSE_LEN];
    buildTypeFrame(1, 0x02, type1);
    buildTypeFrame(2, 0x03, type2);
    buildMeasurementFrame(1, 1111, measurement1);
    buildMeasurementFrame(2, 2222, measurement2);

    fakeUartQueueRx(ESC_PORT, frame, REQUEST_LEN);
    fakeUartQueueRx(ESC_PORT, type1, RESPONSE_LEN);
    fakeUartQueueRx(ESC_PORT, type2, RESPONSE_LEN);
    fakeUartQueueRx(ESC_PORT, measurement1, RESPONSE_LEN);
    fakeUartQueueRx(ESC_PORT, measurement2, RESPONSE_LEN);
    tick(11);

    ibusEscVoltage_t voltage;
    TEST_ASSERT_TRUE(ibusEscGetVoltage(&voltage));
    TEST_ASSERT_EQUAL_UINT16(2222, voltage.voltage01V);
    TEST_ASSERT_EQUAL_UINT32(11, voltage.lastUpdateMs);
}

void test_poll_request_after_100_ms(void)
{
    uint8_t frame[64];
    establishVoltageSensor(1234);

    for (uint32_t ms = 12; ms <= 110; ms++) {
        tick(ms);
        int len;
        while ((len = popFrame(frame, sizeof(frame))) > 0) {
            TEST_ASSERT_NOT_EQUAL(REQUEST_LEN, len);
        }
    }

    tick(111);
    TEST_ASSERT_EQUAL_INT(REQUEST_LEN, popFrame(frame, sizeof(frame)));
    TEST_ASSERT_EQUAL_HEX8(0xA1, frame[1]);
}

void test_stale_voltage_expires_after_500_ms(void)
{
    uint8_t frame[64];
    establishVoltageSensor(1234);

    for (uint32_t ms = 12; ms <= 510; ms++) {
        tick(ms);
        while (popFrame(frame, sizeof(frame)) > 0) {
        }
    }

    ibusEscVoltage_t voltage;
    TEST_ASSERT_TRUE(ibusEscGetVoltage(&voltage));

    tick(511);
    while (popFrame(frame, sizeof(frame)) > 0) {
    }
    TEST_ASSERT_FALSE(ibusEscGetVoltage(&voltage));

    tick(512);
    tick(513);
    tick(514);
    TEST_ASSERT_EQUAL_INT(REQUEST_LEN, popFrame(frame, sizeof(frame)));
    TEST_ASSERT_EQUAL_HEX8(0x81, frame[1]);
}

void test_servo_echo_then_measurement_both_parsed(void)
{
    uint8_t frame[64];
    establishVoltageSensor(1234);

    uint8_t measurement[RESPONSE_LEN];
    buildMeasurementFrame(1, 1300, measurement);
    fakeUartQueueRx(ESC_PORT, s_lastServo, SERVO_FRAME_LEN);
    fakeUartQueueRx(ESC_PORT, measurement, RESPONSE_LEN);

    tick(12);

    ibusEscVoltage_t voltage;
    TEST_ASSERT_TRUE(ibusEscGetVoltage(&voltage));
    TEST_ASSERT_EQUAL_UINT16(1300, voltage.voltage01V);
    TEST_ASSERT_EQUAL_UINT32(12, voltage.lastUpdateMs);
}

void test_unknown_length_frame_does_not_desync(void)
{
    uint8_t frame[64];
    establishVoltageSensor(1234);

    uint8_t unknown[12];
    memset(unknown, 0, sizeof(unknown));
    unknown[0] = 0x0C;
    unknown[1] = 0x0C;
    putChecksum(unknown, 10);

    uint8_t measurement[RESPONSE_LEN];
    buildMeasurementFrame(1, 1400, measurement);
    fakeUartQueueRx(ESC_PORT, unknown, (int)sizeof(unknown));
    fakeUartQueueRx(ESC_PORT, measurement, RESPONSE_LEN);

    tick(12);

    ibusEscVoltage_t voltage;
    TEST_ASSERT_TRUE(ibusEscGetVoltage(&voltage));
    TEST_ASSERT_EQUAL_UINT16(1400, voltage.voltage01V);
}

void test_failsafe_frame_values(void)
{
    uint8_t frame[64];
    clockAt(7);
    ibusEscProcess(NULL, false);

    TEST_ASSERT_EQUAL_INT(SERVO_FRAME_LEN, popFrame(frame, sizeof(frame)));
    TEST_ASSERT_EQUAL_HEX8(0x20, frame[0]);
    TEST_ASSERT_EQUAL_HEX8(0x40, frame[1]);
    TEST_ASSERT_EQUAL_UINT16(1000, servoChannel(frame, THROTTLE_INDEX));
    TEST_ASSERT_EQUAL_UINT16(1000, servoChannel(frame, ARM_INDEX));
    for (int i = 0; i < SERVO_CHANNELS; i++) {
        if (i == THROTTLE_INDEX || i == ARM_INDEX) {
            continue;
        }
        TEST_ASSERT_EQUAL_UINT16(1500, servoChannel(frame, i));
    }
}

void test_disarmed_servo_frame_zeroes_throttle(void)
{
    uint8_t frame[64];
    makeChannels(1600, 2000);
    s_channels.lastUpdateMs = 0;
    s_armed = false;

    clockAt(7);
    ibusEscProcess(&s_channels, s_armed);

    TEST_ASSERT_EQUAL_INT(SERVO_FRAME_LEN, popFrame(frame, sizeof(frame)));
    TEST_ASSERT_EQUAL_UINT16(1000, servoChannel(frame, THROTTLE_INDEX));
    TEST_ASSERT_EQUAL_UINT16(2000, servoChannel(frame, ARM_INDEX));
    TEST_ASSERT_EQUAL_UINT16(1500, servoChannel(frame, 0));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_servo_frame_encoding);
    RUN_TEST(test_first_servo_waits_seven_ms);
    RUN_TEST(test_servo_period_is_seven_ms);
    RUN_TEST(test_request_delayed_three_ms_after_servo);
    RUN_TEST(test_request_timeout_advances_scan_after_four_ms);
    RUN_TEST(test_discovery_echo_is_consumed_without_extra_request);
    RUN_TEST(test_silent_address_skipped_by_type_timeout);
    RUN_TEST(test_silent_scan_covers_all_addresses_within_500_ms);
    RUN_TEST(test_extv_type_selected_and_measurement_stored);
    RUN_TEST(test_poll_request_after_100_ms);
    RUN_TEST(test_stale_voltage_expires_after_500_ms);
    RUN_TEST(test_servo_echo_then_measurement_both_parsed);
    RUN_TEST(test_unknown_length_frame_does_not_desync);
    RUN_TEST(test_failsafe_frame_values);
    RUN_TEST(test_disarmed_servo_frame_zeroes_throttle);
    return UNITY_END();
}
