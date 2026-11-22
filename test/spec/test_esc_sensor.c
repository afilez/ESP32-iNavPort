/*
 * iNav ESC telemetry (BLHeli/KISS 10-byte frame) host tests.
 *
 * Contract: docs/archive/fc/repair-plan-2026-11-07.md U1e.  The driver binds through
 * the serial usage table; the platform mock supplies RX bytes and records any
 * TX so the listen-only property is observable.
 */
#include "unity.h"

#include <string.h>

#include "fake_clock.h"
#include "mock_serial_platform.h"
#include "sensors/esc_sensor.h"
#include "uart/serial_port.h"
#include "uart/uart_config.h"

#define ESC_TEST_PORT 0u

static uartFrameFormat_t frame8n1(void)
{
    uartFrameFormat_t frame = { HAL_UART_DATA_BITS_8, HAL_UART_PARITY_NONE,
                                HAL_UART_STOP_BITS_1 };

    return frame;
}

static uint8_t crc8Byte(uint8_t crc, uint8_t byte)
{
    crc ^= byte;
    for (int bit = 0; bit < 8; ++bit) {
        crc = (crc & 0x80u) != 0u ? (uint8_t)((crc << 1) ^ 0x07u)
                                  : (uint8_t)(crc << 1);
    }
    return crc;
}

static void buildFrame(uint8_t frame[10], uint8_t temperature,
                       uint16_t voltage, uint16_t current, uint16_t erpm,
                       bool validCrc)
{
    uint8_t crc = 0;

    frame[0] = temperature;
    frame[1] = (uint8_t)(voltage >> 8);
    frame[2] = (uint8_t)(voltage & 0xFFu);
    frame[3] = (uint8_t)(current >> 8);
    frame[4] = (uint8_t)(current & 0xFFu);
    frame[5] = 0x12u;
    frame[6] = 0x34u;
    frame[7] = (uint8_t)(erpm >> 8);
    frame[8] = (uint8_t)(erpm & 0xFFu);
    for (int i = 0; i < 9; ++i) {
        crc = crc8Byte(crc, frame[i]);
    }
    frame[9] = validCrc ? crc : (uint8_t)(crc ^ 0xFFu);
}

static void openEscPort(void)
{
    TEST_ASSERT_TRUE(serialOpen(ESC_TEST_PORT, PORT_FUNCTION_ESC_SENSOR,
                                115200u, frame8n1(), false, false, SERIAL_COMM_SIMPLEX_RX, NULL));
}

static void enterWaiting(void)
{
    escSensorUpdate(fakeClockNowMs());
    escSensorUpdate(fakeClockNowMs());
}

static void primeSample(void)
{
    uint8_t frame[10];

    fakeClockAdvanceMs(5000u);
    escSensorUpdate(fakeClockNowMs());
    buildFrame(frame, 42u, 1250u, 250u, 18u, true);
    mockSerialPlatformQueueRx(ESC_TEST_PORT, frame, (int)sizeof(frame));
    enterWaiting();
}

void setUp(void)
{
    fakeClockReset(0u);
    serialInit();
    mockSerialPlatformReset();
    openEscPort();
    escSensorInit();
}

void tearDown(void)
{
}

void test_startup_delay_ignores_frames(void)
{
    uint8_t frame[10];

    buildFrame(frame, 42u, 1250u, 250u, 18u, true);
    mockSerialPlatformQueueRx(ESC_TEST_PORT, frame, (int)sizeof(frame));

    fakeClockAdvanceMs(4999u);
    escSensorUpdate(fakeClockNowMs());

    TEST_ASSERT_NULL(escSensorGetData());
}

void test_frame_decodes_all_fields(void)
{
    escSensorData_t *data;

    primeSample();
    data = escSensorGetData();
    TEST_ASSERT_NOT_NULL(data);
    TEST_ASSERT_EQUAL_UINT8(0u, data->dataAge);
    TEST_ASSERT_EQUAL_INT16(42, data->temperature);
    TEST_ASSERT_EQUAL_INT16(1250, data->voltage);
    TEST_ASSERT_EQUAL_INT32(250, data->current);
    TEST_ASSERT_EQUAL_UINT32(257u, data->rpm);
}

void test_frame_split_across_ticks_is_reassembled(void)
{
    uint8_t frame[10];
    escSensorData_t *data;

    fakeClockAdvanceMs(5000u);
    escSensorUpdate(fakeClockNowMs());
    escSensorUpdate(fakeClockNowMs());
    TEST_ASSERT_TRUE(escSensorGetData() == NULL);

    buildFrame(frame, 30u, 1200u, 100u, 10u, true);
    mockSerialPlatformQueueRx(ESC_TEST_PORT, frame, 5);
    escSensorUpdate(fakeClockNowMs());
    TEST_ASSERT_NULL(escSensorGetData());

    mockSerialPlatformQueueRx(ESC_TEST_PORT, &frame[5], 5);
    escSensorUpdate(fakeClockNowMs());
    data = escSensorGetData();
    TEST_ASSERT_NOT_NULL(data);
    TEST_ASSERT_EQUAL_INT16(1200, data->voltage);
    TEST_ASSERT_EQUAL_UINT32(143u, data->rpm);
}

void test_compute_rpm_uses_motor_poles_and_rounding(void)
{
    TEST_ASSERT_EQUAL_UINT32(0u, computeRpm(0));
    TEST_ASSERT_EQUAL_UINT32(200u, computeRpm(14));
    TEST_ASSERT_EQUAL_UINT32(143u, computeRpm(10));
    TEST_ASSERT_EQUAL_UINT32(257u, computeRpm(18));
}

void test_bad_crc_keeps_the_previous_sample(void)
{
    uint8_t frame[10];
    escSensorData_t *data;

    primeSample();
    buildFrame(frame, 99u, 900u, 999u, 100u, false);

    escSensorUpdate(fakeClockNowMs());
    mockSerialPlatformQueueRx(ESC_TEST_PORT, frame, (int)sizeof(frame));
    escSensorUpdate(fakeClockNowMs());

    data = escSensorGetData();
    TEST_ASSERT_NOT_NULL(data);
    TEST_ASSERT_EQUAL_UINT8(1u, data->dataAge);
    TEST_ASSERT_EQUAL_INT16(1250, data->voltage);
    TEST_ASSERT_EQUAL_INT32(250, data->current);
}

void test_timeout_ages_the_sample_out(void)
{
    escSensorData_t *data;

    primeSample();
    for (int i = 0; i < 11; ++i) {
        escSensorUpdate(fakeClockNowMs());
        fakeClockAdvanceMs(50u);
        escSensorUpdate(fakeClockNowMs());
        fakeClockAdvanceMs(1u);
    }

    data = escSensorGetData();
    TEST_ASSERT_NOT_NULL(data);
    TEST_ASSERT_TRUE(data->dataAge > ESC_DATA_MAX_AGE);
    TEST_ASSERT_EQUAL_INT16(1250, data->voltage);

    for (int i = 0; i < ESC_DATA_INVALID; ++i) {
        escSensorUpdate(fakeClockNowMs());
        fakeClockAdvanceMs(50u);
        escSensorUpdate(fakeClockNowMs());
        fakeClockAdvanceMs(1u);
    }
    TEST_ASSERT_NULL(escSensorGetData());
}

void test_listen_only_never_writes(void)
{
    primeSample();
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(ESC_TEST_PORT));
    TEST_ASSERT_EQUAL_INT(SERIAL_COMM_SIMPLEX_RX,
                          mockSerialPlatformCommMode(ESC_TEST_PORT));
}

void test_no_binding_stays_idle(void)
{
    serialClose(ESC_TEST_PORT);
    TEST_ASSERT_FALSE(escSensorInit());
    escSensorUpdate(fakeClockNowMs());
    TEST_ASSERT_NULL(escSensorGetData());
    TEST_ASSERT_EQUAL_INT(0, mockSerialPlatformTxPending(ESC_TEST_PORT));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_startup_delay_ignores_frames);
    RUN_TEST(test_frame_decodes_all_fields);
    RUN_TEST(test_frame_split_across_ticks_is_reassembled);
    RUN_TEST(test_compute_rpm_uses_motor_poles_and_rounding);
    RUN_TEST(test_bad_crc_keeps_the_previous_sample);
    RUN_TEST(test_timeout_ages_the_sample_out);
    RUN_TEST(test_listen_only_never_writes);
    RUN_TEST(test_no_binding_stays_idle);
    return UNITY_END();
}
