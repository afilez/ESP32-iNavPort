/*
 * ESC telemetry RPM conversion with configured motor_poles.
 *
 * This test binary supplies a strong legacyMotorPoles() owner so the ESC
 * sensor path can be exercised with changing pole counts.  The runtime
 * computeRpm() remains the only entry point used by frame decoding.
 */
#include "unity.h"

#include <string.h>

#include "fake_clock.h"
#include "mock_serial_platform.h"
#include "sensors/esc_sensor.h"
#include "uart/serial_port.h"
#include "uart/uart_config.h"

#define ESC_TEST_PORT 0u

static uint8_t s_motorPoles = 14u;

uint8_t legacyMotorPoles(void);

uint8_t legacyMotorPoles(void)
{
    return s_motorPoles;
}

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
                                115200u, frame8n1(), false, false,
                                SERIAL_COMM_SIMPLEX_RX, NULL));
}

static void enterWaiting(void)
{
    escSensorUpdate(fakeClockNowMs());
    escSensorUpdate(fakeClockNowMs());
}

static void startAndDecodeFrame(uint8_t temperature, uint16_t voltage,
                                uint16_t current, uint16_t erpm)
{
    uint8_t frame[10];

    buildFrame(frame, temperature, voltage, current, erpm, true);
    mockSerialPlatformQueueRx(ESC_TEST_PORT, frame, (int)sizeof(frame));
    enterWaiting();
}

void setUp(void)
{
    s_motorPoles = 14u;
    fakeClockReset(0u);
    serialInit();
    mockSerialPlatformReset();
    openEscPort();
    escSensorInit();
}

void tearDown(void)
{
}

static void advanceToReady(void)
{
    fakeClockAdvanceMs(5000u);
    escSensorUpdate(fakeClockNowMs());
}

static void assertRpmForPoles(int16_t erpm, uint8_t poles, uint32_t expected)
{
    s_motorPoles = poles;
    TEST_ASSERT_EQUAL_UINT32(expected, computeRpm(erpm));
}

void test_fourteen_pole_vectors(void)
{
    TEST_ASSERT_EQUAL_UINT32(0u, computeRpm(0));
    TEST_ASSERT_EQUAL_UINT32(200u, computeRpm(14));
    TEST_ASSERT_EQUAL_UINT32(143u, computeRpm(10));
    TEST_ASSERT_EQUAL_UINT32(257u, computeRpm(18));
}

void test_configured_poles_change_mechanical_rpm(void)
{
    /* 6 poles -> 3 pole pairs */
    assertRpmForPoles(100, 6u, 3333u);
    assertRpmForPoles(-100, 6u, 0xFFFFF2FBu);

    /* 4 poles -> 2 pole pairs */
    assertRpmForPoles(-1, 4u, 0xFFFFFFCEu);
    assertRpmForPoles(1, 4u, 50u);
    assertRpmForPoles(3, 4u, 150u);

    /* 10 poles -> 5 pole pairs */
    assertRpmForPoles(1, 10u, 20u);
    assertRpmForPoles(-1, 10u, 0xFFFFFFECu);

    /* 12 poles -> 6 pole pairs */
    assertRpmForPoles(1, 12u, 17u);
    assertRpmForPoles(-1, 12u, 0xFFFFFFEFu);

    /* 16 poles -> 8 pole pairs */
    assertRpmForPoles(4, 16u, 50u);
    assertRpmForPoles(2, 16u, 25u);
    assertRpmForPoles(1, 16u, 12u);
    assertRpmForPoles(-1, 16u, 0xFFFFFFF4u);

    /* 32 poles -> 16 pole pairs */
    assertRpmForPoles(2, 32u, 12u);
    assertRpmForPoles(-2, 32u, 0xFFFFFFF4u);
    assertRpmForPoles(6, 32u, 38u);
    assertRpmForPoles(-6, 32u, 0xFFFFFFDAu);
}

void test_half_to_even_ties_round_to_even_quotient(void)
{
    /* 32 poles: 12.5 -> 12, 37.5 -> 38; negative mirrors the even rule. */
    assertRpmForPoles(2, 32u, 12u);
    assertRpmForPoles(6, 32u, 38u);
    assertRpmForPoles(-2, 32u, 0xFFFFFFF4u);
    assertRpmForPoles(-6, 32u, 0xFFFFFFDAu);

    /* 16 poles: 12.5 -> 12. */
    assertRpmForPoles(1, 16u, 12u);
    assertRpmForPoles(-1, 16u, 0xFFFFFFF4u);
}

void test_invalid_poles_below_four_fall_back_to_default(void)
{
    static const uint8_t invalid[] = { 0u, 1u, 2u, 3u };

    for (size_t i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i) {
        assertRpmForPoles(18, invalid[i], 257u);
        assertRpmForPoles(10, invalid[i], 143u);
    }
    assertRpmForPoles(18, 4u, 900u);
}

void test_odd_poles_use_integer_pole_pairs(void)
{
    assertRpmForPoles(1, 5u, 50u);      /* floor(5 / 2) = 2 */
    assertRpmForPoles(100, 7u, 3333u);  /* floor(7 / 2) = 3 */
    assertRpmForPoles(127, 255u, 100u); /* floor(255 / 2) = 127 */
}

void test_int16_extreme_values(void)
{
    assertRpmForPoles(32767, 14u, 468100u);
    assertRpmForPoles(-32768, 14u, 0xFFF8DB6Eu);
}

void test_deterministic_helper_vectors_and_invalid_fallback(void)
{
    TEST_ASSERT_EQUAL_UINT32(0u, escSensorComputeRpmForPoles(0, 14u));
    TEST_ASSERT_EQUAL_UINT32(200u, escSensorComputeRpmForPoles(14, 14u));
    TEST_ASSERT_EQUAL_UINT32(143u, escSensorComputeRpmForPoles(10, 14u));
    TEST_ASSERT_EQUAL_UINT32(257u, escSensorComputeRpmForPoles(18, 14u));
    TEST_ASSERT_EQUAL_UINT32(3333u, escSensorComputeRpmForPoles(100, 6u));
    TEST_ASSERT_EQUAL_UINT32(0xFFFFFFCEu,
                             escSensorComputeRpmForPoles(-1, 4u));
    TEST_ASSERT_EQUAL_UINT32(12u, escSensorComputeRpmForPoles(2, 32u));
    TEST_ASSERT_EQUAL_UINT32(0xFFFFFFF4u,
                             escSensorComputeRpmForPoles(-2, 32u));
    TEST_ASSERT_EQUAL_UINT32(20u, escSensorComputeRpmForPoles(1, 10u));
    TEST_ASSERT_EQUAL_UINT32(17u, escSensorComputeRpmForPoles(1, 12u));
    TEST_ASSERT_EQUAL_UINT32(12u, escSensorComputeRpmForPoles(1, 16u));
    TEST_ASSERT_EQUAL_UINT32(257u, escSensorComputeRpmForPoles(18, 0u));
    TEST_ASSERT_EQUAL_UINT32(257u, escSensorComputeRpmForPoles(18, 3u));
}

void test_frame_decode_uses_configured_poles(void)
{
    escSensorData_t *data;

    s_motorPoles = 32u;
    advanceToReady();
    startAndDecodeFrame(42u, 1250u, 250u, 2u);
    data = escSensorGetData();
    TEST_ASSERT_NOT_NULL(data);
    TEST_ASSERT_EQUAL_UINT32(12u, data->rpm);
}

void test_frame_decode_follows_pole_change_between_frames(void)
{
    escSensorData_t *data;

    s_motorPoles = 32u;
    advanceToReady();
    startAndDecodeFrame(42u, 1250u, 250u, 2u);
    data = escSensorGetData();
    TEST_ASSERT_NOT_NULL(data);
    TEST_ASSERT_EQUAL_UINT32(12u, data->rpm);

    s_motorPoles = 6u;
    startAndDecodeFrame(43u, 1200u, 200u, 100u);
    data = escSensorGetData();
    TEST_ASSERT_NOT_NULL(data);
    TEST_ASSERT_EQUAL_UINT32(3333u, data->rpm);
}

void test_frame_decode_invalid_poles_falls_back_to_fourteen(void)
{
    escSensorData_t *data;

    s_motorPoles = 2u;
    advanceToReady();
    startAndDecodeFrame(42u, 1250u, 250u, 18u);
    data = escSensorGetData();
    TEST_ASSERT_NOT_NULL(data);
    TEST_ASSERT_EQUAL_UINT32(257u, data->rpm);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_fourteen_pole_vectors);
    RUN_TEST(test_configured_poles_change_mechanical_rpm);
    RUN_TEST(test_half_to_even_ties_round_to_even_quotient);
    RUN_TEST(test_invalid_poles_below_four_fall_back_to_default);
    RUN_TEST(test_odd_poles_use_integer_pole_pairs);
    RUN_TEST(test_int16_extreme_values);
    RUN_TEST(test_deterministic_helper_vectors_and_invalid_fallback);
    RUN_TEST(test_frame_decode_uses_configured_poles);
    RUN_TEST(test_frame_decode_follows_pole_change_between_frames);
    RUN_TEST(test_frame_decode_invalid_poles_falls_back_to_fourteen);
    return UNITY_END();
}
