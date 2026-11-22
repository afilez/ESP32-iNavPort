/*
 * MSP airspeed sensor read path tests.
 *
 * The wire format is the iNav 6.0 MSPv2 native sensor frame:
 *   '$' 'X' '<' flags cmd_lo cmd_hi size_lo size_hi payload... crc8
 * where crc8 is CRC8-DVB-S2 over flags+cmd+size+payload
 * (iNav src/main/msp/msp_serial.c mspSerialEncode()).
 *
 * The payload is mspSensorAirspeedDataMessage_t
 * (iNav src/main/msp/msp_protocol_v2_sensor_msg.h:71-76).
 */

#include "unity.h"
#include "msp_protocol.h"
#include "msp_sensor.h"
#include "fc/hil.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

static uint32_t s_nowMs;

uint32_t platformMillis(void) {
    return s_nowMs;
}

static void feedByte(uint8_t byte) {
    mspProcessByte(byte);
}

static void feedBytes(const uint8_t *data, int len) {
    for (int i = 0; i < len; i++) {
        feedByte(data[i]);
    }
}

static void buildAirspeedMessage(mspSensorAirspeedMessage_t *out, float dpPa,
                                 int16_t tempCentiC) {
    memset(out, 0, sizeof(*out));
    out->instance = 0;
    out->timeMs = s_nowMs;
    out->diffPressurePa = dpPa;
    out->temperature = tempCentiC;
}

static uint8_t v2Crc(const uint8_t *payload, uint16_t size) {
    const uint8_t header[5] = {
        0x00,
        (uint8_t)(MSP2_SENSOR_AIRSPEED & 0xFF),
        (uint8_t)(MSP2_SENSOR_AIRSPEED >> 8),
        (uint8_t)(size & 0xFF),
        (uint8_t)(size >> 8),
    };
    uint8_t crc = mspCrc8DvbS2(0, header, (int)sizeof(header));

    return mspCrc8DvbS2(crc, payload, (int)size);
}

static void feedV2Frame(uint16_t cmd, const uint8_t *payload, uint16_t size,
                        bool corruptCrc) {
    uint8_t header[5] = {
        0x00,
        (uint8_t)(cmd & 0xFF),
        (uint8_t)(cmd >> 8),
        (uint8_t)(size & 0xFF),
        (uint8_t)(size >> 8),
    };
    uint8_t crc = mspCrc8DvbS2(0, header, (int)sizeof(header));

    crc = mspCrc8DvbS2(crc, payload, (int)size);
    if (corruptCrc) {
        crc ^= 0xFF;
    }

    feedByte('$');
    feedByte('X');
    feedByte('<');
    feedBytes(header, (int)sizeof(header));
    feedBytes(payload, (int)size);
    feedByte(crc);
}

static void feedAirspeedFrame(float dpPa, bool corruptCrc) {
    mspSensorAirspeedMessage_t message;

    buildAirspeedMessage(&message, dpPa, 3135);
    feedV2Frame(MSP2_SENSOR_AIRSPEED, (const uint8_t *)&message,
                (uint16_t)sizeof(message), corruptCrc);
}

static void feedV1AirspeedAlias(float dpPa) {
    mspSensorAirspeedMessage_t message;
    uint8_t frame[3 + 2 + sizeof(message) + 1];
    uint8_t checksum = 0;
    int pos = 0;

    buildAirspeedMessage(&message, dpPa, 3135);
    frame[pos++] = '$';
    frame[pos++] = 'M';
    frame[pos++] = '<';
    frame[pos++] = (uint8_t)sizeof(message);
    frame[pos++] = 0x06; /* 8-bit v1 airspeed command, not 0x1F06 */
    memcpy(&frame[pos], &message, sizeof(message));
    pos += (int)sizeof(message);
    for (int i = 3; i < pos; i++) {
        checksum ^= frame[i];
    }
    frame[pos++] = checksum;

    feedBytes(frame, pos);
}

void setUp(void) {
    s_nowMs = 0;
    mspPacketReset();
    mspProtocolStatsReset();
    mspSensorInit();
    hilInit();
}

void tearDown(void) {
    mspPacketReset();
}

void test_msp_sensor_accepts_inav_v2_airspeed_frame(void) {
    s_nowMs = 100;
    feedAirspeedFrame(90.5f, false);

    TEST_ASSERT_EQUAL(MSP_STATE_COMMAND_RECEIVED, mspGetState());
    TEST_ASSERT_EQUAL_UINT8(2, mspGetPacket()->version);
    TEST_ASSERT_EQUAL_UINT16(MSP2_SENSOR_AIRSPEED, mspGetPacket()->cmd);
    TEST_ASSERT_EQUAL_UINT16(sizeof(mspSensorAirspeedMessage_t),
                             mspGetPacket()->dataSize);

    mspSensorProcess();

    TEST_ASSERT_TRUE(mspSensorIsValid());
    TEST_ASSERT_EQUAL_FLOAT(90.5f, mspSensorGetDiffPressure());
    TEST_ASSERT_EQUAL_INT16(3135, mspSensorGetTemperature());
    TEST_ASSERT_EQUAL_UINT32(0, mspSensorGetAgeMs());
    TEST_ASSERT_EQUAL_UINT32(1, mspSensorGetFrameCount());
    TEST_ASSERT_EQUAL_UINT32(0, mspSensorGetChecksumErrorCount());
}

void test_msp_sensor_rejects_bad_checksum_keeps_reading(void) {
    feedAirspeedFrame(90.0f, false);
    mspSensorProcess();
    TEST_ASSERT_EQUAL_FLOAT(90.0f, mspSensorGetDiffPressure());

    s_nowMs = 10;
    feedAirspeedFrame(500.0f, true);
    TEST_ASSERT_EQUAL(MSP_STATE_IDLE, mspGetState());
    mspSensorProcess();

    TEST_ASSERT_TRUE(mspSensorIsValid());
    TEST_ASSERT_EQUAL_FLOAT(90.0f, mspSensorGetDiffPressure());
    TEST_ASSERT_EQUAL_UINT32(1, mspSensorGetFrameCount());
    TEST_ASSERT_EQUAL_UINT32(1, mspSensorGetChecksumErrorCount());
}

void test_msp_sensor_truncated_tail_recovers_next_frame(void) {
    mspSensorAirspeedMessage_t message;
    uint8_t header[5] = {
        0x00,
        (uint8_t)(MSP2_SENSOR_AIRSPEED & 0xFF),
        (uint8_t)(MSP2_SENSOR_AIRSPEED >> 8),
        (uint8_t)sizeof(message),
        0x00,
    };

    buildAirspeedMessage(&message, 123.0f, 3135);
    feedByte('$');
    feedByte('X');
    feedByte('<');
    feedBytes(header, (int)sizeof(header));
    feedBytes((const uint8_t *)&message, (int)sizeof(message));
    TEST_ASSERT_EQUAL(MSP_STATE_CHECKSUM_V2_NATIVE, mspGetState());

    feedAirspeedFrame(456.0f, false);
    TEST_ASSERT_EQUAL(MSP_STATE_COMMAND_RECEIVED, mspGetState());
    mspSensorProcess();

    TEST_ASSERT_TRUE(mspSensorIsValid());
    TEST_ASSERT_EQUAL_FLOAT(456.0f, mspSensorGetDiffPressure());
    TEST_ASSERT_EQUAL_UINT32(1, mspSensorGetFrameCount());
    TEST_ASSERT_EQUAL_UINT32(1, mspSensorGetChecksumErrorCount());
}

void test_msp_sensor_rejects_v1_framing_instead_of_misparsing(void) {
    feedV1AirspeedAlias(999.0f);

    TEST_ASSERT_EQUAL(MSP_STATE_COMMAND_RECEIVED, mspGetState());
    TEST_ASSERT_EQUAL_UINT8(0, mspGetPacket()->version);
    TEST_ASSERT_EQUAL_UINT16(0x06, mspGetPacket()->cmd);

    mspSensorProcess();

    TEST_ASSERT_FALSE(mspSensorIsValid());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, mspSensorGetDiffPressure());
    TEST_ASSERT_EQUAL_UINT32(0, mspSensorGetFrameCount());
    TEST_ASSERT_EQUAL_UINT32(1, mspSensorGetRejectedFrameCount());
}

void test_msp_sensor_rejects_barometer_command(void) {
    uint8_t payload[sizeof(mspSensorAirspeedMessage_t)] = {0};

    payload[5] = 0x00; /* arbitrary barometer pressure bytes */
    feedV2Frame(0x1F05, payload, (uint16_t)sizeof(payload), false);
    TEST_ASSERT_EQUAL(MSP_STATE_COMMAND_RECEIVED, mspGetState());

    mspSensorProcess();

    TEST_ASSERT_FALSE(mspSensorIsValid());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, mspSensorGetDiffPressure());
    TEST_ASSERT_EQUAL_UINT32(1, mspSensorGetRejectedFrameCount());
}

void test_msp_sensor_age_grows_when_stale(void) {
    s_nowMs = 250;
    TEST_ASSERT_EQUAL_UINT32(250, mspSensorGetAgeMs());
    TEST_ASSERT_FALSE(mspSensorIsValid());

    feedAirspeedFrame(90.0f, false);
    mspSensorProcess();
    TEST_ASSERT_TRUE(mspSensorIsValid());

    s_nowMs = 800;
    TEST_ASSERT_FALSE(mspSensorIsValid());
    TEST_ASSERT_EQUAL_UINT32(550, mspSensorGetAgeMs());
    TEST_ASSERT_EQUAL_FLOAT(90.0f, mspSensorGetDiffPressure());
}

void test_msp_sensor_status_string_reports_state(void) {
    const char *status;

    status = mspSensorGetStatusString();
    TEST_ASSERT_NOT_NULL(status);
    TEST_ASSERT_NOT_NULL(strstr(status, "pitot"));
    TEST_ASSERT_NOT_NULL(strstr(status, "no-frame"));

    feedAirspeedFrame(90.0f, false);
    mspSensorProcess();
    status = mspSensorGetStatusString();
    TEST_ASSERT_NOT_NULL(strstr(status, "valid"));

    s_nowMs = 600;
    status = mspSensorGetStatusString();
    TEST_ASSERT_NOT_NULL(strstr(status, "stale"));
}

void test_hil_airspeed_overrides_uart_reading(void) {
    s_nowMs = 100;
    feedAirspeedFrame(90.5f, false);
    mspSensorProcess();
    TEST_ASSERT_TRUE(mspSensorIsValid());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 90.5f, mspSensorGetDiffPressure());

    hilSetActive(true);
    mspSensorInjectAirspeedCms(1000);
    s_nowMs = 150;

    /* iNav pitotmeter.c:241-242 converts the cm/s simulator airspeed to the
     * Bernoulli differential pressure in Pa that every consumer feeds to
     * sqrtf(2 * dp / rho). */
    TEST_ASSERT_TRUE(mspSensorIsValid());
    TEST_ASSERT_TRUE(mspSensorIsCalibrated());
    TEST_ASSERT_TRUE(mspSensorHilAirspeedFresh());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, mspSensorGetPressureZero());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 61.25f, mspSensorGetDiffPressure());
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 1000.0f,
        sqrtf(2.0f * mspSensorGetDiffPressure() / 1.225f) * 100.0f);

    /* A UART frame accepted during HIL stays hidden. */
    s_nowMs = 200;
    feedAirspeedFrame(1000.0f, false);
    mspSensorProcess();
    s_nowMs = 250;
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 61.25f, mspSensorGetDiffPressure());

    hilSetActive(false);
    TEST_ASSERT_FALSE(mspSensorHilAirspeedFresh());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1000.0f, mspSensorGetDiffPressure());
    TEST_ASSERT_FALSE(mspSensorIsCalibrated());
}

void test_hil_airspeed_stale_falls_back_to_uart(void) {
    s_nowMs = 100;
    feedAirspeedFrame(90.5f, false);
    mspSensorProcess();

    hilSetActive(true);
    mspSensorInjectAirspeedCms(1000);
    s_nowMs = 100 + HIL_SAMPLE_TIMEOUT_MS + 1;

    TEST_ASSERT_FALSE(mspSensorHilAirspeedFresh());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 90.5f, mspSensorGetDiffPressure());
    TEST_ASSERT_FALSE(mspSensorIsCalibrated());
}

void test_msp_sensor_pt1_filters_after_calibration(void) {
    const float rc = 1.0f / (2.0f * 3.14159265358979323846f * 0.350f);
    const float dt = 0.100f;
    float expected;

    s_nowMs = 0;
    feedAirspeedFrame(0.0f, false);
    mspSensorProcess();

    s_nowMs = 4100;
    feedAirspeedFrame(0.0f, false);
    mspSensorProcess();
    TEST_ASSERT_TRUE(mspSensorIsCalibrated());

    s_nowMs = 4200;
    feedAirspeedFrame(300.0f, false);
    mspSensorProcess();
    mspSensorUpdate();

    /* iNav filter.c:86-91 pt1FilterApply3 with state_prev = 0. */
    expected = 0.0f + dt / (rc + dt) * (300.0f - 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, expected, mspSensorGetDiffPressure());
}

void test_sensor_packet_api_accepts_airspeed_without_parser_state(void) {
    mspPacket_t packet;
    mspSensorAirspeedMessage_t message;

    memset(&packet, 0, sizeof(packet));
    buildAirspeedMessage(&message, 77.5f, 3000);
    packet.version = 2;
    packet.cmd = MSP2_SENSOR_AIRSPEED;
    packet.dataSize = (uint16_t)sizeof(message);
    memcpy(packet.payload, &message, sizeof(message));

    TEST_ASSERT_TRUE(mspSensorProcessPacket(&packet));
    TEST_ASSERT_EQUAL_FLOAT(77.5f, mspSensorGetDiffPressure());
    TEST_ASSERT_EQUAL_INT16(3000, mspSensorGetTemperature());
    TEST_ASSERT_EQUAL_UINT32(1, mspSensorGetFrameCount());
}

void test_sensor_packet_api_rejects_v1_and_foreign_commands(void) {
    mspPacket_t packet;

    memset(&packet, 0, sizeof(packet));
    packet.version = 0;
    packet.cmd = MSP2_SENSOR_AIRSPEED;
    TEST_ASSERT_FALSE(mspSensorProcessPacket(&packet));
    TEST_ASSERT_EQUAL_UINT32(1, mspSensorGetRejectedFrameCount());

    memset(&packet, 0, sizeof(packet));
    packet.version = 2;
    packet.cmd = 0x1F05;
    TEST_ASSERT_FALSE(mspSensorProcessPacket(&packet));
    TEST_ASSERT_EQUAL_UINT32(2, mspSensorGetRejectedFrameCount());
    TEST_ASSERT_EQUAL_UINT32(0, mspSensorGetFrameCount());
}

int main(void) {
    UNITY_BEGIN();

    RUN_TEST(test_sensor_packet_api_accepts_airspeed_without_parser_state);
    RUN_TEST(test_sensor_packet_api_rejects_v1_and_foreign_commands);
    RUN_TEST(test_msp_sensor_accepts_inav_v2_airspeed_frame);
    RUN_TEST(test_msp_sensor_pt1_filters_after_calibration);
    RUN_TEST(test_msp_sensor_rejects_bad_checksum_keeps_reading);
    RUN_TEST(test_msp_sensor_truncated_tail_recovers_next_frame);
    RUN_TEST(test_msp_sensor_rejects_v1_framing_instead_of_misparsing);
    RUN_TEST(test_msp_sensor_rejects_barometer_command);
    RUN_TEST(test_msp_sensor_age_grows_when_stale);
    RUN_TEST(test_msp_sensor_status_string_reports_state);
    RUN_TEST(test_hil_airspeed_overrides_uart_reading);
    RUN_TEST(test_hil_airspeed_stale_falls_back_to_uart);

    return UNITY_END();
}
