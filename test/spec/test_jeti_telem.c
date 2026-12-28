/*
 * P5 Jeti Ex Telemetry encoder, 24-entry sensor table and description/value
 * state core host tests.
 *
 * Contract: docs/fc/components/p5-jeti-ex-telemetry.md sections 3, 4 and 7;
 * design: docs/fc/jeti-exbus-telemetry-design.md section 1.2.
 *
 * Expected wire frames are byte-exact constants derived from iNav 8.0
 * src/main/telemetry/jetiexbus.c (shared CRC8/CRC16 in jeti_exbus_protocol.c).
 */

#include "unity.h"

#include "protocol/jeti/jeti_exbus_protocol.h"
#include "telemetry/jeti_telem.h"

#include <stdint.h>
#include <string.h>

#define TELEM_FRAME_MAX 40u
#define GPS_SENSOR_MASK                                                       \
    ((1u << 10) | (1u << 11) | (1u << 12) | (1u << 13) | (1u << 14) |        \
     (1u << 15) | (1u << 17) | (1u << 18) | (1u << 23))
#define ALL_VALUE_SENSOR_MASK 0x00FEFFFEu

/* iNav telemetry/jetiexbus.c:195-203 enum values (not public API). */
#define TEST_TRANS_ZERO 0u
#define TEST_TRANS_RX_READY 1u
#define TEST_TRANS_RX 2u
#define TEST_TRANS_IS_TX_COMPLETED 3u
#define TEST_TRANS_TX 4u

static const char *const kExpectedLabels[JETI_EX_SENSOR_COUNT] = {
    "INAV D1", "Voltage", "Current", "Altitude", "Capacity", "Power",
    "Roll angle", "Pitch angle", "Heading", "Vario", "GPS Sats",
    "GPS Long", "GPS Lat", "GPS Speed", "GPS H-Distance",
    "GPS H-Direction", "INAV D2", "GPS Heading", "GPS Altitude",
    "G-Force X", "G-Force Y", "G-Force Z", "RPM", "Trip Distance"
};

static const char *const kExpectedUnits[JETI_EX_SENSOR_COUNT] = {
    "", "V", "A", "m", "mAh", "W", "\xB0", "\xB0", "\xB0", "m/s", "",
    "", "", "m/s", "m", "\xB0", "", "\xB0", "m", "", "", "", "", "m"
};

static const uint8_t kExpectedTypes[JETI_EX_SENSOR_COUNT] = {
    EX_TYPE_DES, EX_TYPE_22b, EX_TYPE_22b, EX_TYPE_22b, EX_TYPE_22b,
    EX_TYPE_22b, EX_TYPE_22b, EX_TYPE_22b, EX_TYPE_22b, EX_TYPE_22b,
    EX_TYPE_22b, EX_TYPE_GPS, EX_TYPE_GPS, EX_TYPE_22b, EX_TYPE_22b,
    EX_TYPE_22b, EX_TYPE_DES, EX_TYPE_22b, EX_TYPE_22b, EX_TYPE_22b,
    EX_TYPE_22b, EX_TYPE_22b, EX_TYPE_22b, EX_TYPE_22b
};

static const uint8_t kExpectedDecimals[JETI_EX_SENSOR_COUNT] = {
    DECIMAL_MASK(0), DECIMAL_MASK(2), DECIMAL_MASK(2), DECIMAL_MASK(2),
    DECIMAL_MASK(0), DECIMAL_MASK(0), DECIMAL_MASK(1), DECIMAL_MASK(1),
    DECIMAL_MASK(1), DECIMAL_MASK(2), DECIMAL_MASK(0), DECIMAL_MASK(0),
    DECIMAL_MASK(0), DECIMAL_MASK(2), DECIMAL_MASK(0), DECIMAL_MASK(1),
    DECIMAL_MASK(0), DECIMAL_MASK(1), DECIMAL_MASK(2), DECIMAL_MASK(3),
    DECIMAL_MASK(3), DECIMAL_MASK(3), DECIMAL_MASK(0), DECIMAL_MASK(1)
};

static const uint8_t kFrameInavD1[] = {
    0x3b, 0x01, 0x19, 0x42, 0x3a, 0x11, 0x9f, 0x0f, 0x1e, 0xa4, 0x00, 0x00,
    0x00, 0x00, 0x38, 0x49, 0x4e, 0x41, 0x56, 0x20, 0x44, 0x31, 0x70, 0xc8,
    0x5a
};

static const uint8_t kFrameVoltage[] = {
    0x3b, 0x01, 0x1a, 0x42, 0x3a, 0x12, 0x9f, 0x10, 0x1e, 0xa4, 0x00, 0x00,
    0x00, 0x01, 0x39, 0x56, 0x6f, 0x6c, 0x74, 0x61, 0x67, 0x65, 0x56, 0x07,
    0x0f, 0x98
};

static const uint8_t kFrameHdgDir[] = {
    0x3b, 0x01, 0x22, 0x42, 0x3a, 0x1a, 0x9f, 0x18, 0x1e, 0xa4, 0x00, 0x00,
    0x00, 0x0f, 0x79, 0x47, 0x50, 0x53, 0x20, 0x48, 0x2d, 0x44, 0x69, 0x72,
    0x65, 0x63, 0x74, 0x69, 0x6f, 0x6e, 0xb0, 0x52, 0x87, 0xc2
};

static const uint8_t kFrameInavD2[] = {
    0x3b, 0x01, 0x19, 0x42, 0x3a, 0x11, 0x9f, 0x0f, 0x1e, 0xa4, 0x10, 0x00,
    0x00, 0x00, 0x38, 0x49, 0x4e, 0x41, 0x56, 0x20, 0x44, 0x32, 0xb2, 0x6e,
    0xcf
};

static const uint8_t kFrameGpsHeading[] = {
    0x3b, 0x01, 0x1e, 0x42, 0x3a, 0x16, 0x9f, 0x14, 0x1e, 0xa4, 0x10, 0x00,
    0x00, 0x01, 0x59, 0x47, 0x50, 0x53, 0x20, 0x48, 0x65, 0x61, 0x64, 0x69,
    0x6e, 0x67, 0xb0, 0x76, 0x24, 0x43
};

static const uint8_t kFrameTripDistance[] = {
    0x3b, 0x01, 0x20, 0x42, 0x3a, 0x18, 0x9f, 0x16, 0x1e, 0xa4, 0x10, 0x00,
    0x00, 0x07, 0x69, 0x54, 0x72, 0x69, 0x70, 0x20, 0x44, 0x69, 0x73, 0x74,
    0x61, 0x6e, 0x63, 0x65, 0x6d, 0x98, 0x70, 0x6f
};

static const uint8_t kFrameValueGroup1to4[] = {
    0x3b, 0x01, 0x20, 0x42, 0x3a, 0x18, 0x9f, 0x56, 0x1e, 0xa4, 0x00, 0x00,
    0x00, 0x14, 0xd2, 0x04, 0x40, 0x24, 0x37, 0x02, 0x40, 0x34, 0x85, 0xff,
    0xdf, 0x44, 0x7a, 0x03, 0x00, 0xc5, 0x73, 0xb8
};

static const uint8_t kFrameValueGroup15[] = {
    0x3b, 0x01, 0x14, 0x42, 0x3a, 0x0c, 0x9f, 0x4a, 0x1e, 0xa4, 0x00, 0x00,
    0x00, 0xf4, 0x00, 0x00, 0x20, 0xac, 0x57, 0x6d
};

static const uint8_t kFrameValueGpsPair[] = {
    0x3b, 0x01, 0x1a, 0x42, 0x3a, 0x12, 0x9f, 0x50, 0x1e, 0xa4, 0x00, 0x00,
    0x00, 0xb9, 0x04, 0x51, 0x0c, 0x60, 0xc9, 0xef, 0x1c, 0x2f, 0x00, 0x07,
    0x12, 0xf8
};

static const uint8_t kFrameValueGforceDec3[] = {
    0x3b, 0x01, 0x14, 0x42, 0x3a, 0x0c, 0x9f, 0x4a, 0x1e, 0xa4, 0x10, 0x00,
    0x00, 0x34, 0xff, 0xff, 0x7f, 0xb3, 0x30, 0xc6
};

static const uint8_t kFrameValuePayloadBoundary[] = {
    0x3b, 0x01, 0x1d, 0x42, 0x3a, 0x15, 0x9f, 0x53, 0x1e, 0xa4, 0x00, 0x00,
    0x00, 0x14, 0x00, 0x00, 0x40, 0x24, 0x00, 0x00, 0x40, 0xb9, 0x00, 0x00,
    0x00, 0x00, 0x9f, 0xea, 0xf0
};

static uint32_t s_enableMask;
static bool s_gpsFeature;
static bool s_gpsAvailable;
static int32_t s_providerValues[JETI_EX_SENSOR_COUNT];
static uint8_t s_providerLastRequested;

static uint32_t testEnableMask(void)
{
    return s_enableMask;
}

static bool testGpsFeature(void)
{
    return s_gpsFeature;
}

static bool testGpsAvailable(void)
{
    return s_gpsAvailable;
}

static int32_t testValueProvider(uint8_t sensor)
{
    s_providerLastRequested = sensor;
    if (sensor < JETI_EX_SENSOR_COUNT) {
        return s_providerValues[sensor];
    }
    return -1;
}

static void initExTemplate(uint8_t frame[TELEM_FRAME_MAX])
{
    uint8_t *ex = &frame[EXBUS_HEADER_DATA];

    memset(frame, 0, TELEM_FRAME_MAX);
    frame[EXBUS_HEADER_SYNC] = 0x3b;
    frame[EXBUS_HEADER_REQ] = 0x01;
    frame[EXBUS_HEADER_DATA_ID] = EXBUS_EX_REQUEST;
    ex[0] = 0x9f;
    ex[2] = 0x1e;
    ex[3] = 0xa4;
    ex[4] = 0x00;
    ex[5] = 0x00;
    ex[6] = 0x00;
}

static uint8_t buildTextFrame(uint8_t packetId, uint8_t messageId,
                              uint8_t frame[TELEM_FRAME_MAX])
{
    initExTemplate(frame);
    createExTelemetryTextMessage(&frame[EXBUS_HEADER_DATA], messageId,
                                 &jetiExSensors[messageId]);
    createExBusMessage(frame, &frame[EXBUS_HEADER_DATA], packetId);
    return frame[EXBUS_HEADER_MSG_LEN];
}

static void assertFrameValidCrc(const uint8_t *frame, uint8_t len)
{
    TEST_ASSERT_EQUAL_UINT8(len, frame[EXBUS_HEADER_MSG_LEN]);
    TEST_ASSERT_EQUAL_UINT8((uint8_t)((frame[EXBUS_HEADER_DATA +
                                         1] & 0x3fu) + 2u),
                            frame[EXBUS_HEADER_SUBLEN]);
    TEST_ASSERT_EQUAL_HEX16(0u,
                            jetiExBusCalcCRC16((uint8_t *)frame, len));
    TEST_ASSERT_EQUAL_UINT8((uint8_t)(frame[EXBUS_HEADER_DATA + 1] &
                                      0x3fu),
                            frame[EXBUS_HEADER_SUBLEN] - 2u);
    TEST_ASSERT_EQUAL_UINT8((uint8_t)(frame[EXBUS_HEADER_MSG_LEN] -
                                      EXBUS_OVERHEAD),
                            frame[EXBUS_HEADER_SUBLEN]);
}

void setUp(void)
{
    s_enableMask = 0u;
    s_gpsFeature = false;
    s_gpsAvailable = false;
    s_providerLastRequested = 0xffu;
    memset(s_providerValues, 0, sizeof(s_providerValues));
    jetiTelemTestSetHooks(testEnableMask, testGpsFeature, testGpsAvailable,
                          testValueProvider);
}

void tearDown(void)
{
}

void test_sensor_table_matches_inav(void)
{
    uint8_t desCount = 0u;
    uint8_t valueCount = 0u;

    TEST_ASSERT_EQUAL_INT(24, JETI_EX_SENSOR_COUNT);
    TEST_ASSERT_EQUAL_HEX8(0x00, DECIMAL_MASK(0));
    TEST_ASSERT_EQUAL_HEX8(0x20, DECIMAL_MASK(1));
    TEST_ASSERT_EQUAL_HEX8(0x40, DECIMAL_MASK(2));
    TEST_ASSERT_EQUAL_HEX8(0x60, DECIMAL_MASK(3));
    TEST_ASSERT_EQUAL_HEX8(0x00, EX_TYPE_6b);
    TEST_ASSERT_EQUAL_HEX8(0x01, EX_TYPE_14b);
    TEST_ASSERT_EQUAL_HEX8(0x04, EX_TYPE_22b);
    TEST_ASSERT_EQUAL_HEX8(0x05, EX_TYPE_DT);
    TEST_ASSERT_EQUAL_HEX8(0x08, EX_TYPE_30b);
    TEST_ASSERT_EQUAL_HEX8(0x09, EX_TYPE_GPS);
    TEST_ASSERT_EQUAL_HEX8(0xff, EX_TYPE_DES);

    for (uint8_t i = 0u; i < JETI_EX_SENSOR_COUNT; i++) {
        TEST_ASSERT_EQUAL_STRING(kExpectedLabels[i], jetiExSensors[i].label);
        TEST_ASSERT_EQUAL_STRING(kExpectedUnits[i], jetiExSensors[i].unit);
        TEST_ASSERT_EQUAL_UINT8(kExpectedTypes[i],
                                jetiExSensors[i].exDataType);
        TEST_ASSERT_EQUAL_UINT8(kExpectedDecimals[i],
                                jetiExSensors[i].decimals);
        if (jetiExSensors[i].exDataType == EX_TYPE_DES) {
            desCount++;
        } else {
            valueCount++;
        }
    }
    TEST_ASSERT_EQUAL_UINT8(2u, desCount);
    TEST_ASSERT_EQUAL_UINT8(22u, valueCount);
    TEST_ASSERT_EQUAL_UINT8(EX_TYPE_DES, jetiExSensors[0].exDataType);
    TEST_ASSERT_EQUAL_UINT8(EX_TYPE_DES, jetiExSensors[16].exDataType);
    TEST_ASSERT_EQUAL_STRING("INAV D1", jetiExSensors[0].label);
    TEST_ASSERT_EQUAL_STRING("INAV D2", jetiExSensors[16].label);
    TEST_ASSERT_EQUAL_STRING("Trip Distance", jetiExSensors[23].label);
    TEST_ASSERT_EQUAL_STRING("m", jetiExSensors[23].unit);
    TEST_ASSERT_EQUAL_UINT8(EX_TYPE_22b, jetiExSensors[23].exDataType);
    TEST_ASSERT_EQUAL_UINT8(DECIMAL_MASK(1), jetiExSensors[23].decimals);
}

void test_init_template_and_state(void)
{
    static const uint8_t expectedTemplate[TELEM_FRAME_MAX] = {
        0x3b, 0x01, 0x00, 0x00, 0x3a, 0x00, 0x9f, 0x00, 0x1e, 0xa4, 0x00, 0x00,
        0x00
    };

    jetiTelemInit();
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expectedTemplate, jetiTelemTestFrame(),
                                  sizeof(expectedTemplate));
    TEST_ASSERT_EQUAL_HEX32(0u, jetiTelemTestEnabledMask());
    TEST_ASSERT_EQUAL_UINT8(0xffu, jetiTelemTestRequestLoop());
    TEST_ASSERT_EQUAL_UINT8(0xffu, jetiTelemTestDescriptionCounter());
    TEST_ASSERT_EQUAL_UINT8(JETI_EX_SENSOR_COUNT,
                            jetiTelemTestFirstActiveSensor());
    TEST_ASSERT_FALSE(jetiTelemTestHasActiveValueSensor());
    TEST_ASSERT_EQUAL_UINT8(JETI_EX_SENSOR_COUNT, jetiTelemTestItem());
    TEST_ASSERT_TRUE(jetiTelemTestAllSensorsActive());
    TEST_ASSERT_TRUE(jetiTelemTestInitialized());
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_RX, jetiTelemTestTransceiveState());

    s_enableMask = (1u << 1) | (1u << 2);
    s_gpsFeature = false;
    jetiTelemInit();
    TEST_ASSERT_EQUAL_HEX32(s_enableMask, jetiTelemTestEnabledMask());
    TEST_ASSERT_EQUAL_UINT8(1u, jetiTelemTestFirstActiveSensor());
    TEST_ASSERT_TRUE(jetiTelemTestHasActiveValueSensor());
    TEST_ASSERT_EQUAL_UINT8(1u, jetiTelemTestItem());
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expectedTemplate, jetiTelemTestFrame(),
                                  sizeof(expectedTemplate));

    s_enableMask = (1u << 1);
    s_gpsFeature = true;
    jetiTelemInit();
    TEST_ASSERT_EQUAL_HEX32((1u << 1) | GPS_SENSOR_MASK,
                            jetiTelemTestEnabledMask());
    TEST_ASSERT_EQUAL_UINT8(1u, jetiTelemTestFirstActiveSensor());
    TEST_ASSERT_TRUE(jetiTelemTestHasActiveValueSensor());
    TEST_ASSERT_EQUAL_UINT8(1u, jetiTelemTestItem());
}

void test_text_messages_byte_exact_and_device_grouping(void)
{
    uint8_t frame[TELEM_FRAME_MAX];
    uint8_t len;

    len = buildTextFrame(0x42, 0, frame);
    TEST_ASSERT_EQUAL_UINT8(sizeof(kFrameInavD1), len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(kFrameInavD1, frame, sizeof(kFrameInavD1));
    assertFrameValidCrc(frame, len);

    len = buildTextFrame(0x42, 1, frame);
    TEST_ASSERT_EQUAL_UINT8(sizeof(kFrameVoltage), len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(kFrameVoltage, frame, sizeof(kFrameVoltage));
    assertFrameValidCrc(frame, len);

    len = buildTextFrame(0x42, 15, frame);
    TEST_ASSERT_EQUAL_UINT8(sizeof(kFrameHdgDir), len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(kFrameHdgDir, frame, sizeof(kFrameHdgDir));
    assertFrameValidCrc(frame, len);
    TEST_ASSERT_EQUAL_UINT8(34u, len);
    TEST_ASSERT_EQUAL_UINT8(0x1au, frame[EXBUS_HEADER_SUBLEN]);

    len = buildTextFrame(0x42, 16, frame);
    TEST_ASSERT_EQUAL_UINT8(sizeof(kFrameInavD2), len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(kFrameInavD2, frame, sizeof(kFrameInavD2));
    assertFrameValidCrc(frame, len);

    len = buildTextFrame(0x42, 17, frame);
    TEST_ASSERT_EQUAL_UINT8(sizeof(kFrameGpsHeading), len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(kFrameGpsHeading, frame,
                                  sizeof(kFrameGpsHeading));
    assertFrameValidCrc(frame, len);

    len = buildTextFrame(0x42, 23, frame);
    TEST_ASSERT_EQUAL_UINT8(sizeof(kFrameTripDistance), len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(kFrameTripDistance, frame,
                                  sizeof(kFrameTripDistance));
    assertFrameValidCrc(frame, len);
}

void test_value_message_int22_mask_and_payload_group(void)
{
    uint8_t frame[TELEM_FRAME_MAX];
    uint8_t next;

    s_providerValues[1] = 1234;
    s_providerValues[2] = 567;
    s_providerValues[3] = -123;
    s_providerValues[4] = 890;
    s_enableMask = (1u << 1) | (1u << 2) | (1u << 3) | (1u << 4);
    jetiTelemInit();

    initExTemplate(frame);
    next = createExTelemetryValueMessage(&frame[EXBUS_HEADER_DATA], 1u);
    createExBusMessage(frame, &frame[EXBUS_HEADER_DATA], 0x42);
    TEST_ASSERT_EQUAL_UINT8(1u, next);
    TEST_ASSERT_EQUAL_UINT8(sizeof(kFrameValueGroup1to4),
                            frame[EXBUS_HEADER_MSG_LEN]);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(kFrameValueGroup1to4, frame,
                                  sizeof(kFrameValueGroup1to4));
    assertFrameValidCrc(frame, frame[EXBUS_HEADER_MSG_LEN]);
    TEST_ASSERT_EQUAL_UINT8(4u, s_providerLastRequested);
}

void test_value_message_decimals_and_payload_truncation(void)
{
    uint8_t frame[TELEM_FRAME_MAX];
    uint8_t next;

    s_providerValues[19] = 0x1fffff;
    s_enableMask = (1u << 19);
    jetiTelemInit();

    initExTemplate(frame);
    next = createExTelemetryValueMessage(&frame[EXBUS_HEADER_DATA], 19u);
    createExBusMessage(frame, &frame[EXBUS_HEADER_DATA], 0x42);
    TEST_ASSERT_EQUAL_UINT8(19u, next);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(kFrameValueGforceDec3, frame,
                                  sizeof(kFrameValueGforceDec3));
    assertFrameValidCrc(frame, frame[EXBUS_HEADER_MSG_LEN]);

    /* Mask 1/2/11/12: after item 11 the next GPS item length (4) makes
     * (offset 13) + 4 + 1 >= EXTEL_MAX_PAYLOAD (18), so item 12 is not
     * written and is returned as the next item. */
    s_providerValues[1] = 0;
    s_providerValues[2] = 0;
    s_providerValues[11] = 0;
    s_providerValues[12] = 0;
    s_enableMask = (1u << 1) | (1u << 2);
    jetiTelemInit();
    jetiTelemTestSetEnabledMask((1u << 1) | (1u << 2) | (1u << 11) |
                                (1u << 12));

    initExTemplate(frame);
    next = createExTelemetryValueMessage(&frame[EXBUS_HEADER_DATA], 1u);
    createExBusMessage(frame, &frame[EXBUS_HEADER_DATA], 0x42);
    TEST_ASSERT_EQUAL_UINT8(12u, next);
    TEST_ASSERT_EQUAL_UINT8(sizeof(kFrameValuePayloadBoundary),
                            frame[EXBUS_HEADER_MSG_LEN]);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(kFrameValuePayloadBoundary, frame,
                                  sizeof(kFrameValuePayloadBoundary));
    assertFrameValidCrc(frame, frame[EXBUS_HEADER_MSG_LEN]);

    /* All 22 value sensors: payload truncates after items 1..4 and returns
     * item 5 as the next item. */
    s_enableMask = (1u << 1) | (1u << 2);
    jetiTelemInit();
    jetiTelemTestSetEnabledMask(ALL_VALUE_SENSOR_MASK);
    initExTemplate(frame);
    next = createExTelemetryValueMessage(&frame[EXBUS_HEADER_DATA], 1u);
    createExBusMessage(frame, &frame[EXBUS_HEADER_DATA], 0x42);
    TEST_ASSERT_EQUAL_UINT8(5u, next);
    TEST_ASSERT_EQUAL_UINT8(32u, frame[EXBUS_HEADER_MSG_LEN]);
    TEST_ASSERT_EQUAL_UINT8(0x14u, frame[EXBUS_HEADER_DATA + 7]);
    assertFrameValidCrc(frame, frame[EXBUS_HEADER_MSG_LEN]);
}

void test_value_message_device_id_nibble_boundary_and_gps_raw(void)
{
    uint8_t frame[TELEM_FRAME_MAX];
    uint8_t next;

    /* Item 15 is the last sensor of device 0; item 17 begins device 1. */
    s_providerValues[15] = 0;
    s_providerValues[17] = 0;
    s_enableMask = (1u << 15);
    jetiTelemInit();
    jetiTelemTestSetEnabledMask((1u << 15) | (1u << 17));

    initExTemplate(frame);
    next = createExTelemetryValueMessage(&frame[EXBUS_HEADER_DATA], 15u);
    createExBusMessage(frame, &frame[EXBUS_HEADER_DATA], 0x42);
    TEST_ASSERT_EQUAL_UINT8(17u, next);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(kFrameValueGroup15, frame,
                                  sizeof(kFrameValueGroup15));
    TEST_ASSERT_EQUAL_UINT8(0x00u, frame[EXBUS_HEADER_DATA + 4]);
    assertFrameValidCrc(frame, frame[EXBUS_HEADER_MSG_LEN]);

    initExTemplate(frame);
    next = createExTelemetryValueMessage(&frame[EXBUS_HEADER_DATA], next);
    createExBusMessage(frame, &frame[EXBUS_HEADER_DATA], 0x42);
    TEST_ASSERT_EQUAL_UINT8(15u, next);
    TEST_ASSERT_EQUAL_UINT8(0x10u, frame[EXBUS_HEADER_DATA + 4]);
    TEST_ASSERT_EQUAL_UINT8(0x14u, frame[EXBUS_HEADER_DATA + 7]);
    assertFrameValidCrc(frame, frame[EXBUS_HEADER_MSG_LEN]);

    /* GPS coordinate items are raw 4-byte values without the 0x9F mask. */
    s_providerValues[11] = (int32_t)calcGpsDDMMmmm(-123456789, true);
    s_providerValues[12] = (int32_t)calcGpsDDMMmmm(471234567, false);
    s_enableMask = (1u << 11);
    jetiTelemInit();
    jetiTelemTestSetEnabledMask((1u << 11) | (1u << 12));

    initExTemplate(frame);
    next = createExTelemetryValueMessage(&frame[EXBUS_HEADER_DATA], 11u);
    createExBusMessage(frame, &frame[EXBUS_HEADER_DATA], 0x42);
    TEST_ASSERT_EQUAL_UINT8(11u, next);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(kFrameValueGpsPair, frame,
                                  sizeof(kFrameValueGpsPair));
    assertFrameValidCrc(frame, frame[EXBUS_HEADER_MSG_LEN]);
}

void test_gps_compression_boundaries(void)
{
    TEST_ASSERT_EQUAL_HEX32(0x00000000u, calcGpsDDMMmmm(0, false));
    TEST_ASSERT_EQUAL_HEX32(0x002f1cefu, calcGpsDDMMmmm(471234567, false));
    TEST_ASSERT_EQUAL_HEX32(0x402f1cefu, calcGpsDDMMmmm(-471234567, false));
    TEST_ASSERT_EQUAL_HEX32(0x202f1cefu, calcGpsDDMMmmm(471234567, true));
    TEST_ASSERT_EQUAL_HEX32(0x602f1cefu, calcGpsDDMMmmm(-471234567, true));
    TEST_ASSERT_EQUAL_HEX32(0x40000000u, calcGpsDDMMmmm(-1, false));
    TEST_ASSERT_EQUAL_HEX32(0x00010009u, calcGpsDDMMmmm(10001666, false));
    TEST_ASSERT_EQUAL_HEX32(0x0001000au, calcGpsDDMMmmm(10001667, false));
    TEST_ASSERT_EQUAL_HEX32(0x0000ea5fu, calcGpsDDMMmmm(9999999, false));
    TEST_ASSERT_EQUAL_HEX32(0x00010000u, calcGpsDDMMmmm(10000000, false));
    TEST_ASSERT_EQUAL_HEX32(0x20b40000u, calcGpsDDMMmmm(1800000000, true));
    TEST_ASSERT_EQUAL_HEX32(0x60b40000u, calcGpsDDMMmmm(-1800000000, true));
    TEST_ASSERT_EQUAL_HEX32(0x405a0000u, calcGpsDDMMmmm(-900000000, false));
}

void test_description_255_loop_preserves_inav_d1_d2(void)
{
    const uint8_t *frame;
    uint8_t len;
    uint8_t idx;

    s_enableMask = ALL_VALUE_SENSOR_MASK & ~GPS_SENSOR_MASK;
    s_gpsFeature = false;
    jetiTelemInit();
    jetiTelemTestSetEnabledMask(ALL_VALUE_SENSOR_MASK);
    TEST_ASSERT_EQUAL_UINT8(0xffu, jetiTelemTestRequestLoop());
    TEST_ASSERT_EQUAL_UINT8(0xffu, jetiTelemTestDescriptionCounter());
    TEST_ASSERT_EQUAL_UINT8(1u, jetiTelemTestFirstActiveSensor());
    TEST_ASSERT_EQUAL_UINT8(1u, jetiTelemTestItem());

    for (uint16_t call = 0u; call < 255u; call++) {
        len = jetiTelemTestBuildReply(0x42);
        frame = jetiTelemTestFrame();
        idx = (uint8_t)(call % JETI_EX_SENSOR_COUNT);
        TEST_ASSERT_NOT_EQUAL(0u, len);
        TEST_ASSERT_EQUAL_HEX8(0x3bu, frame[EXBUS_HEADER_SYNC]);
        TEST_ASSERT_EQUAL_HEX8(0x01u, frame[EXBUS_HEADER_REQ]);
        TEST_ASSERT_EQUAL_HEX8(0x3au, frame[EXBUS_HEADER_DATA_ID]);
        TEST_ASSERT_EQUAL_HEX8(0x9fu, frame[EXBUS_HEADER_DATA]);
        TEST_ASSERT_EQUAL_HEX8(0x42u, frame[EXBUS_HEADER_PACKET_ID]);
        TEST_ASSERT_TRUE(frame[EXBUS_HEADER_DATA + 1] < 0x40u);
        TEST_ASSERT_EQUAL_UINT8(idx,
                                jetiTelemTestDescriptionCounter());
        TEST_ASSERT_EQUAL_UINT8((uint8_t)(254u - call),
                                jetiTelemTestRequestLoop());
        TEST_ASSERT_EQUAL_UINT8(1u, jetiTelemTestFirstActiveSensor());
        TEST_ASSERT_TRUE(jetiTelemTestHasActiveValueSensor());
        TEST_ASSERT_TRUE(jetiTelemTestAllSensorsActive());
        TEST_ASSERT_EQUAL_HEX16(0u,
                                jetiExBusCalcCRC16((uint8_t *)frame, len));

        if (idx == 0u) {
            TEST_ASSERT_EQUAL_UINT8(sizeof(kFrameInavD1), len);
            TEST_ASSERT_EQUAL_UINT8_ARRAY(kFrameInavD1, frame,
                                          sizeof(kFrameInavD1));
        } else if (idx == 1u) {
            TEST_ASSERT_EQUAL_UINT8(sizeof(kFrameVoltage), len);
            TEST_ASSERT_EQUAL_UINT8_ARRAY(kFrameVoltage, frame,
                                          sizeof(kFrameVoltage));
        } else if (idx == 15u) {
            TEST_ASSERT_EQUAL_UINT8(sizeof(kFrameHdgDir), len);
            TEST_ASSERT_EQUAL_UINT8_ARRAY(kFrameHdgDir, frame,
                                          sizeof(kFrameHdgDir));
        } else if (idx == 16u) {
            TEST_ASSERT_EQUAL_UINT8(sizeof(kFrameInavD2), len);
            TEST_ASSERT_EQUAL_UINT8_ARRAY(kFrameInavD2, frame,
                                          sizeof(kFrameInavD2));
        } else if (idx == 23u) {
            TEST_ASSERT_EQUAL_UINT8(sizeof(kFrameTripDistance), len);
            TEST_ASSERT_EQUAL_UINT8_ARRAY(kFrameTripDistance, frame,
                                          sizeof(kFrameTripDistance));
        }
    }

    TEST_ASSERT_EQUAL_UINT8(0u, jetiTelemTestRequestLoop());
    TEST_ASSERT_EQUAL_UINT8(14u, jetiTelemTestDescriptionCounter());
    TEST_ASSERT_EQUAL_UINT8(1u, jetiTelemTestItem());
    TEST_ASSERT_TRUE(jetiTelemTestAllSensorsActive());
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_IS_TX_COMPLETED,
                            jetiTelemTestTransceiveState());

    len = jetiTelemTestBuildReply(0x42);
    frame = jetiTelemTestFrame();
    TEST_ASSERT_EQUAL_UINT8(32u, len);
    TEST_ASSERT_EQUAL_HEX8(0x40u, (uint8_t)(frame[EXBUS_HEADER_DATA + 1] &
                                            0xc0u));
    TEST_ASSERT_EQUAL_HEX8(0x42u, frame[EXBUS_HEADER_PACKET_ID]);
    TEST_ASSERT_EQUAL_UINT8(5u, jetiTelemTestItem());
    TEST_ASSERT_EQUAL_UINT8(0x14u, frame[EXBUS_HEADER_DATA + 7]);
    TEST_ASSERT_EQUAL_HEX16(0u, jetiExBusCalcCRC16((uint8_t *)frame, len));
}

void test_gps_only_description_disable_sentinel_and_recovery(void)
{
    const uint8_t *frame;
    uint8_t before[TELEM_FRAME_MAX];
    uint8_t len;
    bool seenD1 = false;
    bool seenD2 = false;

    s_enableMask = 0u;
    s_gpsFeature = true;
    s_gpsAvailable = false;
    jetiTelemInit();
    TEST_ASSERT_EQUAL_HEX32(GPS_SENSOR_MASK, jetiTelemTestEnabledMask());
    TEST_ASSERT_EQUAL_UINT8(10u, jetiTelemTestFirstActiveSensor());
    TEST_ASSERT_TRUE(jetiTelemTestHasActiveValueSensor());
    TEST_ASSERT_EQUAL_UINT8(10u, jetiTelemTestItem());
    TEST_ASSERT_TRUE(jetiTelemTestAllSensorsActive());

    for (uint16_t call = 0u; call < 255u; call++) {
        len = jetiTelemTestBuildReply(0x42);
        frame = jetiTelemTestFrame();
        TEST_ASSERT_NOT_EQUAL(0u, len);
        TEST_ASSERT_TRUE(frame[EXBUS_HEADER_DATA + 1] < 0x40u);
        TEST_ASSERT_EQUAL_HEX16(0u,
                                jetiExBusCalcCRC16((uint8_t *)frame, len));
        if (jetiTelemTestDescriptionCounter() == 0u) {
            TEST_ASSERT_EQUAL_UINT8(sizeof(kFrameInavD1), len);
            TEST_ASSERT_EQUAL_UINT8_ARRAY(kFrameInavD1, frame,
                                          sizeof(kFrameInavD1));
            seenD1 = true;
        } else if (jetiTelemTestDescriptionCounter() == 16u) {
            TEST_ASSERT_EQUAL_UINT8(sizeof(kFrameInavD2), len);
            TEST_ASSERT_EQUAL_UINT8_ARRAY(kFrameInavD2, frame,
                                          sizeof(kFrameInavD2));
            seenD2 = true;
        }
    }
    TEST_ASSERT_TRUE(seenD1);
    TEST_ASSERT_TRUE(seenD2);

    TEST_ASSERT_EQUAL_UINT8(0u, jetiTelemTestRequestLoop());
    TEST_ASSERT_EQUAL_HEX32(0u, jetiTelemTestEnabledMask());
    TEST_ASSERT_EQUAL_UINT8(JETI_EX_SENSOR_COUNT,
                            jetiTelemTestFirstActiveSensor());
    TEST_ASSERT_FALSE(jetiTelemTestHasActiveValueSensor());
    TEST_ASSERT_EQUAL_UINT8(JETI_EX_SENSOR_COUNT, jetiTelemTestItem());
    TEST_ASSERT_FALSE(jetiTelemTestAllSensorsActive());

    /* The D26 no-active-value path keeps RX state, writes nothing and sends
     * no value message. */
    jetiTelemTestSetTransceiveState(TEST_TRANS_RX);
    memcpy(before, jetiTelemTestFrame(), sizeof(before));
    len = jetiTelemTestBuildReply(0x42);
    frame = jetiTelemTestFrame();
    TEST_ASSERT_EQUAL_UINT8(0u, len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(before, frame, sizeof(before));
    TEST_ASSERT_EQUAL_UINT8(JETI_EX_SENSOR_COUNT, jetiTelemTestItem());
    TEST_ASSERT_EQUAL_HEX32(0u, jetiTelemTestEnabledMask());
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_RX, jetiTelemTestTransceiveState());

    len = jetiTelemTestBuildReply(0x42);
    TEST_ASSERT_EQUAL_UINT8(0u, len);
    TEST_ASSERT_EQUAL_UINT8(JETI_EX_SENSOR_COUNT, jetiTelemTestItem());

    /* A later GPS communication/fix re-enables the GPS group and sends. */
    s_gpsAvailable = true;
    len = jetiTelemTestBuildReply(0x42);
    frame = jetiTelemTestFrame();
    TEST_ASSERT_NOT_EQUAL(0u, len);
    TEST_ASSERT_EQUAL_HEX32(GPS_SENSOR_MASK, jetiTelemTestEnabledMask());
    TEST_ASSERT_TRUE(jetiTelemTestHasActiveValueSensor());
    TEST_ASSERT_TRUE(jetiTelemTestAllSensorsActive());
    TEST_ASSERT_EQUAL_UINT8(10u, jetiTelemTestFirstActiveSensor());
    TEST_ASSERT_EQUAL_UINT8(13u, jetiTelemTestItem());
    TEST_ASSERT_EQUAL_UINT8(30u, len);
    TEST_ASSERT_EQUAL_HEX8(0x40u, (uint8_t)(frame[EXBUS_HEADER_DATA + 1] &
                                            0xc0u));
    TEST_ASSERT_EQUAL_HEX8(0x42u, frame[EXBUS_HEADER_PACKET_ID]);
    TEST_ASSERT_EQUAL_UINT8(0xa4u, frame[EXBUS_HEADER_DATA + 7]);
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_IS_TX_COMPLETED,
                            jetiTelemTestTransceiveState());
    TEST_ASSERT_EQUAL_HEX16(0u, jetiExBusCalcCRC16((uint8_t *)frame, len));
}

void test_exbus_wrapper_packet_echo_and_crc16(void)
{
    uint8_t frame[TELEM_FRAME_MAX];
    uint8_t len;
    uint16_t crc;

    len = buildTextFrame(0x00, 0, frame);
    TEST_ASSERT_EQUAL_HEX8(0x00u, frame[EXBUS_HEADER_PACKET_ID]);
    assertFrameValidCrc(frame, len);

    len = buildTextFrame(0x77, 17, frame);
    TEST_ASSERT_EQUAL_HEX8(0x77u, frame[EXBUS_HEADER_PACKET_ID]);
    TEST_ASSERT_EQUAL_HEX8((uint8_t)((frame[EXBUS_HEADER_DATA + 1] & 0x3fu) +
                                     2u),
                           frame[EXBUS_HEADER_SUBLEN]);
    TEST_ASSERT_EQUAL_HEX8((uint8_t)(EXBUS_OVERHEAD +
                                     frame[EXBUS_HEADER_SUBLEN]),
                           frame[EXBUS_HEADER_MSG_LEN]);
    crc = jetiExBusCalcCRC16(frame, (uint8_t)(len - EXBUS_CRC_LEN));
    TEST_ASSERT_EQUAL_HEX8((uint8_t)(crc & 0xffu),
                           frame[len - EXBUS_CRC_LEN]);
    TEST_ASSERT_EQUAL_HEX8((uint8_t)(crc >> 8),
                           frame[len - EXBUS_CRC_LEN + 1u]);
    TEST_ASSERT_EQUAL_HEX16(0u, jetiExBusCalcCRC16(frame, len));
}

void test_get_sensor_value_defaults_and_injected_provider(void)
{
    jetiTelemTestSetHooks(NULL, NULL, NULL, NULL);
    jetiTelemInit();
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(1u));
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(17u));
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(23u));
    TEST_ASSERT_EQUAL_INT32(-1, getSensorValue(0u));
    TEST_ASSERT_EQUAL_INT32(-1, getSensorValue(16u));
    TEST_ASSERT_EQUAL_INT32(-1, getSensorValue(JETI_EX_SENSOR_COUNT));
    TEST_ASSERT_EQUAL_INT32(-1, getSensorValue(255u));

    s_providerValues[1] = 12345;
    s_providerValues[23] = 0;
    jetiTelemTestSetHooks(testEnableMask, testGpsFeature, testGpsAvailable,
                          testValueProvider);
    TEST_ASSERT_EQUAL_INT32(12345, getSensorValue(1u));
    TEST_ASSERT_EQUAL_UINT8(1u, s_providerLastRequested);
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(23u));
    TEST_ASSERT_EQUAL_UINT8(23u, s_providerLastRequested);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_sensor_table_matches_inav);
    RUN_TEST(test_init_template_and_state);
    RUN_TEST(test_text_messages_byte_exact_and_device_grouping);
    RUN_TEST(test_value_message_int22_mask_and_payload_group);
    RUN_TEST(test_value_message_decimals_and_payload_truncation);
    RUN_TEST(test_value_message_device_id_nibble_boundary_and_gps_raw);
    RUN_TEST(test_gps_compression_boundaries);
    RUN_TEST(test_description_255_loop_preserves_inav_d1_d2);
    RUN_TEST(test_gps_only_description_disable_sentinel_and_recovery);
    RUN_TEST(test_exbus_wrapper_packet_echo_and_crc16);
    RUN_TEST(test_get_sensor_value_defaults_and_injected_provider);
    return UNITY_END();
}
