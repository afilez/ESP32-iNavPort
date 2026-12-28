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

#include "attitude/attitude.h"
#include "config/feature_map.h"
#include "config/param.h"
#include "config/port_config.h"
#include "fc/runtime_config.h"
#include "mock_serial_platform.h"
#include "nav/alt_estimator.h"
#include "nav/gnss_solution.h"
#include "nav/nmea.h"
#include "nav/position.h"
#include "nav/waypoint.h"
#include "platform.h"
#include "protocol/jeti/jeti_exbus_protocol.h"
#include "rx/rx.h"
#include "rx/rx_jetiexbus.h"
#include "sensors/battery.h"
#include "sensors/esc_sensor.h"
#include "sensors/sensor_bus.h"
#include "telemetry/jeti_telem.h"
#include "uart/serial_port.h"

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

#define TEST_PORT 0u

static uint32_t s_nowUs;
static rxConfig_t s_rxConfig;
static rxRuntimeConfig_t s_runtime;

static bool s_vbatConfigured;
static bool s_amperageConfigured;
static uint16_t s_batteryVoltage;
static uint16_t s_cellVoltage;
static int16_t s_amperage;
static int32_t s_mahDrawn;
static bool s_baroDetected;
static sensorHealth_t s_health;
static bool s_haveAttitude;
static attitudeSnapshot_t s_attitude;
static bool s_haveImu;
static imuSample_t s_imu;
static bool s_haveFix;
static gnssFix_t s_fix;
static bool s_gpsComm;
static bool s_havePosition;
static position_t s_position;
static bool s_haveOrigin;
static bool s_homePresent;
static waypoint_t s_home;
static int32_t s_homeDistanceCm;
static int32_t s_homeBearingCdeg;
static bool s_haveEstimate;
static altEstimate_t s_estimate;
static bool s_haveEsc;
static escSensorData_t s_esc;
static uint8_t s_motorOutputs;

/* Data-source doubles (strong symbols; production binds these APIs directly). */
uint32_t stateFlags;

uint32_t platformMicros(void)
{
    return s_nowUs;
}

bool ledConfigSetFeatureEnabled(bool enabled)
{
    (void)enabled;
    return true;
}

bool isBatteryVoltageConfigured(void)
{
    return s_vbatConfigured;
}

bool isAmperageConfigured(void)
{
    return s_amperageConfigured;
}

uint16_t getBatteryVoltage(void)
{
    return s_batteryVoltage;
}

uint16_t getBatteryAverageCellVoltage(void)
{
    return s_cellVoltage;
}

int16_t getAmperage(void)
{
    return s_amperage;
}

int32_t getMAhDrawn(void)
{
    return s_mahDrawn;
}

bool sensorBusBaroDetected(void)
{
    return s_baroDetected;
}

const sensorHealth_t *sensorBusHealth(void)
{
    return &s_health;
}

bool attitudeGetSnapshot(attitudeSnapshot_t *out)
{
    if (!s_haveAttitude || out == NULL) {
        return false;
    }
    *out = s_attitude;
    return true;
}

bool attitudeGetPreparedImu(imuSample_t *out)
{
    if (!s_haveImu || out == NULL) {
        return false;
    }
    *out = s_imu;
    return true;
}

bool gnssGetFix(gnssFix_t *out)
{
    if (!s_haveFix || out == NULL) {
        return false;
    }
    *out = s_fix;
    return true;
}

bool gnssSolutionHasCommunication(void)
{
    return s_gpsComm;
}

const position_t *positionGet(void)
{
    return s_havePosition ? &s_position : NULL;
}

bool positionGetOrigin(int32_t *latE7, int32_t *lonE7)
{
    if (latE7 != NULL) {
        *latE7 = 0;
    }
    if (lonE7 != NULL) {
        *lonE7 = 0;
    }
    return s_haveOrigin;
}

const altEstimate_t *altEstimatorGet(void)
{
    return s_haveEstimate ? &s_estimate : NULL;
}

const waypoint_t *waypointHome(void)
{
    return s_homePresent ? &s_home : NULL;
}

int32_t waypointDistanceCm(const position_t *from, const waypoint_t *to)
{
    (void)from;
    (void)to;
    return s_homeDistanceCm;
}

int32_t waypointBearingCdeg(const position_t *from, const waypoint_t *to)
{
    (void)from;
    (void)to;
    return s_homeBearingCdeg;
}

escSensorData_t *escSensorGetData(void)
{
    return s_haveEsc ? &s_esc : NULL;
}

uint8_t mixerGetRequiredMotorOutputs(void)
{
    return s_motorOutputs;
}

static void resetDataSources(void)
{
    s_vbatConfigured = false;
    s_amperageConfigured = false;
    s_batteryVoltage = 0u;
    s_cellVoltage = 0u;
    s_amperage = 0;
    s_mahDrawn = 0;
    s_baroDetected = false;
    memset(&s_health, 0, sizeof(s_health));
    s_haveAttitude = false;
    memset(&s_attitude, 0, sizeof(s_attitude));
    s_haveImu = false;
    memset(&s_imu, 0, sizeof(s_imu));
    s_haveFix = false;
    memset(&s_fix, 0, sizeof(s_fix));
    s_gpsComm = false;
    s_havePosition = false;
    memset(&s_position, 0, sizeof(s_position));
    s_haveOrigin = false;
    s_homePresent = false;
    memset(&s_home, 0, sizeof(s_home));
    s_homeDistanceCm = 0;
    s_homeBearingCdeg = 0;
    s_haveEstimate = false;
    memset(&s_estimate, 0, sizeof(s_estimate));
    s_haveEsc = false;
    memset(&s_esc, 0, sizeof(s_esc));
    s_motorOutputs = 0u;
}

static void useRealDataSources(void)
{
    jetiTelemTestSetHooks(NULL, NULL, NULL, NULL);
}

static void serviceJeti(void)
{
    TEST_ASSERT_NOT_NULL(s_runtime.rcProcessFrameFn);
    TEST_ASSERT_TRUE(s_runtime.rcProcessFrameFn(&s_runtime));
}

static void buildRequest(uint8_t packetId, uint8_t dataId, bool corruptCrc,
                         uint8_t out[8])
{
    uint16_t crc;

    memset(out, 0, 8u);
    out[EXBUS_HEADER_SYNC] = EXBUS_START_REQUEST_FRAME;
    out[EXBUS_HEADER_REQ] = 0x01u;
    out[EXBUS_HEADER_MSG_LEN] = 0x08u;
    out[EXBUS_HEADER_PACKET_ID] = packetId;
    out[EXBUS_HEADER_DATA_ID] = dataId;
    out[EXBUS_HEADER_SUBLEN] = 0x00u;
    crc = jetiExBusCalcCRC16(out, 6u);
    out[6] = (uint8_t)(crc & 0xffu);
    out[7] = (uint8_t)(crc >> 8);
    if (corruptCrc) {
        out[7] ^= 0x01u;
    }
}

static void captureRequest(uint8_t packetId, uint8_t dataId, bool corruptCrc,
                           uint32_t atUs)
{
    uint8_t frame[8];

    buildRequest(packetId, dataId, corruptCrc, frame);
    s_nowUs = atUs;
    mockSerialPlatformQueueRx(TEST_PORT, frame, 8);
    serviceJeti();
}

static int processAndTakeTx(uint8_t *out, int maxLen)
{
    jetiTelemProcess();
    return mockSerialPlatformTakeTx(TEST_PORT, out, maxLen);
}

static void completeTxAt(uint32_t atUs)
{
    s_nowUs = atUs;
    jetiTelemProcess();
}

static void runDescriptionLoop(uint8_t packetId, uint32_t *nowUs)
{
    uint8_t tx[TELEM_FRAME_MAX];

    for (uint16_t i = 0u; i < 255u; i++) {
        int len;

        *nowUs += 10u;
        captureRequest(packetId, EXBUS_EX_REQUEST, false, *nowUs);
        len = processAndTakeTx(tx, (int)sizeof(tx));
        TEST_ASSERT_TRUE(len > 0);
        TEST_ASSERT_EQUAL_UINT8(packetId, tx[EXBUS_HEADER_PACKET_ID]);
        TEST_ASSERT_EQUAL_HEX16(0u,
                                jetiExBusCalcCRC16(tx, (uint8_t)len));
        completeTxAt(*nowUs);
    }
    TEST_ASSERT_EQUAL_UINT8(0u, jetiTelemTestRequestLoop());
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_RX,
                            jetiTelemTestTransceiveState());
}

static void initExTemplate(uint8_t frame[TELEM_FRAME_MAX]);

static int buildValueFrame(uint8_t packetId, uint8_t item,
                           uint8_t frame[TELEM_FRAME_MAX])
{
    initExTemplate(frame);
    (void)createExTelemetryValueMessage(&frame[EXBUS_HEADER_DATA], item);
    createExBusMessage(frame, &frame[EXBUS_HEADER_DATA], packetId);
    return frame[EXBUS_HEADER_MSG_LEN];
}

static void setupVoltageTelemetry(void)
{
    useRealDataSources();
    s_vbatConfigured = true;
    s_batteryVoltage = 1234u;
    TEST_ASSERT_TRUE(paramSet("report_cell_voltage", 0, NULL));
    jetiTelemInit();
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
    uartFrameFormat_t frame = { HAL_UART_DATA_BITS_8, HAL_UART_PARITY_NONE,
                                HAL_UART_STOP_BITS_1 };

    mockSerialPlatformReset();
    serialInit();
    s_nowUs = 0u;
    resetDataSources();
    stateFlags = 0u;
    TEST_ASSERT_TRUE(paramInit());
    TEST_ASSERT_TRUE(featureInit());
    featureSet(FEATURE_TELEMETRY);
    featureClear(FEATURE_GPS);
    memset(&s_rxConfig, 0, sizeof(s_rxConfig));
    s_rxConfig.provider = RX_PROVIDER_JETIEXBUS;
    s_rxConfig.uartPort = TEST_PORT;
    s_rxConfig.baud = JETIEXBUS_BAUDRATE;
    memset(&s_runtime, 0, sizeof(s_runtime));
    s_runtime.instanceIndex = 0u;
    TEST_ASSERT_TRUE(serialOpen(TEST_PORT, PORT_FUNCTION_SERIAL_RX,
                                JETIEXBUS_BAUDRATE, frame, false, false,
                                SERIAL_COMM_HALF_DUPLEX, NULL));
    TEST_ASSERT_TRUE(jetiExbusRxInit(&s_rxConfig, &s_runtime));

    s_enableMask = 0u;
    s_gpsFeature = false;
    s_gpsAvailable = false;
    s_providerLastRequested = 0xffu;
    memset(s_providerValues, 0, sizeof(s_providerValues));
    jetiTelemTestSetHooks(testEnableMask, testGpsFeature, testGpsAvailable,
                          testValueProvider);
    jetiTelemInit();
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


static void test_init_enable_battery_baro_imu_mag_conditions(void)
{
    useRealDataSources();

    s_vbatConfigured = true;
    jetiTelemInit();
    TEST_ASSERT_EQUAL_HEX32((1u << 1), jetiTelemTestEnabledMask());
    TEST_ASSERT_EQUAL_UINT8(1u, jetiTelemTestFirstActiveSensor());
    TEST_ASSERT_TRUE(jetiTelemTestHasActiveValueSensor());

    s_vbatConfigured = false;
    s_amperageConfigured = true;
    jetiTelemInit();
    TEST_ASSERT_EQUAL_HEX32((1u << 2), jetiTelemTestEnabledMask());

    s_vbatConfigured = true;
    s_amperageConfigured = true;
    jetiTelemInit();
    TEST_ASSERT_EQUAL_HEX32((1u << 1) | (1u << 2) | (1u << 4) | (1u << 5),
                            jetiTelemTestEnabledMask());

    s_vbatConfigured = false;
    s_amperageConfigured = false;
    s_baroDetected = true;
    jetiTelemInit();
    TEST_ASSERT_EQUAL_HEX32((1u << 3) | (1u << 9),
                            jetiTelemTestEnabledMask());
    TEST_ASSERT_EQUAL_UINT8(3u, jetiTelemTestFirstActiveSensor());

    s_baroDetected = false;
    s_health.imuPresent = true;
    jetiTelemInit();
    TEST_ASSERT_EQUAL_HEX32((1u << 6) | (1u << 7) | (1u << 19) |
                                (1u << 20) | (1u << 21),
                            jetiTelemTestEnabledMask());
    TEST_ASSERT_EQUAL_UINT8(6u, jetiTelemTestFirstActiveSensor());

    s_health.imuPresent = false;
    s_health.magPresent = true;
    jetiTelemInit();
    TEST_ASSERT_EQUAL_HEX32((1u << 8), jetiTelemTestEnabledMask());

    s_health.magPresent = false;
    jetiTelemInit();
    TEST_ASSERT_EQUAL_HEX32(0u, jetiTelemTestEnabledMask());
    TEST_ASSERT_EQUAL_UINT8(JETI_EX_SENSOR_COUNT,
                            jetiTelemTestFirstActiveSensor());
    TEST_ASSERT_FALSE(jetiTelemTestHasActiveValueSensor());
    TEST_ASSERT_EQUAL_UINT8(JETI_EX_SENSOR_COUNT, jetiTelemTestItem());
}

static void test_init_enable_gps_and_esc_rpm_conditions(void)
{
    uartFrameFormat_t frame = { HAL_UART_DATA_BITS_8, HAL_UART_PARITY_NONE,
                                HAL_UART_STOP_BITS_1 };

    useRealDataSources();
    featureSet(FEATURE_GPS);
    jetiTelemInit();
    TEST_ASSERT_EQUAL_HEX32(GPS_SENSOR_MASK, jetiTelemTestEnabledMask());
    TEST_ASSERT_EQUAL_UINT8(10u, jetiTelemTestFirstActiveSensor());
    TEST_ASSERT_TRUE(jetiTelemTestHasActiveValueSensor());
    TEST_ASSERT_EQUAL_UINT8(10u, jetiTelemTestItem());

    featureClear(FEATURE_GPS);
    jetiTelemInit();
    TEST_ASSERT_EQUAL_HEX32(0u, jetiTelemTestEnabledMask());

    /* No ESC-sensor usage: RPM stays disabled even with motors. */
    s_motorOutputs = 1u;
    jetiTelemInit();
    TEST_ASSERT_EQUAL_HEX32(0u, jetiTelemTestEnabledMask());

    TEST_ASSERT_TRUE(serialOpen(1u, PORT_FUNCTION_ESC_SENSOR, 115200u,
                                frame, false, false,
                                SERIAL_COMM_FULL_DUPLEX, NULL));
    s_motorOutputs = 0u;
    jetiTelemInit();
    TEST_ASSERT_EQUAL_HEX32(0u, jetiTelemTestEnabledMask());

    s_motorOutputs = 1u;
    jetiTelemInit();
    TEST_ASSERT_EQUAL_HEX32((1u << 22), jetiTelemTestEnabledMask());
    TEST_ASSERT_EQUAL_UINT8(22u, jetiTelemTestFirstActiveSensor());

    serialClose(1u);
    jetiTelemInit();
    TEST_ASSERT_EQUAL_HEX32(0u, jetiTelemTestEnabledMask());
}

static void test_init_after_battery_configured_enables_battery_bits(void)
{
    /* Mirrors fc_main's batteryInit()-then-jetiTelemInit ordering: if the
     * battery source becomes configured before init, the bits are present. */
    useRealDataSources();
    jetiTelemInit();
    TEST_ASSERT_EQUAL_HEX32(0u, jetiTelemTestEnabledMask());

    s_vbatConfigured = true;
    s_amperageConfigured = true;
    jetiTelemInit();
    TEST_ASSERT_EQUAL_HEX32((1u << 1) | (1u << 2) | (1u << 4) | (1u << 5),
                            jetiTelemTestEnabledMask());
}

static void test_data_source_battery_attitude_and_altitude_values(void)
{
    useRealDataSources();
    s_vbatConfigured = true;
    s_batteryVoltage = 1234u;
    s_cellVoltage = 411u;
    s_amperage = -567;
    s_mahDrawn = 4321;
    s_havePosition = true;
    s_position.valid = true;
    s_position.altMm = -1234;
    s_haveEstimate = true;
    s_estimate.climbCms = -150 * Q16_ONE;
    s_haveAttitude = true;
    s_attitude.valid = true;
    s_attitude.rollCentideg = 1234;
    s_attitude.pitchCentideg = -567;
    s_attitude.yawCentideg = 35999;
    jetiTelemInit();

    {
        int32_t reportCell = -1;

        TEST_ASSERT_TRUE(paramGet("report_cell_voltage", &reportCell));
        TEST_ASSERT_EQUAL_INT32(0, reportCell);
    }
    TEST_ASSERT_EQUAL_INT32(1234, getSensorValue(1u));
    TEST_ASSERT_TRUE(paramSet("report_cell_voltage", 1, NULL));
    TEST_ASSERT_EQUAL_INT32(411, getSensorValue(1u));
    TEST_ASSERT_TRUE(paramSet("report_cell_voltage", 0, NULL));
    TEST_ASSERT_EQUAL_INT32(1234, getSensorValue(1u));

    TEST_ASSERT_EQUAL_INT32(-567, getSensorValue(2u));
    TEST_ASSERT_EQUAL_INT32(-123, getSensorValue(3u));
    TEST_ASSERT_EQUAL_INT32(4321, getSensorValue(4u));
    TEST_ASSERT_EQUAL_INT32(-69, getSensorValue(5u));
    TEST_ASSERT_EQUAL_INT32(123, getSensorValue(6u));
    TEST_ASSERT_EQUAL_INT32(-56, getSensorValue(7u));
    TEST_ASSERT_EQUAL_INT32(3599, getSensorValue(8u));
    TEST_ASSERT_EQUAL_INT32(-150, getSensorValue(9u));
    TEST_ASSERT_EQUAL_INT32(-123, getSensorValue(18u));
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(23u));

    s_position.altMm = 1000;
    TEST_ASSERT_EQUAL_INT32(100, getSensorValue(3u));
    s_position.altMm = -1234;
    s_attitude.rollCentideg = 1235;
    s_attitude.pitchCentideg = 567;
    s_attitude.yawCentideg = 0;
    TEST_ASSERT_EQUAL_INT32(123, getSensorValue(6u));
    TEST_ASSERT_EQUAL_INT32(56, getSensorValue(7u));
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(8u));

    s_attitude.valid = false;
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(6u));
    s_attitude.valid = true;
    s_haveAttitude = false;
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(6u));

    s_haveEstimate = false;
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(9u));
    s_position.valid = false;
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(3u));
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(18u));
    s_position.valid = true;
    s_havePosition = false;
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(3u));
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(18u));

    TEST_ASSERT_EQUAL_INT32(-1, getSensorValue(0u));
    TEST_ASSERT_EQUAL_INT32(-1, getSensorValue(16u));
    TEST_ASSERT_EQUAL_INT32(-1, getSensorValue(JETI_EX_SENSOR_COUNT));
}

static void test_data_source_gps_and_home_values(void)
{
    useRealDataSources();
    s_haveFix = true;
    s_fix.valid = true;
    s_fix.latE7 = 471234567;
    s_fix.lonE7 = -123456789;
    s_fix.speedCms = 1234;
    s_fix.courseCdeg = 27050;
    s_fix.satellites = 11u;
    s_havePosition = true;
    s_position.valid = true;
    s_position.altMm = 51230;
    s_haveOrigin = true;
    s_homePresent = true;
    s_homeDistanceCm = 12345;
    s_homeBearingCdeg = 27050;
    jetiTelemInit();

    TEST_ASSERT_EQUAL_UINT8(11u, s_fix.satellites);
    TEST_ASSERT_EQUAL_INT32(11, getSensorValue(10u));
    TEST_ASSERT_EQUAL_INT32((int32_t)calcGpsDDMMmmm(-123456789, true),
                            getSensorValue(11u));
    TEST_ASSERT_EQUAL_INT32((int32_t)calcGpsDDMMmmm(471234567, false),
                            getSensorValue(12u));
    TEST_ASSERT_EQUAL_INT32(1234, getSensorValue(13u));
    TEST_ASSERT_EQUAL_INT32(123, getSensorValue(14u));
    TEST_ASSERT_EQUAL_INT32(270, getSensorValue(15u));
    TEST_ASSERT_EQUAL_INT32(2705, getSensorValue(17u));
    TEST_ASSERT_EQUAL_INT32(5123, getSensorValue(18u));

    s_fix.valid = false;
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(10u));
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(11u));
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(12u));
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(13u));
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(17u));
    s_haveFix = false;
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(10u));
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(13u));

    s_homeDistanceCm = 0;
    s_homeBearingCdeg = 0;
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(14u));
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(15u));

    s_homeDistanceCm = 12345;
    s_homeBearingCdeg = 27050;
    s_position.valid = false;
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(14u));
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(15u));
    s_position.valid = true;
    s_haveOrigin = false;
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(14u));
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(15u));
    s_haveOrigin = true;
    s_havePosition = false;
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(14u));
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(15u));
    s_havePosition = true;
    s_homePresent = false;
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(14u));
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(15u));
}

static void test_data_source_gforce_rpm_and_guards(void)
{
    useRealDataSources();
    s_haveImu = true;
    s_imu.ax = 2048;
    s_imu.ay = -2048;
    s_imu.az = 1024;
    s_haveEsc = true;
    s_esc.dataAge = ESC_DATA_MAX_AGE;
    s_esc.rpm = 12345u;
    jetiTelemInit();

    TEST_ASSERT_EQUAL_INT32(1000, getSensorValue(19u));
    TEST_ASSERT_EQUAL_INT32(-1000, getSensorValue(20u));
    TEST_ASSERT_EQUAL_INT32(500, getSensorValue(21u));
    TEST_ASSERT_EQUAL_INT32(12345, getSensorValue(22u));

    s_imu.ax = 2047;
    s_imu.ay = -2047;
    s_imu.az = 1;
    TEST_ASSERT_EQUAL_INT32(999, getSensorValue(19u));
    TEST_ASSERT_EQUAL_INT32(-999, getSensorValue(20u));
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(21u));
    s_imu.ax = -1;
    s_imu.ay = -1;
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(19u));
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(20u));

    s_haveImu = false;
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(19u));
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(20u));
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(21u));

    s_esc.dataAge = (uint8_t)(ESC_DATA_MAX_AGE + 1u);
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(22u));
    s_haveEsc = false;
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(22u));
    TEST_ASSERT_EQUAL_INT32(0, getSensorValue(23u));
}

static void test_report_cell_voltage_value_message_bound(void)
{
    uint8_t frame[TELEM_FRAME_MAX];
    int len;
    const uint8_t dataOffset = (uint8_t)(EXBUS_HEADER_DATA + 8u);

    useRealDataSources();
    s_vbatConfigured = true;
    s_batteryVoltage = 1234u;
    s_cellVoltage = 411u;
    jetiTelemInit();

    paramFindIndexReset();
    len = buildValueFrame(0x42u, 1u, frame);
    TEST_ASSERT_TRUE(len > 0);
    TEST_ASSERT_EQUAL_UINT32(0U, paramFindIndexCount());
    TEST_ASSERT_EQUAL_HEX8(0x14u, frame[EXBUS_HEADER_DATA + 7u]);
    TEST_ASSERT_EQUAL_HEX8(0xd2u, frame[dataOffset]);
    TEST_ASSERT_EQUAL_HEX8(0x04u, frame[dataOffset + 1u]);
    TEST_ASSERT_EQUAL_HEX8(DECIMAL_MASK(2),
                           (uint8_t)(frame[dataOffset + 2u] & 0x60u));

    TEST_ASSERT_TRUE(paramSet("report_cell_voltage", 1, NULL));
    paramFindIndexReset();
    len = buildValueFrame(0x42u, 1u, frame);
    TEST_ASSERT_TRUE(len > 0);
    TEST_ASSERT_EQUAL_UINT32(0U, paramFindIndexCount());
    TEST_ASSERT_EQUAL_HEX8(0x9bu, frame[dataOffset]);
    TEST_ASSERT_EQUAL_HEX8(0x01u, frame[dataOffset + 1u]);
    TEST_ASSERT_EQUAL_HEX8(DECIMAL_MASK(2),
                           (uint8_t)(frame[dataOffset + 2u] & 0x60u));

    /* Re-init rebuilds the telemetry context but must keep the bound
     * parameter value; the next value message still uses the cell voltage. */
    jetiTelemInit();
    paramFindIndexReset();
    len = buildValueFrame(0x42u, 1u, frame);
    TEST_ASSERT_TRUE(len > 0);
    TEST_ASSERT_EQUAL_UINT32(0U, paramFindIndexCount());
    TEST_ASSERT_EQUAL_HEX8(0x9bu, frame[dataOffset]);
    TEST_ASSERT_EQUAL_HEX8(0x01u, frame[dataOffset + 1u]);

    TEST_ASSERT_TRUE(paramSet("report_cell_voltage", 0, NULL));
    paramFindIndexReset();
    len = buildValueFrame(0x42u, 1u, frame);
    TEST_ASSERT_TRUE(len > 0);
    TEST_ASSERT_EQUAL_UINT32(0U, paramFindIndexCount());
    TEST_ASSERT_EQUAL_HEX8(0xd2u, frame[dataOffset]);
    TEST_ASSERT_EQUAL_HEX8(0x04u, frame[dataOffset + 1u]);
}

static void test_request_timeout_3000_accepted_3001_rejected(void)
{
    uint8_t tx[TELEM_FRAME_MAX];
    uint8_t rf[EXBUS_MAX_REQUEST_FRAME_SIZE];
    uint32_t ts = 0u;
    int len;

    setupVoltageTelemetry();

    captureRequest(0x42u, EXBUS_EX_REQUEST, false, 1000u);
    s_nowUs = 4000u;
    len = processAndTakeTx(tx, (int)sizeof(tx));
    TEST_ASSERT_TRUE(len > 0);
    TEST_ASSERT_EQUAL_UINT8(sizeof(kFrameInavD1), (uint8_t)len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(kFrameInavD1, tx, sizeof(kFrameInavD1));
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_IS_TX_COMPLETED,
                            jetiTelemTestTransceiveState());
    completeTxAt(4001u);
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_RX,
                            jetiTelemTestTransceiveState());
    TEST_ASSERT_EQUAL_UINT8(0xfeu, jetiTelemTestRequestLoop());
    TEST_ASSERT_EQUAL_UINT8(0x00u, jetiTelemTestDescriptionCounter());

    captureRequest(0x42u, EXBUS_EX_REQUEST, false, 10000u);
    s_nowUs = 13001u;
    len = processAndTakeTx(tx, (int)sizeof(tx));
    TEST_ASSERT_EQUAL_INT(0, len);
    TEST_ASSERT_FALSE(jetiExbusTakeRequest(rf, &ts));
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_RX,
                            jetiTelemTestTransceiveState());
    TEST_ASSERT_EQUAL_UINT8(0xfeu, jetiTelemTestRequestLoop());
    TEST_ASSERT_EQUAL_UINT8(0x00u, jetiTelemTestDescriptionCounter());
}

static void test_request_invalid_data_id_and_bad_crc_rejected(void)
{
    uint8_t tx[TELEM_FRAME_MAX];
    uint8_t rf[EXBUS_MAX_REQUEST_FRAME_SIZE];
    uint32_t ts = 0u;
    int len;

    setupVoltageTelemetry();

    captureRequest(0x42u, 0x39u, false, 2000u);
    len = processAndTakeTx(tx, (int)sizeof(tx));
    TEST_ASSERT_EQUAL_INT(0, len);
    TEST_ASSERT_FALSE(jetiExbusTakeRequest(rf, &ts));
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_RX,
                            jetiTelemTestTransceiveState());
    TEST_ASSERT_EQUAL_UINT8(0xffu, jetiTelemTestRequestLoop());
    TEST_ASSERT_EQUAL_UINT8(0xffu, jetiTelemTestDescriptionCounter());

    captureRequest(0x42u, EXBUS_EX_REQUEST, true, 2100u);
    len = processAndTakeTx(tx, (int)sizeof(tx));
    TEST_ASSERT_EQUAL_INT(0, len);
    TEST_ASSERT_FALSE(jetiExbusTakeRequest(rf, &ts));
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_RX,
                            jetiTelemTestTransceiveState());
    TEST_ASSERT_EQUAL_UINT8(0xffu, jetiTelemTestRequestLoop());

    captureRequest(0x42u, EXBUS_EX_REQUEST, false, 2200u);
    len = processAndTakeTx(tx, (int)sizeof(tx));
    TEST_ASSERT_EQUAL_UINT8(sizeof(kFrameInavD1), (uint8_t)len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(kFrameInavD1, tx, sizeof(kFrameInavD1));
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_IS_TX_COMPLETED,
                            jetiTelemTestTransceiveState());
}

static void test_request_rx_pending_retains_request_until_drained(void)
{
    uint8_t tx[TELEM_FRAME_MAX];
    uint8_t rf[EXBUS_MAX_REQUEST_FRAME_SIZE];
    uint8_t noise = 0x00u;
    uint32_t ts = 0u;
    int len;

    setupVoltageTelemetry();

    captureRequest(0x42u, EXBUS_EX_REQUEST, false, 3000u);
    mockSerialPlatformQueueRx(TEST_PORT, &noise, 1);
    TEST_ASSERT_EQUAL_UINT32(1u, serialRxPending(TEST_PORT));
    len = processAndTakeTx(tx, (int)sizeof(tx));
    TEST_ASSERT_EQUAL_INT(0, len);
    TEST_ASSERT_TRUE(jetiExbusTakeRequest(rf, &ts));
    TEST_ASSERT_EQUAL_UINT32(3000u, ts);
    TEST_ASSERT_EQUAL_UINT8(0xffu, jetiTelemTestRequestLoop());
    TEST_ASSERT_EQUAL_UINT8(0xffu, jetiTelemTestDescriptionCounter());
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_RX,
                            jetiTelemTestTransceiveState());

    s_nowUs = 3000u;
    serviceJeti();
    TEST_ASSERT_EQUAL_UINT32(0u, serialRxPending(TEST_PORT));
    s_nowUs = 3001u;
    len = processAndTakeTx(tx, (int)sizeof(tx));
    TEST_ASSERT_EQUAL_UINT8(sizeof(kFrameInavD1), (uint8_t)len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(kFrameInavD1, tx, sizeof(kFrameInavD1));
    TEST_ASSERT_EQUAL_UINT8(0xfeu, jetiTelemTestRequestLoop());
    TEST_ASSERT_EQUAL_UINT8(0x00u, jetiTelemTestDescriptionCounter());
}

static void test_tx_idle_false_holds_completion_until_idle(void)
{
    uint8_t tx[TELEM_FRAME_MAX];
    uint8_t rf[EXBUS_MAX_REQUEST_FRAME_SIZE];
    uint32_t ts = 0u;
    int len;

    setupVoltageTelemetry();

    captureRequest(0x42u, EXBUS_EX_REQUEST, false, 4000u);
    mockSerialPlatformSetTxIdle(TEST_PORT, false);
    len = processAndTakeTx(tx, (int)sizeof(tx));
    TEST_ASSERT_EQUAL_UINT8(sizeof(kFrameInavD1), (uint8_t)len);
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_IS_TX_COMPLETED,
                            jetiTelemTestTransceiveState());

    len = processAndTakeTx(tx, (int)sizeof(tx));
    TEST_ASSERT_EQUAL_INT(0, len);
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_IS_TX_COMPLETED,
                            jetiTelemTestTransceiveState());
    TEST_ASSERT_FALSE(serialTxIdle(TEST_PORT));

    mockSerialPlatformSetTxIdle(TEST_PORT, true);
    s_nowUs = 4100u;
    jetiTelemProcess();
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_RX,
                            jetiTelemTestTransceiveState());
    TEST_ASSERT_FALSE(jetiExbusTakeRequest(rf, &ts));
}

static void test_description_trywrite_zero_preserves_and_retries(void)
{
    uint8_t tx[TELEM_FRAME_MAX];
    uint8_t rf[EXBUS_MAX_REQUEST_FRAME_SIZE];
    uint32_t ts = 0u;
    int len;

    setupVoltageTelemetry();

    captureRequest(0x42u, EXBUS_EX_REQUEST, false, 5000u);
    mockSerialPlatformSetTryWriteFailure(TEST_PORT, true);
    len = processAndTakeTx(tx, (int)sizeof(tx));
    TEST_ASSERT_EQUAL_INT(0, len);
    TEST_ASSERT_EQUAL_UINT32(0u, (uint32_t)mockSerialPlatformTxPending(TEST_PORT));
    TEST_ASSERT_TRUE(jetiExbusTakeRequest(rf, &ts));
    TEST_ASSERT_EQUAL_UINT32(5000u, ts);
    TEST_ASSERT_EQUAL_UINT8(0xffu, jetiTelemTestRequestLoop());
    TEST_ASSERT_EQUAL_UINT8(0xffu, jetiTelemTestDescriptionCounter());
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_RX,
                            jetiTelemTestTransceiveState());

    mockSerialPlatformSetTryWriteFailure(TEST_PORT, false);
    s_nowUs = 6000u;
    len = processAndTakeTx(tx, (int)sizeof(tx));
    TEST_ASSERT_EQUAL_UINT8(sizeof(kFrameInavD1), (uint8_t)len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(kFrameInavD1, tx, sizeof(kFrameInavD1));
    TEST_ASSERT_EQUAL_UINT8(0xfeu, jetiTelemTestRequestLoop());
    TEST_ASSERT_EQUAL_UINT8(0x00u, jetiTelemTestDescriptionCounter());
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_IS_TX_COMPLETED,
                            jetiTelemTestTransceiveState());
    completeTxAt(6001u);

    captureRequest(0x43u, EXBUS_EX_REQUEST, false, 7000u);
    mockSerialPlatformSetTryWriteFailure(TEST_PORT, true);
    len = processAndTakeTx(tx, (int)sizeof(tx));
    TEST_ASSERT_EQUAL_INT(0, len);
    TEST_ASSERT_TRUE(jetiExbusTakeRequest(rf, &ts));
    TEST_ASSERT_EQUAL_UINT8(0xfeu, jetiTelemTestRequestLoop());
    TEST_ASSERT_EQUAL_UINT8(0x00u, jetiTelemTestDescriptionCounter());

    s_nowUs = 10001u;
    len = processAndTakeTx(tx, (int)sizeof(tx));
    TEST_ASSERT_EQUAL_INT(0, len);
    TEST_ASSERT_FALSE(jetiExbusTakeRequest(rf, &ts));
    TEST_ASSERT_EQUAL_UINT8(0xfeu, jetiTelemTestRequestLoop());
    TEST_ASSERT_EQUAL_UINT8(0x00u, jetiTelemTestDescriptionCounter());
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_RX,
                            jetiTelemTestTransceiveState());
}

static void test_value_trywrite_zero_preserves_and_retries(void)
{
    uint8_t tx[TELEM_FRAME_MAX];
    uint8_t expected[TELEM_FRAME_MAX];
    uint8_t rf[EXBUS_MAX_REQUEST_FRAME_SIZE];
    uint32_t ts = 0u;
    uint32_t t = 10000u;
    uint8_t nextItem;
    int len;

    useRealDataSources();
    s_vbatConfigured = true;
    s_amperageConfigured = true;
    s_batteryVoltage = 1000u;
    s_amperage = 1000;
    s_mahDrawn = 500;
    s_baroDetected = true;
    s_havePosition = true;
    s_position.valid = true;
    s_position.altMm = 1000;
    jetiTelemInit();

    runDescriptionLoop(0x42u, &t);
    TEST_ASSERT_EQUAL_UINT8(1u, jetiTelemTestItem());
    TEST_ASSERT_TRUE(jetiTelemTestAllSensorsActive());

    initExTemplate(expected);
    nextItem = createExTelemetryValueMessage(&expected[EXBUS_HEADER_DATA], 1u);
    createExBusMessage(expected, &expected[EXBUS_HEADER_DATA], 0x55u);
    TEST_ASSERT_EQUAL_UINT8(5u, nextItem);

    t += 10u;
    captureRequest(0x55u, EXBUS_EX_REQUEST, false, t);
    mockSerialPlatformSetTryWriteFailure(TEST_PORT, true);
    len = processAndTakeTx(tx, (int)sizeof(tx));
    TEST_ASSERT_EQUAL_INT(0, len);
    TEST_ASSERT_EQUAL_UINT8(1u, jetiTelemTestItem());
    TEST_ASSERT_EQUAL_UINT8(0x00u, jetiTelemTestRequestLoop());
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_RX,
                            jetiTelemTestTransceiveState());
    TEST_ASSERT_TRUE(jetiExbusTakeRequest(rf, &ts));

    mockSerialPlatformSetTryWriteFailure(TEST_PORT, false);
    t += 100u;
    len = processAndTakeTx(tx, (int)sizeof(tx));
    TEST_ASSERT_EQUAL_UINT8(expected[EXBUS_HEADER_MSG_LEN], (uint8_t)len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, tx, (size_t)len);
    TEST_ASSERT_EQUAL_UINT8(nextItem, jetiTelemTestItem());
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_IS_TX_COMPLETED,
                            jetiTelemTestTransceiveState());
    completeTxAt(t + 1u);
}

static void test_d26_no_enabled_value_sensor_is_safe(void)
{
    uint8_t tx[TELEM_FRAME_MAX];
    uint8_t rf[EXBUS_MAX_REQUEST_FRAME_SIZE];
    uint8_t beforeFrame[TELEM_FRAME_MAX];
    uint32_t ts = 0u;
    uint32_t t = 20000u;
    int len;

    useRealDataSources();
    jetiTelemInit();
    TEST_ASSERT_EQUAL_HEX32(0u, jetiTelemTestEnabledMask());
    TEST_ASSERT_EQUAL_UINT8(JETI_EX_SENSOR_COUNT,
                            jetiTelemTestFirstActiveSensor());
    TEST_ASSERT_FALSE(jetiTelemTestHasActiveValueSensor());
    TEST_ASSERT_EQUAL_UINT8(JETI_EX_SENSOR_COUNT, jetiTelemTestItem());

    runDescriptionLoop(0x42u, &t);
    TEST_ASSERT_EQUAL_HEX32(0u, jetiTelemTestEnabledMask());
    TEST_ASSERT_EQUAL_UINT8(JETI_EX_SENSOR_COUNT,
                            jetiTelemTestFirstActiveSensor());
    TEST_ASSERT_FALSE(jetiTelemTestHasActiveValueSensor());
    TEST_ASSERT_EQUAL_UINT8(JETI_EX_SENSOR_COUNT, jetiTelemTestItem());
    TEST_ASSERT_TRUE(jetiTelemTestAllSensorsActive());

    jetiTelemTestSetHooks(NULL, NULL, NULL, testValueProvider);
    s_providerLastRequested = 0xffu;
    memcpy(beforeFrame, jetiTelemTestFrame(), sizeof(beforeFrame));

    t += 10u;
    captureRequest(0x42u, EXBUS_EX_REQUEST, false, t);
    len = processAndTakeTx(tx, (int)sizeof(tx));
    TEST_ASSERT_EQUAL_INT(0, len);
    TEST_ASSERT_EQUAL_UINT8(0xffu, s_providerLastRequested);
    TEST_ASSERT_EQUAL_UINT8(JETI_EX_SENSOR_COUNT, jetiTelemTestItem());
    TEST_ASSERT_FALSE(jetiTelemTestHasActiveValueSensor());
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_RX,
                            jetiTelemTestTransceiveState());
    TEST_ASSERT_EQUAL_UINT8_ARRAY(beforeFrame, jetiTelemTestFrame(),
                                  sizeof(beforeFrame));
    TEST_ASSERT_FALSE(jetiExbusTakeRequest(rf, &ts));

    t += 10u;
    captureRequest(0x42u, EXBUS_EX_REQUEST, false, t);
    len = processAndTakeTx(tx, (int)sizeof(tx));
    TEST_ASSERT_EQUAL_INT(0, len);
    TEST_ASSERT_EQUAL_UINT8(0xffu, s_providerLastRequested);
    TEST_ASSERT_EQUAL_UINT8(JETI_EX_SENSOR_COUNT, jetiTelemTestItem());
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_RX,
                            jetiTelemTestTransceiveState());
    TEST_ASSERT_FALSE(jetiExbusTakeRequest(rf, &ts));
}

static void test_d26_gps_only_recovery_after_description(void)
{
    uint8_t tx[TELEM_FRAME_MAX];
    uint8_t rf[EXBUS_MAX_REQUEST_FRAME_SIZE];
    uint32_t ts = 0u;
    uint32_t t = 30000u;
    int len;

    useRealDataSources();
    featureSet(FEATURE_GPS);
    jetiTelemInit();
    TEST_ASSERT_EQUAL_HEX32(GPS_SENSOR_MASK, jetiTelemTestEnabledMask());
    TEST_ASSERT_EQUAL_UINT8(10u, jetiTelemTestFirstActiveSensor());
    TEST_ASSERT_TRUE(jetiTelemTestHasActiveValueSensor());
    TEST_ASSERT_EQUAL_UINT8(10u, jetiTelemTestItem());
    TEST_ASSERT_TRUE(jetiTelemTestAllSensorsActive());

    runDescriptionLoop(0x42u, &t);
    TEST_ASSERT_EQUAL_HEX32(0u, jetiTelemTestEnabledMask());
    TEST_ASSERT_EQUAL_UINT8(JETI_EX_SENSOR_COUNT,
                            jetiTelemTestFirstActiveSensor());
    TEST_ASSERT_FALSE(jetiTelemTestHasActiveValueSensor());
    TEST_ASSERT_EQUAL_UINT8(JETI_EX_SENSOR_COUNT, jetiTelemTestItem());
    TEST_ASSERT_FALSE(jetiTelemTestAllSensorsActive());

    s_gpsComm = false;
    stateFlags = 0u;
    t += 10u;
    captureRequest(0x42u, EXBUS_EX_REQUEST, false, t);
    len = processAndTakeTx(tx, (int)sizeof(tx));
    TEST_ASSERT_EQUAL_INT(0, len);
    TEST_ASSERT_EQUAL_UINT8(JETI_EX_SENSOR_COUNT, jetiTelemTestItem());
    TEST_ASSERT_FALSE(jetiTelemTestHasActiveValueSensor());
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_RX,
                            jetiTelemTestTransceiveState());
    TEST_ASSERT_FALSE(jetiExbusTakeRequest(rf, &ts));

    t += 10u;
    captureRequest(0x42u, EXBUS_EX_REQUEST, false, t);
    len = processAndTakeTx(tx, (int)sizeof(tx));
    TEST_ASSERT_EQUAL_INT(0, len);
    TEST_ASSERT_EQUAL_UINT8(JETI_EX_SENSOR_COUNT, jetiTelemTestItem());
    TEST_ASSERT_FALSE(jetiTelemTestHasActiveValueSensor());
    TEST_ASSERT_FALSE(jetiExbusTakeRequest(rf, &ts));

    s_gpsComm = true;
    s_haveFix = true;
    s_fix.valid = true;
    s_fix.latE7 = 471234567;
    s_fix.lonE7 = -123456789;
    s_fix.speedCms = 500;
    s_fix.courseCdeg = 9000;
    s_fix.satellites = 9u;
    t += 10u;
    captureRequest(0x42u, EXBUS_EX_REQUEST, false, t);
    len = processAndTakeTx(tx, (int)sizeof(tx));
    TEST_ASSERT_TRUE(len > 0);
    TEST_ASSERT_EQUAL_HEX32(GPS_SENSOR_MASK, jetiTelemTestEnabledMask());
    TEST_ASSERT_TRUE(jetiTelemTestHasActiveValueSensor());
    TEST_ASSERT_TRUE(jetiTelemTestAllSensorsActive());
    TEST_ASSERT_EQUAL_UINT8(10u, jetiTelemTestFirstActiveSensor());
    TEST_ASSERT_EQUAL_HEX8(0x40u,
                           (uint8_t)(tx[EXBUS_HEADER_DATA + 1u] & 0xc0u));
    TEST_ASSERT_EQUAL_HEX8(0xa4u, tx[EXBUS_HEADER_DATA + 7u]);
    TEST_ASSERT_EQUAL_HEX16(0u,
                            jetiExBusCalcCRC16(tx, (uint8_t)len));
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_IS_TX_COMPLETED,
                            jetiTelemTestTransceiveState());

    /* Rebuild and verify the GPS_ESTIMATED_FIX branch too. */
    jetiTelemInit();
    TEST_ASSERT_EQUAL_HEX32(GPS_SENSOR_MASK, jetiTelemTestEnabledMask());
    runDescriptionLoop(0x42u, &t);
    TEST_ASSERT_EQUAL_HEX32(0u, jetiTelemTestEnabledMask());
    TEST_ASSERT_FALSE(jetiTelemTestAllSensorsActive());
    s_gpsComm = false;
    stateFlags = GPS_ESTIMATED_FIX;
    t += 10u;
    captureRequest(0x42u, EXBUS_EX_REQUEST, false, t);
    len = processAndTakeTx(tx, (int)sizeof(tx));
    TEST_ASSERT_TRUE(len > 0);
    TEST_ASSERT_EQUAL_HEX32(GPS_SENSOR_MASK, jetiTelemTestEnabledMask());
    TEST_ASSERT_TRUE(jetiTelemTestAllSensorsActive());
    TEST_ASSERT_TRUE(jetiTelemTestHasActiveValueSensor());
}

static void test_echo_reply_bytes_do_not_corrupt_state(void)
{
    uint8_t tx[TELEM_FRAME_MAX];
    uint32_t ts = 0u;
    uint8_t rf[EXBUS_MAX_REQUEST_FRAME_SIZE];
    int len;

    setupVoltageTelemetry();

    captureRequest(0x42u, EXBUS_EX_REQUEST, false, 40000u);
    len = processAndTakeTx(tx, (int)sizeof(tx));
    TEST_ASSERT_EQUAL_UINT8(sizeof(kFrameInavD1), (uint8_t)len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(kFrameInavD1, tx, sizeof(kFrameInavD1));
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_IS_TX_COMPLETED,
                            jetiTelemTestTransceiveState());
    TEST_ASSERT_EQUAL_UINT8(0xfeu, jetiTelemTestRequestLoop());
    TEST_ASSERT_EQUAL_UINT8(0x00u, jetiTelemTestDescriptionCounter());

    mockSerialPlatformQueueRx(TEST_PORT, tx, len);
    s_nowUs = 40000u;
    serviceJeti();
    TEST_ASSERT_EQUAL_UINT32(0u, serialRxPending(TEST_PORT));
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_IS_TX_COMPLETED,
                            jetiTelemTestTransceiveState());
    TEST_ASSERT_EQUAL_UINT8(0xfeu, jetiTelemTestRequestLoop());
    TEST_ASSERT_EQUAL_UINT8(0x00u, jetiTelemTestDescriptionCounter());

    completeTxAt(40001u);
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_RX,
                            jetiTelemTestTransceiveState());
    TEST_ASSERT_FALSE(jetiExbusTakeRequest(rf, &ts));

    captureRequest(0x42u, EXBUS_EX_REQUEST, false, 40100u);
    len = processAndTakeTx(tx, (int)sizeof(tx));
    TEST_ASSERT_EQUAL_UINT8(sizeof(kFrameVoltage), (uint8_t)len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(kFrameVoltage, tx, sizeof(kFrameVoltage));
    TEST_ASSERT_EQUAL_UINT8(0xfdu, jetiTelemTestRequestLoop());
    TEST_ASSERT_EQUAL_UINT8(0x01u, jetiTelemTestDescriptionCounter());
}

static void test_feature_off_clears_request_and_tx_state(void)
{
    uint8_t tx[TELEM_FRAME_MAX];
    uint8_t rf[EXBUS_MAX_REQUEST_FRAME_SIZE];
    uint32_t ts = 0u;
    int len;

    setupVoltageTelemetry();

    captureRequest(0x42u, EXBUS_EX_REQUEST, false, 50000u);
    mockSerialPlatformSetTxIdle(TEST_PORT, false);
    len = processAndTakeTx(tx, (int)sizeof(tx));
    TEST_ASSERT_TRUE(len > 0);
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_IS_TX_COMPLETED,
                            jetiTelemTestTransceiveState());

    featureClear(FEATURE_TELEMETRY);
    len = processAndTakeTx(tx, (int)sizeof(tx));
    TEST_ASSERT_EQUAL_INT(0, len);
    TEST_ASSERT_FALSE(jetiTelemTestInitialized());
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_ZERO,
                            jetiTelemTestTransceiveState());
    TEST_ASSERT_FALSE(jetiExbusTakeRequest(rf, &ts));

    /* No lazy init and no write while feature stays off. */
    s_nowUs = 50100u;
    captureRequest(0x42u, EXBUS_EX_REQUEST, false, 50100u);
    len = processAndTakeTx(tx, (int)sizeof(tx));
    TEST_ASSERT_EQUAL_INT(0, len);
    TEST_ASSERT_FALSE(jetiTelemTestInitialized());
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_ZERO,
                            jetiTelemTestTransceiveState());
    TEST_ASSERT_FALSE(jetiExbusTakeRequest(rf, &ts));
}

static void test_feature_off_on_lazy_init_and_rejects_stale_request(void)
{
    uint8_t tx[TELEM_FRAME_MAX];
    uint8_t rf[EXBUS_MAX_REQUEST_FRAME_SIZE];
    uint32_t ts = 0u;
    int len;

    useRealDataSources();
    featureClear(FEATURE_TELEMETRY);
    jetiTelemProcess();
    TEST_ASSERT_FALSE(jetiTelemTestInitialized());
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_ZERO,
                            jetiTelemTestTransceiveState());

    s_vbatConfigured = true;
    s_batteryVoltage = 1234u;
    jetiTelemProcess();
    TEST_ASSERT_FALSE(jetiTelemTestInitialized());

    s_nowUs = 60000u;
    captureRequest(0x42u, EXBUS_EX_REQUEST, false, 60000u);
    TEST_ASSERT_TRUE(jetiExbusTakeRequest(rf, &ts));
    TEST_ASSERT_EQUAL_UINT32(60000u, ts);

    featureSet(FEATURE_TELEMETRY);
    s_nowUs = 60001u;
    len = processAndTakeTx(tx, (int)sizeof(tx));
    TEST_ASSERT_EQUAL_INT(0, len);
    TEST_ASSERT_TRUE(jetiTelemTestInitialized());
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_RX,
                            jetiTelemTestTransceiveState());
    TEST_ASSERT_EQUAL_UINT8(0xffu, jetiTelemTestRequestLoop());
    TEST_ASSERT_EQUAL_UINT8(0xffu, jetiTelemTestDescriptionCounter());
    TEST_ASSERT_EQUAL_HEX32((1u << 1), jetiTelemTestEnabledMask());
    TEST_ASSERT_FALSE(jetiExbusTakeRequest(rf, &ts));

    s_nowUs = 60100u;
    captureRequest(0x42u, EXBUS_EX_REQUEST, false, 60100u);
    len = processAndTakeTx(tx, (int)sizeof(tx));
    TEST_ASSERT_EQUAL_UINT8(sizeof(kFrameInavD1), (uint8_t)len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(kFrameInavD1, tx, sizeof(kFrameInavD1));
}

static void test_feature_apply_mask_toggles_telemetry_with_lazy_init(void)
{
    uint8_t tx[TELEM_FRAME_MAX];
    uint8_t rf[EXBUS_MAX_REQUEST_FRAME_SIZE];
    uint32_t ts = 0u;
    int len;

    useRealDataSources();
    s_vbatConfigured = true;
    s_batteryVoltage = 1234u;
    featureClear(FEATURE_TELEMETRY);
    jetiTelemProcess();
    TEST_ASSERT_FALSE(jetiTelemTestInitialized());
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_ZERO,
                            jetiTelemTestTransceiveState());

    captureRequest(0x55u, EXBUS_EX_REQUEST, false, 80000u);
    TEST_ASSERT_TRUE(featureApplyMask(featureMask() | FEATURE_TELEMETRY));
    s_nowUs = 80001u;
    len = processAndTakeTx(tx, (int)sizeof(tx));
    TEST_ASSERT_EQUAL_INT(0, len);
    TEST_ASSERT_TRUE(jetiTelemTestInitialized());
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_RX, jetiTelemTestTransceiveState());
    TEST_ASSERT_FALSE(jetiExbusTakeRequest(rf, &ts));

    s_nowUs = 80100u;
    captureRequest(0x42u, EXBUS_EX_REQUEST, false, 80100u);
    len = processAndTakeTx(tx, (int)sizeof(tx));
    TEST_ASSERT_EQUAL_UINT8(sizeof(kFrameInavD1), (uint8_t)len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(kFrameInavD1, tx, sizeof(kFrameInavD1));

    TEST_ASSERT_TRUE(featureApplyMask(featureMask() & ~FEATURE_TELEMETRY));
    s_nowUs = 80200u;
    len = processAndTakeTx(tx, (int)sizeof(tx));
    TEST_ASSERT_EQUAL_INT(0, len);
    TEST_ASSERT_FALSE(jetiTelemTestInitialized());
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_ZERO,
                            jetiTelemTestTransceiveState());
}

static void test_feature_toggle_1_0_1_rejects_old_request(void)
{
    uint8_t tx[TELEM_FRAME_MAX];
    uint8_t rf[EXBUS_MAX_REQUEST_FRAME_SIZE];
    uint32_t ts = 0u;
    int len;

    setupVoltageTelemetry();
    captureRequest(0x42u, EXBUS_EX_REQUEST, false, 70000u);
    TEST_ASSERT_TRUE(jetiExbusTakeRequest(rf, &ts));

    featureClear(FEATURE_TELEMETRY);
    s_nowUs = 70001u;
    len = processAndTakeTx(tx, (int)sizeof(tx));
    TEST_ASSERT_EQUAL_INT(0, len);
    TEST_ASSERT_FALSE(jetiTelemTestInitialized());
    TEST_ASSERT_FALSE(jetiExbusTakeRequest(rf, &ts));

    featureSet(FEATURE_TELEMETRY);
    s_nowUs = 70002u;
    len = processAndTakeTx(tx, (int)sizeof(tx));
    TEST_ASSERT_EQUAL_INT(0, len);
    TEST_ASSERT_TRUE(jetiTelemTestInitialized());
    TEST_ASSERT_EQUAL_UINT8(TEST_TRANS_RX,
                            jetiTelemTestTransceiveState());
    TEST_ASSERT_FALSE(jetiExbusTakeRequest(rf, &ts));

    s_nowUs = 70100u;
    captureRequest(0x42u, EXBUS_EX_REQUEST, false, 70100u);
    len = processAndTakeTx(tx, (int)sizeof(tx));
    TEST_ASSERT_EQUAL_UINT8(sizeof(kFrameInavD1), (uint8_t)len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(kFrameInavD1, tx, sizeof(kFrameInavD1));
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
    RUN_TEST(test_init_enable_battery_baro_imu_mag_conditions);
    RUN_TEST(test_init_enable_gps_and_esc_rpm_conditions);
    RUN_TEST(test_init_after_battery_configured_enables_battery_bits);
    RUN_TEST(test_data_source_battery_attitude_and_altitude_values);
    RUN_TEST(test_data_source_gps_and_home_values);
    RUN_TEST(test_data_source_gforce_rpm_and_guards);
    RUN_TEST(test_report_cell_voltage_value_message_bound);
    RUN_TEST(test_request_timeout_3000_accepted_3001_rejected);
    RUN_TEST(test_request_invalid_data_id_and_bad_crc_rejected);
    RUN_TEST(test_request_rx_pending_retains_request_until_drained);
    RUN_TEST(test_tx_idle_false_holds_completion_until_idle);
    RUN_TEST(test_description_trywrite_zero_preserves_and_retries);
    RUN_TEST(test_value_trywrite_zero_preserves_and_retries);
    RUN_TEST(test_d26_no_enabled_value_sensor_is_safe);
    RUN_TEST(test_d26_gps_only_recovery_after_description);
    RUN_TEST(test_echo_reply_bytes_do_not_corrupt_state);
    RUN_TEST(test_feature_off_clears_request_and_tx_state);
    RUN_TEST(test_feature_off_on_lazy_init_and_rejects_stale_request);
    RUN_TEST(test_feature_apply_mask_toggles_telemetry_with_lazy_init);
    RUN_TEST(test_feature_toggle_1_0_1_rejects_old_request);
    return UNITY_END();
}
