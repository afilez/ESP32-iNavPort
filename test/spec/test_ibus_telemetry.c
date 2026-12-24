/*
 * IBUS telemetry table/value regression.
 *
 * The expected type/size rows are copied from iNav 8.0
 * telemetry/ibus_shared.c:74-91 after applying the initIbusTelemetry()
 * branches (telemetry/ibus.c:185-286).  Values are checked against
 * dispatchMeasurementRequest() semantics (ibus_shared.c:138-388).
 */
#include "unity.h"

#include <string.h>

#include "bridge/ibus_telemetry.h"
#include "fc/rc_modes.h"
#include "nav/alt_estimator.h"
#include "nav/nav.h"
#include "nav/gnss_solution.h"
#include "nav/nmea.h"
#include "nav/position.h"
#include "nav/waypoint.h"
#include "protocol/ibus/ibus_slave.h"
#include "rc/failsafe.h"
#include "fc/runtime_config.h"
#include "sensors/battery.h"
#include "sensors/esc_sensor.h"
#include "sensors/sensor_bus.h"

static gnssFix_t s_fix;
static bool s_haveFix;
static bool s_communication;
static bool s_haveOrigin;
static bool s_havePosition;
static position_t s_position;
static int32_t s_bearingCdeg;
static int32_t s_distanceCm;
uint32_t flightModeFlags;
uint32_t stateFlags;
static uint32_t s_boxMask;
static navState_t s_navMode;
static uint16_t s_battery01V;
static uint16_t s_amperage;
static bool s_amperageConfigured;
static int32_t s_mahDrawn;
static attitudeSnapshot_t s_attitude;
static bool s_haveAttitude;
static baroSample_t s_baro;
static bool s_haveBaro;
static bool s_baroDetected;
static int32_t s_baroAltCm;
static imuSample_t s_imu;
static bool s_haveImu;
static waypoint_t s_home;
static altEstimate_t s_estimate;
static bool s_armed;
static uint16_t s_rcThrottle;
static escSensorData_t s_escData;
static escSensorData_t *s_escPtr;
static uint8_t s_ibusType;
static uint32_t s_paramChanges;
static uint8_t s_pitotHardware;
static bool s_hilAirspeedFresh;
static float s_bridgeAirspeedCms;
static bool s_bridgeValid;
batteryMetersConfig_t batteryMetersConfig;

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
    return s_communication;
}

bool sensorBusGetBaro(baroSample_t *out)
{
    if (!s_haveBaro || out == NULL) {
        return false;
    }
    *out = s_baro;
    return true;
}

bool sensorBusBaroDetected(void)
{
    return s_baroDetected;
}

int32_t baroGetLatestAltitude(void)
{
    return s_baroAltCm;
}

bool sensorBusGetImu(imuSample_t *out)
{
    if (!s_haveImu || out == NULL) {
        return false;
    }
    *out = s_imu;
    return true;
}

bool attitudeGetSnapshot(attitudeSnapshot_t *out)
{
    if (!s_haveAttitude || out == NULL) {
        return false;
    }
    *out = s_attitude;
    return true;
}

uint16_t getBatteryVoltage(void)
{
    return s_battery01V;
}

bool isAmperageConfigured(void)
{
    return s_amperageConfigured;
}

int16_t getAmperage(void)
{
    return (int16_t)s_amperage;
}

int32_t getMAhDrawn(void)
{
    return s_mahDrawn;
}

const altEstimate_t *altEstimatorGet(void)
{
    return &s_estimate;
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

const waypoint_t *waypointHome(void)
{
    return &s_home;
}

int32_t waypointBearingCdeg(const position_t *from, const waypoint_t *to)
{
    (void)from;
    (void)to;
    return s_bearingCdeg;
}

int32_t waypointDistanceCm(const position_t *from, const waypoint_t *to)
{
    (void)from;
    (void)to;
    return s_distanceCm;
}

uint32_t rcModesGetBoxMask(void)
{
    return s_boxMask;
}

navState_t navGetMode(void)
{
    return s_navMode;
}

bool rcOutputIsArmed(void)
{
    return s_armed;
}

uint16_t rxGetChannelValue(uint8_t channel)
{
    (void)channel;
    return s_rcThrottle;
}

escSensorData_t *escSensorGetData(void)
{
    return s_escPtr;
}

bool paramGet(const char *name, int32_t *out)
{
    if (out == NULL) {
        return false;
    }
    if (strcmp(name, "ibus_telemetry_type") == 0) {
        *out = (int32_t)s_ibusType;
        return true;
    }
    if (strcmp(name, "pitot_hardware") == 0) {
        *out = (int32_t)s_pitotHardware;
        return true;
    }
    return false;
}

bool mspSensorHilAirspeedFresh(void)
{
    return s_hilAirspeedFresh;
}

float bridgeGetAirspeedCms(void)
{
    return s_bridgeAirspeedCms;
}

bool bridgeHasValidReading(void)
{
    return s_bridgeValid;
}

uint32_t paramChangeCount(void)
{
    return s_paramChanges;
}

uint32_t platformMillis(void)
{
    return 0;
}

uint32_t platformMicros(void)
{
    return 0;
}

int serialWrite(uint8_t identifier, const uint8_t *data, int len)
{
    (void)identifier;
    (void)data;
    return len;
}

int serialRead(uint8_t identifier, uint8_t *buf, int maxLen, int timeoutMs)
{
    (void)identifier;
    (void)buf;
    (void)maxLen;
    (void)timeoutMs;
    return 0;
}

static void resetDataSources(void)
{
    memset(&s_fix, 0, sizeof(s_fix));
    s_haveFix = true;
    s_communication = true;
    s_fix.valid = true;
    s_fix.fixType = 2;
    s_fix.satellites = 12;
    s_fix.hdop = 150;
    s_fix.courseCdeg = 12345;
    s_fix.altMm = 123000;
    s_fix.latE7 = 483456789;
    s_fix.lonE7 = -123456789;
    s_fix.speedCms = 1000;
    s_haveOrigin = true;
    s_havePosition = true;
    memset(&s_position, 0, sizeof(s_position));
    s_position.valid = true;
    s_bearingCdeg = 9000;
    s_distanceCm = 12345;
    flightModeFlags = 0u;
    stateFlags = 0u;
    s_boxMask = 0;
    s_navMode = NAV_MANUAL;
    s_battery01V = 1200;
    s_amperage = 123;
    s_amperageConfigured = true;
    s_mahDrawn = 456;
    memset(&s_attitude, 0, sizeof(s_attitude));
    s_attitude.valid = true;
    s_attitude.rollCentideg = 1000;
    s_attitude.pitchCentideg = 2000;
    s_attitude.yawCentideg = 3000;
    s_haveAttitude = true;
    memset(&s_baro, 0, sizeof(s_baro));
    s_baro.pressurePa = 101325;
    s_baro.temperatureCentiC = 2500;
    s_haveBaro = true;
    s_baroDetected = true;
    s_baroAltCm = 1234;
    memset(&s_imu, 0, sizeof(s_imu));
    s_imu.tempCentiC = 3000;
    s_haveImu = true;
    memset(&s_home, 0, sizeof(s_home));
    memset(&s_estimate, 0, sizeof(s_estimate));
    s_estimate.valid = true;
    s_estimate.climbCms = 250 * Q16_ONE;
    s_armed = false;
    s_rcThrottle = 2000;
    memset(&s_escData, 0, sizeof(s_escData));
    s_escPtr = NULL;
    batteryMetersConfig.current.type = 0;
}

void setUp(void)
{
    resetDataSources();
    s_ibusType = 0;
    s_paramChanges++;
    s_pitotHardware = 0;
    s_hilAirspeedFresh = false;
    s_bridgeAirspeedCms = 0.0f;
    s_bridgeValid = false;
    (void)ibusSlaveInitState(ibusSlaveDefaultState(), 0);
    TEST_ASSERT_TRUE(ibusTelemetryInit());
}

void tearDown(void)
{
}

static void setTelemetryType(uint8_t type)
{
    s_ibusType = type;
    s_paramChanges++;
    TEST_ASSERT_TRUE(ibusTelemetryInit());
    ibusTelemetryProcess();
}

static uint32_t measurement(uint8_t address)
{
    ibusTelemetryProcess();
    return ibusSlaveDefaultState()->measurements[address];
}

static uint8_t rowType(uint8_t address)
{
    return ibusSlaveDefaultState()->types[address];
}

static uint8_t rowSize(uint8_t address)
{
    return ibusSlaveDefaultState()->sizes[address];
}

static void assertRow(uint8_t address, uint8_t type, uint8_t size)
{
    TEST_ASSERT_EQUAL_HEX8(type, rowType(address));
    TEST_ASSERT_EQUAL_UINT8(size, rowSize(address));
}

static void test_type0_matches_iNav_default_table(void)
{
    static const uint8_t types[IBUS_SLAVE_ADDRESS_COUNT] = {
        0x00, 0x03, 0x01, 0x02, 0x02, 0x03, 0x03, 0x02,
        0x02, 0x02, 0x02, 0x02, 0x02, 0x03, 0x03, 0x02,
    };

    for (uint8_t addr = 0; addr < IBUS_SLAVE_ADDRESS_COUNT; addr++) {
        assertRow(addr, types[addr], 2);
    }
}

static void test_type3_matches_iNav_table(void)
{
    static const uint8_t types[IBUS_SLAVE_ADDRESS_COUNT] = {
        0x00, 0x03, 0x01, 0x85, 0x07, 0x05, 0x84, 0x04,
        0x0c, 0x80, 0xf9, 0x82, 0x83, 0x09, 0x08, 0x7e,
    };

    setTelemetryType(3);
    for (uint8_t addr = 0; addr < IBUS_SLAVE_ADDRESS_COUNT; addr++) {
        assertRow(addr, types[addr], 2);
    }
}

static void test_type5_matches_iNav_table_and_4byte_rows(void)
{
    static const uint8_t types[IBUS_SLAVE_ADDRESS_COUNT] = {
        0x00, 0x03, 0x0d, 0x0e, 0x07, 0x05, 0x8a, 0x04,
        0x0c, 0x80, 0xf9, 0x06, 0x81, 0x88, 0x89, 0x7e,
    };

    static const uint8_t sizes[IBUS_SLAVE_ADDRESS_COUNT] = {
        2, 2, 2, 2, 2, 2, 4, 2, 2, 2, 2, 2, 2, 4, 4, 2,
    };

    setTelemetryType(5);
    for (uint8_t addr = 0; addr < IBUS_SLAVE_ADDRESS_COUNT; addr++) {
        assertRow(addr, types[addr], sizes[addr]);
    }
}

static void test_type7_and_type8_match_iNav_table(void)
{
    static const uint8_t types[IBUS_SLAVE_ADDRESS_COUNT] = {
        0x00, 0x03, 0x0b, 0x05, 0x08, 0x0a, 0x09, 0x11,
        0x14, 0x15, 0x7e, 0x80, 0x81, 0x82, 0x83, 0x16,
    };

    static const uint8_t sizes[IBUS_SLAVE_ADDRESS_COUNT] = {
        2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 4, 4, 4, 4, 2,
    };

    for (uint8_t type = 7; type <= 8; type++) {
        setTelemetryType(type);
        for (uint8_t addr = 0; addr < IBUS_SLAVE_ADDRESS_COUNT; addr++) {
            assertRow(addr, types[addr], sizes[addr]);
        }
    }
}

static void test_type5_armed_and_mode_are_independent(void)
{
    setTelemetryType(5);
    s_navMode = NAV_RTH;

    s_armed = false;
    TEST_ASSERT_EQUAL_UINT32(1u, measurement(2)); /* inverted for type < 8 */
    TEST_ASSERT_EQUAL_UINT32(6u, measurement(3)); /* Mode2 RTH */

    s_armed = true;
    TEST_ASSERT_EQUAL_UINT32(0u, measurement(2));
    TEST_ASSERT_EQUAL_UINT32(6u, measurement(3));
}

static void test_type7_and_type8_armed_and_mode_are_independent(void)
{
    for (uint8_t type = 7; type <= 8; type++) {
        setTelemetryType(type);
        s_navMode = NAV_RTH;

        s_armed = false;
        TEST_ASSERT_EQUAL_UINT32(type == 7 ? 1u : 0u, measurement(9));
        TEST_ASSERT_EQUAL_UINT32(6u, measurement(15));

        s_armed = true;
        TEST_ASSERT_EQUAL_UINT32(type == 7 ? 0u : 1u, measurement(9));
        TEST_ASSERT_EQUAL_UINT32(6u, measurement(15));
    }
}

static void test_acc_x_y_z_follow_iNav_row_semantics(void)
{
    setTelemetryType(0);

    /* ACC_Z value = yaw*10 in cdeg (iNav ibus_shared.c:205-207). */
    TEST_ASSERT_EQUAL_UINT32(3000u, measurement(4));

    /*
     * iNav type 3 gives addresses 13/14 the ACC_X/ACC_Y *type* but the
     * GPS_LON1/GPS_LAT1 *value* (ibus.c:207-212), so the dispatched value is
     * the whole-degree coordinate, not attitude.
     */
    setTelemetryType(3);
    TEST_ASSERT_EQUAL_UINT32(3000u, measurement(4));
    TEST_ASSERT_EQUAL_HEX8(0x09, rowType(13));
    TEST_ASSERT_EQUAL_HEX8(0x08, rowType(14));
    TEST_ASSERT_EQUAL_UINT32((uint16_t)(-123456789 / 100000),
                             measurement(13));
    TEST_ASSERT_EQUAL_UINT32(483456789u / 100000u, measurement(14));
}

static void test_type0_representative_values(void)
{
    setTelemetryType(0);

    TEST_ASSERT_EQUAL_UINT32(0u, measurement(0));
    TEST_ASSERT_EQUAL_UINT32(1200u, measurement(1));
    TEST_ASSERT_EQUAL_UINT32(650u, measurement(2)); /* 25.0 C + 400 */
    /* iNav USE_SPD_RPM makes address 3 the RPM row; no ESC data -> 0. */
    TEST_ASSERT_EQUAL_UINT32(0u, measurement(3));

    /* iNav type 3 explicitly maps address 3 to S85/STATUS. */
    setTelemetryType(3);
    TEST_ASSERT_EQUAL_UINT32(1u + 12u * 1000u + 3u * 100u + 500u,
                             measurement(3));
    setTelemetryType(0);

    TEST_ASSERT_EQUAL_UINT32(3000u, measurement(4));
    TEST_ASSERT_EQUAL_UINT32(123u, measurement(5));
    TEST_ASSERT_EQUAL_UINT32(1234u, measurement(6)); /* baro.BaroAlt cm */
    TEST_ASSERT_EQUAL_UINT32(90u, measurement(7));   /* 9000 cdeg -> deg */
    TEST_ASSERT_EQUAL_UINT32(123u, measurement(8));  /* 12345 cm -> m */
    TEST_ASSERT_EQUAL_UINT32(123u, measurement(9));  /* 12345 cdeg -> deg */
    TEST_ASSERT_EQUAL_UINT32(123u, measurement(10));
    TEST_ASSERT_EQUAL_UINT32(5678u, measurement(11));
    TEST_ASSERT_EQUAL_UINT32((uint16_t)(-5678), measurement(12));
    TEST_ASSERT_EQUAL_UINT32(4834u, measurement(13));
    TEST_ASSERT_EQUAL_UINT32((uint16_t)(-1234), measurement(14));
    TEST_ASSERT_EQUAL_UINT32(360u, measurement(15));
}

static void test_type3_status_and_attitude_rows(void)
{
    setTelemetryType(3);

    TEST_ASSERT_EQUAL_UINT32(1u + 12u * 1000u + 3u * 100u + 500u,
                             measurement(3));
    TEST_ASSERT_EQUAL_UINT32(3000u, measurement(4));
    TEST_ASSERT_EQUAL_UINT32(1234u, measurement(6));
    TEST_ASSERT_EQUAL_UINT32((uint16_t)(-123456789 / 100000),
                             measurement(13));
    TEST_ASSERT_EQUAL_UINT32(483456789u / 100000u, measurement(14));
    TEST_ASSERT_EQUAL_UINT32(360u, measurement(15));
}

static void test_type5_values_and_4byte_payloads(void)
{
    setTelemetryType(5);

    TEST_ASSERT_EQUAL_UINT32(1234u, measurement(6));
    TEST_ASSERT_EQUAL_UINT32(250u, measurement(11));
    TEST_ASSERT_EQUAL_UINT32(((uint32_t)3u << 8) + 12u, measurement(12));
    TEST_ASSERT_EQUAL_INT32(-123456789, (int32_t)measurement(13));
    TEST_ASSERT_EQUAL_INT32(483456789, (int32_t)measurement(14));
    TEST_ASSERT_EQUAL_UINT32(360u, measurement(15));
}

static void test_esc_rpm_reports_mechanical_rpm_div_100(void)
{
    static const struct {
        uint32_t rpm;
        uint16_t expected;
    } vectors[] = {
        { 200u, 2u },   /* 14 poles, erpm 14 */
        { 257u, 2u },   /* 14 poles, erpm 18 */
        { 3333u, 33u }, /* 6 poles, erpm 100 */
        { 12u, 0u },    /* 32 poles, erpm 2 */
        { 150u, 1u },   /* 4 poles, erpm 3 */
        { 99u, 0u },
        { 100u, 1u },
    };

    setTelemetryType(0);

    /* iNav USE_SPD_RPM maps address 3 (sensor 4) to IBUS_MEAS_VALUE_RPM
     * before the type branches without changing the 2-byte RPM row type. */
    assertRow(3, IBUS_MEAS_TYPE_RPM, 2);

    s_escPtr = &s_escData;
    s_escData.dataAge = 0u;
    for (size_t i = 0; i < sizeof(vectors) / sizeof(vectors[0]); i++) {
        s_escData.rpm = vectors[i].rpm;
        TEST_ASSERT_EQUAL_UINT32(vectors[i].expected, measurement(3));
    }

    /* iNav accepts a sample at the age limit; stale data sends 0. */
    s_escData.rpm = 150u;
    s_escData.dataAge = ESC_DATA_MAX_AGE;
    TEST_ASSERT_EQUAL_UINT32(1u, measurement(3));

    s_escData.dataAge = (uint8_t)(ESC_DATA_MAX_AGE + 1u);
    TEST_ASSERT_EQUAL_UINT32(0u, measurement(3));

    /* No ESC source returns 0 rather than a throttle percent. */
    s_escPtr = NULL;
    s_rcThrottle = 2000u;
    TEST_ASSERT_EQUAL_UINT32(0u, measurement(3));
}

static void test_type7_values_and_4byte_payloads(void)
{
    setTelemetryType(7);

    TEST_ASSERT_EQUAL_UINT32(((uint32_t)3u << 8) + 12u, measurement(2));
    TEST_ASSERT_EQUAL_UINT32(123u, measurement(3));
    TEST_ASSERT_EQUAL_UINT32(3000u, measurement(7));
    TEST_ASSERT_EQUAL_UINT32(123u, measurement(8));
    TEST_ASSERT_EQUAL_UINT32(483456789u, measurement(11));
    TEST_ASSERT_EQUAL_INT32(-123456789, (int32_t)measurement(12));
    TEST_ASSERT_EQUAL_UINT32(12300u, measurement(13)); /* altMm / 10 cm */
    TEST_ASSERT_EQUAL_UINT32(1234u, measurement(14));
    TEST_ASSERT_EQUAL_UINT32(360u, measurement(10));
}

static void test_speed_bit_selects_the_speed_rows(void)
{
    setTelemetryType((uint8_t)(3u | 0x80u));
    TEST_ASSERT_EQUAL_HEX8(0x0b, rowType(15));
    TEST_ASSERT_EQUAL_UINT32(1000u, measurement(15));

    setTelemetryType(0x80u);
    TEST_ASSERT_EQUAL_HEX8(0x02, rowType(15)); /* base row keeps SPE value */
    TEST_ASSERT_EQUAL_UINT32(360u, measurement(15));
}

static void test_missing_sources_write_zero(void)
{
    setTelemetryType(0);
    s_haveFix = false;
    s_communication = false;
    s_haveBaro = false;
    s_baroDetected = false;
    s_haveAttitude = false;
    s_haveImu = false;
    s_amperageConfigured = false;
    s_battery01V = 0;

    TEST_ASSERT_EQUAL_UINT32(0u, measurement(1));
    TEST_ASSERT_EQUAL_UINT32(0u, measurement(2));
    TEST_ASSERT_EQUAL_UINT32(0u, measurement(3)); /* RPM row, no ESC data */
    TEST_ASSERT_EQUAL_UINT32(0u, measurement(4));
    TEST_ASSERT_EQUAL_UINT32(0u, measurement(5));
    TEST_ASSERT_EQUAL_UINT32(0u, measurement(6));
    TEST_ASSERT_EQUAL_UINT32(0u, measurement(15));

    setTelemetryType(3);
    TEST_ASSERT_EQUAL_UINT32(1u, measurement(3)); /* mode-only status word */
}

static void test_status_packs_mode_sats_fix_home_hdop(void)
{
    setTelemetryType(3);
    TEST_ASSERT_EQUAL_UINT32(1u + 12u * 1000u + 3u * 100u + 500u,
                             measurement(3));
}

static void test_angle_mode_status_uses_mode_one(void)
{
    s_boxMask = 1u << BOXANGLE;
    setTelemetryType(3);
    TEST_ASSERT_EQUAL_UINT32(3u + 12u * 1000u + 3u * 100u + 500u,
                             measurement(3));
}

static void test_rth_box_status_uses_mode_one(void)
{
    s_boxMask = 1u << BOXNAVRTH;
    setTelemetryType(3);
    TEST_ASSERT_EQUAL_UINT32(7u + 12u * 1000u + 3u * 100u + 500u,
                             measurement(3));
}

/* iNav's Mode1 array stops at 12 initialisers, so FAILSAFE maps to 0. */
static void test_failsafe_status_uses_iNav_zero_slot(void)
{
    flightModeFlags = FAILSAFE_MODE;
    s_boxMask = 1u << BOXANGLE;
    setTelemetryType(3);
    TEST_ASSERT_EQUAL_UINT32(0u + 12u * 1000u + 3u * 100u + 500u,
                             measurement(3));
}

static void test_no_fix_reports_fix_one_and_no_home_flag(void)
{
    s_fix.valid = false;
    s_fix.fixType = 0;
    s_haveOrigin = false;
    setTelemetryType(3);
    TEST_ASSERT_EQUAL_UINT32(1u + 12u * 1000u + 1u * 100u,
                             measurement(3));
}

/* iNav gates the whole GNSS block on SENSOR_GPS, not on GPS_FIX. */
static void test_no_communication_zeroes_fix_and_gnss_fields(void)
{
    s_communication = false;

    setTelemetryType(3);
    TEST_ASSERT_EQUAL_UINT32(1u, measurement(3));

    setTelemetryType(0);
    TEST_ASSERT_EQUAL_UINT32(0u, measurement(9));
    TEST_ASSERT_EQUAL_UINT32(0u, measurement(10));
    TEST_ASSERT_EQUAL_UINT32(0u, measurement(11));
    TEST_ASSERT_EQUAL_UINT32(0u, measurement(12));
    TEST_ASSERT_EQUAL_UINT32(0u, measurement(13));
    TEST_ASSERT_EQUAL_UINT32(0u, measurement(14));
    TEST_ASSERT_EQUAL_UINT32(0u, measurement(15));
}

/* Communication with fixType 0 still sends the published values. */
static void test_communication_without_fix_reports_fix_one_and_sends_fields(void)
{
    s_communication = true;
    s_haveOrigin = false;
    s_fix.valid = false;
    s_fix.fixType = 0;

    setTelemetryType(3);
    TEST_ASSERT_EQUAL_UINT32(1u + 12u * 1000u + 1u * 100u, measurement(3));

    setTelemetryType(0);
    TEST_ASSERT_EQUAL_UINT32(123u, measurement(9));
    TEST_ASSERT_EQUAL_UINT32(123u, measurement(10));
    TEST_ASSERT_EQUAL_UINT32(5678u, measurement(11));
    TEST_ASSERT_EQUAL_UINT32((uint16_t)(-5678), measurement(12));
    TEST_ASSERT_EQUAL_UINT32(4834u, measurement(13));
    TEST_ASSERT_EQUAL_UINT32((uint16_t)(-1234), measurement(14));
    TEST_ASSERT_EQUAL_UINT32(360u, measurement(15));
}

static void test_communication_with_2d_fix_reports_fix_two(void)
{
    s_fix.fixType = 1;
    setTelemetryType(3);
    TEST_ASSERT_EQUAL_UINT32(1u + 12u * 1000u + 2u * 100u + 500u,
                             measurement(3));
}

static void test_communication_with_3d_fix_reports_fix_three(void)
{
    s_fix.fixType = 2;
    setTelemetryType(3);
    TEST_ASSERT_EQUAL_UINT32(1u + 12u * 1000u + 3u * 100u + 500u,
                             measurement(3));
}

static void test_altitude_uses_baro_altitude_not_fused_estimate(void)
{
    setTelemetryType(0);
    s_baroAltCm = 1234;
    s_estimate.altitudeCm = 9999;
    TEST_ASSERT_EQUAL_UINT32(1234u, measurement(6));

    s_baroDetected = false;
    TEST_ASSERT_EQUAL_UINT32(0u, measurement(6));
}

static void test_temperature_falls_back_to_imu(void)
{
    s_haveBaro = false;
    s_haveImu = true;
    s_imu.tempCentiC = 3000; /* 30.0 C */
    TEST_ASSERT_EQUAL_UINT32(700u, measurement(2));
}


static void test_type6_pitot_available_uses_vspeed(void)
{
    s_pitotHardware = 6;
    s_bridgeAirspeedCms = 1234.6f;
    s_bridgeValid = true;
    setTelemetryType(6);

    TEST_ASSERT_EQUAL_HEX8(0x12, rowType(9)); /* IBUS_MEAS_TYPE1_VERTICAL_SPEED */
    TEST_ASSERT_EQUAL_UINT8(2, rowSize(9));
    TEST_ASSERT_EQUAL_UINT32(1234u, measurement(9));
}

static void test_type6_without_pitot_uses_pres(void)
{
    s_pitotHardware = 0;
    s_hilAirspeedFresh = false;
    setTelemetryType(6);

    TEST_ASSERT_EQUAL_HEX8(0x41, rowType(9)); /* IBUS_MEAS_TYPE1_PRES */
    TEST_ASSERT_EQUAL_UINT32(10132u, measurement(9));
}

static void test_type4_pitot_available_uses_vspeed(void)
{
    s_pitotHardware = 6;
    s_bridgeAirspeedCms = 2500.0f;
    s_bridgeValid = true;
    setTelemetryType(4);

    TEST_ASSERT_EQUAL_HEX8(0x0a, rowType(11)); /* IBUS_MEAS_TYPE_VSPEED */
    TEST_ASSERT_EQUAL_UINT32(2500u, measurement(11));
}

static void test_type4_without_pitot_uses_pres(void)
{
    s_pitotHardware = 0;
    s_hilAirspeedFresh = false;
    setTelemetryType(4);

    TEST_ASSERT_EQUAL_HEX8(0x41, rowType(11)); /* IBUS_MEAS_TYPE_PRES */
    TEST_ASSERT_EQUAL_UINT32(10132u, measurement(11));
}

static void test_hil_airspeed_freshness_switches_type6_row(void)
{
    s_pitotHardware = 0;
    s_hilAirspeedFresh = true;
    s_bridgeAirspeedCms = 800.2f;
    s_bridgeValid = true;
    setTelemetryType(6);
    TEST_ASSERT_EQUAL_HEX8(0x12, rowType(9));
    TEST_ASSERT_EQUAL_UINT32(800u, measurement(9));

    /* HIL freshness expired: no configured MSP pitot -> PRES row again. */
    s_hilAirspeedFresh = false;
    setTelemetryType(6);
    TEST_ASSERT_EQUAL_HEX8(0x41, rowType(9));
}

static void test_vspeed_zero_when_bridge_is_stale_or_saturates(void)
{
    s_pitotHardware = 6;
    s_bridgeAirspeedCms = 900.0f;
    s_bridgeValid = false;
    setTelemetryType(6);
    TEST_ASSERT_EQUAL_UINT32(0u, measurement(9));

    s_bridgeValid = true;
    s_bridgeAirspeedCms = 70000.0f;
    setTelemetryType(6);
    TEST_ASSERT_EQUAL_UINT32(65535u, measurement(9));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_type0_matches_iNav_default_table);
    RUN_TEST(test_type3_matches_iNav_table);
    RUN_TEST(test_type5_matches_iNav_table_and_4byte_rows);
    RUN_TEST(test_type7_and_type8_match_iNav_table);
    RUN_TEST(test_type5_armed_and_mode_are_independent);
    RUN_TEST(test_type7_and_type8_armed_and_mode_are_independent);
    RUN_TEST(test_acc_x_y_z_follow_iNav_row_semantics);
    RUN_TEST(test_type0_representative_values);
    RUN_TEST(test_type3_status_and_attitude_rows);
    RUN_TEST(test_type5_values_and_4byte_payloads);
    RUN_TEST(test_esc_rpm_reports_mechanical_rpm_div_100);
    RUN_TEST(test_type7_values_and_4byte_payloads);
    RUN_TEST(test_speed_bit_selects_the_speed_rows);
    RUN_TEST(test_type6_pitot_available_uses_vspeed);
    RUN_TEST(test_type6_without_pitot_uses_pres);
    RUN_TEST(test_type4_pitot_available_uses_vspeed);
    RUN_TEST(test_type4_without_pitot_uses_pres);
    RUN_TEST(test_hil_airspeed_freshness_switches_type6_row);
    RUN_TEST(test_vspeed_zero_when_bridge_is_stale_or_saturates);
    RUN_TEST(test_missing_sources_write_zero);
    RUN_TEST(test_status_packs_mode_sats_fix_home_hdop);
    RUN_TEST(test_angle_mode_status_uses_mode_one);
    RUN_TEST(test_rth_box_status_uses_mode_one);
    RUN_TEST(test_failsafe_status_uses_iNav_zero_slot);
    RUN_TEST(test_no_fix_reports_fix_one_and_no_home_flag);
    RUN_TEST(test_no_communication_zeroes_fix_and_gnss_fields);
    RUN_TEST(test_communication_without_fix_reports_fix_one_and_sends_fields);
    RUN_TEST(test_communication_with_2d_fix_reports_fix_two);
    RUN_TEST(test_communication_with_3d_fix_reports_fix_three);
    RUN_TEST(test_altitude_uses_baro_altitude_not_fused_estimate);
    RUN_TEST(test_temperature_falls_back_to_imu);
    return UNITY_END();
}
