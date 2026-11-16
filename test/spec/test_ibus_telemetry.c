/*
 * IBUS telemetry status regression.
 *
 * Address 3 in iNav is IBUS_MEAS_VALUE_STATUS, not throttle:
 * mode1 + satellites*1000 + fix*100 + home*500 + HDOP*10.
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
#include "sensors/sensor_bus.h"

static gnssFix_t s_fix;
static bool s_haveFix;
static bool s_communication;
static bool s_haveOrigin;
uint32_t flightModeFlags;
static uint32_t s_boxMask;
static navState_t s_navMode;
static uint16_t s_battery01V;
static uint16_t s_amperage;
static bool s_amperageConfigured;
static attitudeSnapshot_t s_attitude;
static bool s_haveAttitude;
static baroSample_t s_baro;
static bool s_haveBaro;
static waypoint_t s_home;
static altEstimate_t s_estimate;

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
    return s_amperage;
}

const altEstimate_t *altEstimatorGet(void)
{
    return &s_estimate;
}

const position_t *positionGet(void)
{
    return NULL;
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
    return 0;
}

int32_t waypointDistanceCm(const position_t *from, const waypoint_t *to)
{
    (void)from;
    (void)to;
    return 0;
}

uint32_t rcModesGetBoxMask(void)
{
    return s_boxMask;
}


navState_t navGetMode(void)
{
    return s_navMode;
}

uint32_t platformMillis(void)
{
    return 0;
}

int serialWrite(uint8_t identifier, const uint8_t *data, int len)
{
    (void)identifier;
    (void)data;
    return len;
}

bool serialWaitTxDone(uint8_t identifier, uint32_t timeoutMs)
{
    (void)identifier;
    (void)timeoutMs;
    return true;
}

int serialRead(uint8_t identifier, uint8_t *buf, int maxLen, int timeoutMs)
{
    (void)identifier;
    (void)buf;
    (void)maxLen;
    (void)timeoutMs;
    return 0;
}

void setUp(void)
{
    memset(&s_fix, 0, sizeof(s_fix));
    s_haveFix = true;
    s_communication = true;
    s_fix.valid = true;
    s_fix.fixType = 2;
    s_fix.satellites = 12;
    s_fix.hdop = 150;
    s_haveOrigin = true;
    flightModeFlags = 0u;
    s_boxMask = 0;
    s_navMode = NAV_MANUAL;
    s_battery01V = 1200;
    s_amperage = 0;
    s_amperageConfigured = false;
    memset(&s_attitude, 0, sizeof(s_attitude));
    s_haveAttitude = false;
    memset(&s_baro, 0, sizeof(s_baro));
    s_haveBaro = false;
    memset(&s_home, 0, sizeof(s_home));
    memset(&s_estimate, 0, sizeof(s_estimate));
    (void)ibusSlaveInitState(ibusSlaveDefaultState(), 0);
}

void tearDown(void)
{
}

static uint32_t measurement(uint8_t address)
{
    ibusTelemetryProcess();
    return ibusSlaveDefaultState()->measurements[address];
}

static void test_status_packs_mode_sats_fix_home_hdop(void)
{
    TEST_ASSERT_EQUAL_UINT32(1u + 12u * 1000u + 3u * 100u + 500u,
                             measurement(3));
}

static void test_angle_mode_status_uses_mode_one(void)
{
    s_boxMask = 1u << BOXANGLE;
    TEST_ASSERT_EQUAL_UINT32(3u + 12u * 1000u + 3u * 100u + 500u,
                             measurement(3));
}

static void test_rth_box_status_uses_mode_one(void)
{
    s_boxMask = 1u << BOXNAVRTH;
    TEST_ASSERT_EQUAL_UINT32(7u + 12u * 1000u + 3u * 100u + 500u,
                             measurement(3));
}

static void test_failsafe_status_wins(void)
{
    flightModeFlags = FAILSAFE_MODE;
    s_boxMask = 1u << BOXANGLE;
    TEST_ASSERT_EQUAL_UINT32(9u + 12u * 1000u + 3u * 100u + 500u,
                             measurement(3));
}

static void test_no_fix_reports_fix_one_and_no_home_flag(void)
{
    s_fix.valid = false;
    s_fix.fixType = 0;
    s_haveOrigin = false;
    TEST_ASSERT_EQUAL_UINT32(1u + 12u * 1000u + 1u * 100u,
                             measurement(3));
}

static void publishKnownGnssValues(void)
{
    s_fix.courseCdeg = 12345;
    s_fix.altMm = 123000;
    s_fix.latE7 = 483456789;
    s_fix.lonE7 = 112345678;
    s_fix.speedCms = 1000;
}

static void assertKnownGnssFields(void)
{
    TEST_ASSERT_EQUAL_UINT32(123u, measurement(9));
    TEST_ASSERT_EQUAL_UINT32(123u, measurement(10));
    TEST_ASSERT_EQUAL_UINT32(5678u, measurement(11));
    TEST_ASSERT_EQUAL_UINT32(4567u, measurement(12));
    TEST_ASSERT_EQUAL_UINT32(4834u, measurement(13));
    TEST_ASSERT_EQUAL_UINT32(1123u, measurement(14));
    TEST_ASSERT_EQUAL_UINT32(360u, measurement(15));
}

/* iNav gates the whole GNSS block on SENSOR_GPS, not on GPS_FIX. */
static void test_no_communication_zeroes_fix_and_gnss_fields(void)
{
    s_communication = false;
    publishKnownGnssValues();

    TEST_ASSERT_EQUAL_UINT32(1u, measurement(3));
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
    publishKnownGnssValues();

    TEST_ASSERT_EQUAL_UINT32(1u + 12u * 1000u + 1u * 100u, measurement(3));
    assertKnownGnssFields();
}

static void test_communication_with_2d_fix_reports_fix_two(void)
{
    s_fix.fixType = 1;
    TEST_ASSERT_EQUAL_UINT32(1u + 12u * 1000u + 2u * 100u + 500u,
                             measurement(3));
}

static void test_communication_with_3d_fix_reports_fix_three(void)
{
    s_fix.fixType = 2;
    TEST_ASSERT_EQUAL_UINT32(1u + 12u * 1000u + 3u * 100u + 500u,
                             measurement(3));
}

static void test_altitude_uses_fused_estimate(void)
{
    s_estimate.valid = true;
    s_estimate.altitudeCm = 1234;
    TEST_ASSERT_EQUAL_UINT32(1234u, measurement(6));

    s_estimate.valid = false;
    TEST_ASSERT_EQUAL_UINT32(0u, measurement(6));

    s_estimate.valid = true;
    s_estimate.altitudeCm = -100;
    TEST_ASSERT_EQUAL_UINT32(0u, measurement(6));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_altitude_uses_fused_estimate);
    RUN_TEST(test_status_packs_mode_sats_fix_home_hdop);
    RUN_TEST(test_angle_mode_status_uses_mode_one);
    RUN_TEST(test_rth_box_status_uses_mode_one);
    RUN_TEST(test_failsafe_status_wins);
    RUN_TEST(test_no_fix_reports_fix_one_and_no_home_flag);
    RUN_TEST(test_no_communication_zeroes_fix_and_gnss_fields);
    RUN_TEST(test_communication_without_fix_reports_fix_one_and_sends_fields);
    RUN_TEST(test_communication_with_2d_fix_reports_fix_two);
    RUN_TEST(test_communication_with_3d_fix_reports_fix_three);
    return UNITY_END();
}
