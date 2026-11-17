/*
 * P11 - OSD wind element tests.
 *
 * The estimator getters are stubbed so the test pins the renderer format:
 * iNav's wind symbols, the decoration index and the centi-km/h 3-character
 * number.  An invalid estimate must leave the element blank.
 */
#include "unity.h"

#include "config/feature_map.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "math/fixed.h"
#include "nav/geozone.h"
#include "nav/gnss_solution.h"
#include "nav/nav.h"
#include "nav/nmea.h"
#include "osd/osd.h"
#include "rc/failsafe.h"
#include "rc/rc_output.h"
#include "rx/rx.h"
#include "sensors/bmp180.h"

#include <stdio.h>
#include <string.h>

static bool s_valid;
static q16_t s_horizontal;
static q16_t s_vertical;
static int32_t s_course;
static int32_t s_rollCdeg;
static int32_t s_pitchCdeg;
static int32_t s_yawCdeg;
static bool s_attValid;
static rxRuntimeState_t s_rxState;
static uint32_t s_boxMask;
static bool s_armed;

static failsafePhase_e s_failsafePhase;
static bool s_failsafeActive;
static bool s_failsafeReceiving;
static bool s_failsafeLatch;
static bool s_emergencyLanding;
static fwAutolandStage_t s_autolandStage;
static navState_t s_navMode;
static bool s_waypointsValid;
static bool s_gnssHaveFix;
static gnssFix_t s_gnssFix;
static uint8_t s_gnssHwStatus;

/* osd.c holds weak geozone seams; this target supplies the real shapes. */
geozone_t geozone;
static bool s_geozoneActive;
static bool s_geozoneHealthy;
static bool s_geozoneBlocksArming;

bool geozoneIsActive(void)
{
    return s_geozoneActive;
}

bool navigationPositionEstimateIsHealthy(void)
{
    return s_geozoneHealthy;
}

bool geozoneIsBlockingArming(void)
{
    return s_geozoneBlocksArming;
}

uint32_t stateFlags;
uint32_t flightModeFlags;

bool gnssGetFix(gnssFix_t *out)
{
    if (!s_gnssHaveFix) {
        return false;
    }
    *out = s_gnssFix;
    return true;
}

uint8_t gnssSolutionHwStatus(void)
{
    return s_gnssHwStatus;
}

bool windEstimatorValid(void)
{
    return s_valid;
}

q16_t windEstimatorHorizontalSpeed(int32_t *courseCdeg)
{
    if (courseCdeg != NULL) {
        *courseCdeg = s_course;
    }
    return s_horizontal;
}

q16_t windEstimatorSpeed(int axis)
{
    return axis == 2 ? s_vertical : 0;
}

const rxRuntimeState_t *rxGetRuntimeState(void)
{
    return &s_rxState;
}

uint16_t rxGetChannelValue(uint8_t channel)
{
    (void)channel;
    return 1500;
}

uint32_t platformMillis(void)
{
    return 0;
}

bool sensorBusGetBaro(baroSample_t *out)
{
    (void)out;
    return false;
}

float mspSensorGetDiffPressure(void)
{
    return 0.0f;
}

bool feature(uint32_t mask)
{
    (void)mask;
    return true;
}

uint32_t rcModesGetBoxMask(void)
{
    return s_boxMask;
}

bool isFwAutoModeActive(boxId_e mode)
{
    if (mode == BOXAUTOTUNE) {
        return (s_boxMask & (1u << BOXAUTOTUNE)) != 0u;
    }
    return false;
}

failsafePhase_e failsafePhase(void)
{
    return s_failsafePhase;
}

bool failsafeIsActive(void)
{
    return s_failsafeActive;
}

bool failsafeIsReceivingRxData(void)
{
    return s_failsafeReceiving;
}

bool failsafeArmingDisabledBySystem(void)
{
    return s_failsafeLatch;
}

bool failsafeArmingDisabledByRxLink(void)
{
    return !s_failsafeReceiving;
}

bool rcOutputIsArmed(void)
{
    return s_armed;
}

bool navEmergencyLandingActive(void)
{
    return s_emergencyLanding;
}

fwAutolandStage_t navAutolandGetStage(void)
{
    return s_autolandStage;
}

navState_t navGetMode(void)
{
    return s_navMode;
}

bool waypointListValid(void)
{
    return s_waypointsValid;
}

uint8_t pidGainToWire(q16_t gain)
{
    (void)gain;
    return 0;
}

bool mspFcSnapshotAttitude(int32_t *rollCdeg, int32_t *pitchCdeg,
                           int32_t *yawCdeg, bool *valid)
{
    *rollCdeg = s_rollCdeg;
    *pitchCdeg = s_pitchCdeg;
    *yawCdeg = s_yawCdeg;
    *valid = s_attValid;
    return true;
}

void setUp(void)
{
    memset(&s_rxState, 0, sizeof(s_rxState));
    s_valid = false;
    s_horizontal = 0;
    s_vertical = 0;
    s_course = 0;
    s_rollCdeg = 0;
    s_pitchCdeg = 0;
    s_yawCdeg = 0;
    s_attValid = true;
    s_boxMask = 0;
    s_armed = false;
    s_failsafePhase = FAILSAFE_IDLE;
    s_failsafeActive = false;
    s_failsafeReceiving = true;
    s_failsafeLatch = false;
    s_emergencyLanding = false;
    s_autolandStage = FW_AUTOLAND_STAGE_NONE;
    s_navMode = NAV_MANUAL;
    s_waypointsValid = false;
    s_gnssHaveFix = true;
    memset(&s_gnssFix, 0, sizeof(s_gnssFix));
    s_gnssHwStatus = 0;
    memset(&geozone, 0, sizeof(geozone));
    s_geozoneActive = false;
    s_geozoneHealthy = false;
    s_geozoneBlocksArming = false;
    stateFlags = AIRPLANE;
    osdInit();
    memset(osdLayouts()->item_pos, 0, sizeof(osdLayouts()->item_pos));
    osdLayouts()->item_pos[0][OSD_WIND_SPEED_HORIZONTAL] =
        OSD_POS(0, 0) | OSD_VISIBLE_FLAG;
    osdLayouts()->item_pos[0][OSD_WIND_SPEED_VERTICAL] =
        OSD_POS(0, 1) | OSD_VISIBLE_FLAG;
    osdSetLayout(0);
}

void tearDown(void)
{
}

static void test_horizontal_renders_inav_symbols_and_kmh(void)
{
    s_valid = true;
    s_horizontal = 1000 * Q16_ONE;
    s_course = 9000;

    osdRender();

    TEST_ASSERT_EQUAL_HEX16(SYM_WIND_HORIZONTAL, osdCharAt(0, 0));
    TEST_ASSERT_EQUAL_HEX16(SYM_DECORATION + 2, osdCharAt(1, 0));
    TEST_ASSERT_EQUAL_HEX16('3', osdCharAt(2, 0));
    TEST_ASSERT_EQUAL_HEX16(
        (uint16_t)(('6' - '0') + SYM_ZERO_HALF_TRAILING_DOT), osdCharAt(3, 0));
    TEST_ASSERT_EQUAL_HEX16('0', osdCharAt(4, 0));
    TEST_ASSERT_EQUAL_HEX16(SYM_KMH, osdCharAt(5, 0));
}

static void test_horizontal_direction_follows_yaw(void)
{
    s_valid = true;
    s_horizontal = 1000 * Q16_ONE;
    s_course = 9000;

    s_yawCdeg = 0;
    osdRender();
    TEST_ASSERT_EQUAL_HEX16(SYM_DECORATION + 2, osdCharAt(1, 0));

    s_yawCdeg = 9000;
    osdRender();
    TEST_ASSERT_EQUAL_HEX16(SYM_DECORATION, osdCharAt(1, 0));
}

static void test_vertical_up_and_down_symbols(void)
{
    s_valid = true;
    s_vertical = -200 * Q16_ONE;

    osdRender();

    TEST_ASSERT_EQUAL_HEX16(SYM_WIND_VERTICAL, osdCharAt(0, 1));
    TEST_ASSERT_EQUAL_HEX16(SYM_AH_DECORATION_UP, osdCharAt(1, 1));
    TEST_ASSERT_EQUAL_HEX16(
        (uint16_t)(('7' - '0') + SYM_ZERO_HALF_TRAILING_DOT), osdCharAt(2, 1));
    TEST_ASSERT_EQUAL_HEX16('2', osdCharAt(3, 1));
    TEST_ASSERT_EQUAL_HEX16('0', osdCharAt(4, 1));
    TEST_ASSERT_EQUAL_HEX16(SYM_KMH, osdCharAt(5, 1));

    s_vertical = 200 * Q16_ONE;
    osdRender();
    TEST_ASSERT_EQUAL_HEX16(SYM_AH_DECORATION_DOWN, osdCharAt(1, 1));
}

static void test_invalid_estimate_leaves_the_element_blank(void)
{
    s_valid = false;
    s_horizontal = 1000 * Q16_ONE;
    s_vertical = -200 * Q16_ONE;

    osdRender();

    TEST_ASSERT_EQUAL_HEX16(SYM_BLANK, osdCharAt(0, 0));
    TEST_ASSERT_EQUAL_HEX16(SYM_BLANK, osdCharAt(1, 0));
    TEST_ASSERT_EQUAL_HEX16(SYM_BLANK, osdCharAt(2, 0));
    TEST_ASSERT_EQUAL_HEX16(SYM_BLANK, osdCharAt(0, 1));
    TEST_ASSERT_EQUAL_HEX16(SYM_BLANK, osdCharAt(1, 1));
    TEST_ASSERT_EQUAL_HEX16(SYM_BLANK, osdCharAt(2, 1));
}

static void showSystemMessages(void)
{
    osdLayouts()->item_pos[0][OSD_MESSAGES] = OSD_POS(1, 13) | OSD_VISIBLE_FLAG;
    osdSetLayout(0);
}

static void assertSystemMessage(const char *expected)
{
    size_t length = strlen(expected);
    size_t offset = length < OSD_MESSAGE_LENGTH
                        ? (OSD_MESSAGE_LENGTH - length) / 2u
                        : 0u;
    size_t copy = length < OSD_MESSAGE_LENGTH - offset
                      ? length
                      : OSD_MESSAGE_LENGTH - offset;

    for (uint8_t i = 0; i < OSD_MESSAGE_LENGTH; ++i) {
        uint16_t want = SYM_BLANK;

        if (i >= offset && i < offset + copy) {
            want = (uint16_t)(uint8_t)expected[i - offset];
        }
        TEST_ASSERT_EQUAL_HEX16(want, osdCharAt((uint8_t)(1u + i), 13));
    }
}

static void test_factory_layout_messages_and_copies(void)
{
    osdLayoutsReset();

    TEST_ASSERT_EQUAL_HEX16(OSD_POS(1, 13) | OSD_VISIBLE_FLAG,
                            osdLayouts()->item_pos[0][OSD_MESSAGES]);
    for (uint8_t layout = 1; layout < OSD_LAYOUT_COUNT; ++layout) {
        for (uint8_t item = 0; item < OSD_ITEM_COUNT; ++item) {
            TEST_ASSERT_EQUAL_HEX16(
                (uint16_t)(osdLayouts()->item_pos[0][item] &
                           (uint16_t)~OSD_VISIBLE_FLAG),
                osdLayouts()->item_pos[layout][item]);
        }
    }
}

static void test_messages_blank_when_idle(void)
{
    osdLayoutsReset();
    osdSetLayout(0);

    osdRender();

    assertSystemMessage("");
}

static void test_messages_failsafe_shows_link_lost(void)
{
    showSystemMessages();
    s_failsafeActive = true;
    s_failsafeReceiving = false;

    osdRender();

    assertSystemMessage("!RC RX LINK LOST!");
}

static void test_messages_rearm_shows_turn_arm_switch_off(void)
{
    showSystemMessages();
    s_failsafeLatch = true;

    osdRender();

    assertSystemMessage("DISABLED BY FAILSAFE");
}

static void test_messages_boxfailsafe_shows_failsafe_enabled(void)
{
    showSystemMessages();
    s_boxMask = 1u << BOXFAILSAFE;

    osdRender();

    /* The project-only BOXFAILSAFE system message is removed. */
    assertSystemMessage("");
}

static void test_messages_emergency_landing(void)
{
    showSystemMessages();
    s_emergencyLanding = true;

    osdRender();

    assertSystemMessage("EMERGENCY LANDING");
}

static void test_messages_autoland_shows_landing(void)
{
    showSystemMessages();
    s_autolandStage = FW_AUTOLAND_STAGE_APPROACH;

    osdRender();

    assertSystemMessage("LANDING");
}

static void test_messages_rth_shows_en_route_home(void)
{
    showSystemMessages();
    s_navMode = NAV_RTH;

    osdRender();

    assertSystemMessage("EN ROUTE TO HOME");
}

static void test_messages_mission_loaded_when_disarmed(void)
{
    showSystemMessages();
    s_waypointsValid = true;

    osdRender();

    assertSystemMessage("* MISSION LOADED *");
}

static void test_messages_mission_loaded_hidden_when_armed(void)
{
    showSystemMessages();
    s_waypointsValid = true;
    s_armed = true;

    osdRender();

    assertSystemMessage("");
}

static void test_messages_autotune_shows_active_switch(void)
{
    showSystemMessages();
    s_boxMask = 1u << BOXAUTOTUNE;
    stateFlags = AIRPLANE;
    s_armed = true;

    osdRender();

    assertSystemMessage("(AUTOTUNE)");
}

static void test_messages_autotune_requires_airplane(void)
{
    showSystemMessages();
    s_boxMask = 1u << BOXAUTOTUNE;
    stateFlags = MULTIROTOR;
    s_armed = true;

    osdRender();

    assertSystemMessage("");
}

static void test_messages_autotune_preserves_precedence(void)
{
    showSystemMessages();
    stateFlags = AIRPLANE;
    s_armed = true;

    s_boxMask = (1u << BOXAUTOTUNE);
    s_emergencyLanding = true;
    osdRender();
    assertSystemMessage("EMERGENCY LANDING");

    s_emergencyLanding = false;
    s_autolandStage = FW_AUTOLAND_STAGE_APPROACH;
    osdRender();
    assertSystemMessage("LANDING");

    s_autolandStage = FW_AUTOLAND_STAGE_NONE;
    s_failsafeActive = true;
    s_failsafeReceiving = false;
    osdRender();
    assertSystemMessage("!RC RX LINK LOST!");

    s_failsafeActive = false;
    s_failsafeReceiving = true;
    s_failsafeLatch = true;
    osdRender();
    assertSystemMessage("DISABLED BY FAILSAFE");

    s_failsafeLatch = false;
    s_armed = false;
    s_boxMask = (1u << BOXFAILSAFE);
    osdRender();
    assertSystemMessage("");

    s_boxMask = (1u << BOXAUTOTUNE);
    s_armed = true;
    s_navMode = NAV_RTH;
    osdRender();
    assertSystemMessage("EN ROUTE TO HOME");

    s_navMode = NAV_MANUAL;
    s_armed = false;
    s_waypointsValid = true;
    osdRender();
    assertSystemMessage("* MISSION LOADED *");

    s_waypointsValid = false;
    s_armed = true;
    osdRender();
    assertSystemMessage("(AUTOTUNE)");
}

static void assertRowText(uint8_t x, uint8_t y, const char *expected)
{
    for (size_t i = 0; expected[i] != '\0'; ++i) {
        TEST_ASSERT_EQUAL_HEX16((uint16_t)(uint8_t)expected[i],
                                osdCharAt((uint8_t)(x + i), y));
    }
}

static void assertOsdAt(uint8_t x, uint8_t y, const char *text)
{
    for (size_t i = 0; i < strlen(text); i++) {
        TEST_ASSERT_EQUAL_HEX16((uint16_t)(uint8_t)text[i],
                                osdCharAt((uint8_t)(x + i), y));
    }
}

static void test_flight_mode_failsafe_uses_failsafe_mode(void)
{
    osdLayoutsReset();
    osdLayouts()->item_pos[0][OSD_FLYMODE] = OSD_POS(0, 5) | OSD_VISIBLE_FLAG;
    osdSetLayout(0);
    flightModeFlags = FAILSAFE_MODE;

    osdRender();

    assertOsdAt(0, 5, "!FS!");
    flightModeFlags = 0u;
}

static void test_system_message_failsafe_phases(void)
{
    showSystemMessages();
    s_failsafeActive = true;
    s_failsafeReceiving = false;

    s_failsafePhase = FAILSAFE_RETURN_TO_HOME;
    osdRender();
    assertSystemMessage("(RTH)");

    s_failsafePhase = FAILSAFE_LANDING;
    osdRender();
    assertSystemMessage("(EMERGENCY LANDING)");

    s_failsafePhase = FAILSAFE_RX_LOSS_IDLE;
    s_failsafeReceiving = true;
    osdRender();
    assertSystemMessage("!MOVE STICKS TO EXIT FS!");

    s_failsafePhase = FAILSAFE_RX_LOSS_MONITORING;
    s_failsafeReceiving = false;
    osdRender();
    assertSystemMessage("!RC RX LINK LOST!");

    s_failsafeReceiving = true;
    s_boxMask = 1u << BOXARM;
    osdRender();
    assertSystemMessage("TURN ARM SWITCH OFF");

    s_boxMask = 0u;
    s_failsafePhase = FAILSAFE_IDLE;
    s_failsafeActive = false;
}

static void test_heading_numeric_uses_centidegrees(void)
{
    osdLayouts()->item_pos[0][OSD_HEADING] = OSD_POS(0, 2) | OSD_VISIBLE_FLAG;
    s_attValid = true;
    s_yawCdeg = 9000;

    osdRender();

    assertRowText(0, 2, "HDG  90");
}

static void test_heading_numeric_invalid_draws_dashes(void)
{
    osdLayouts()->item_pos[0][OSD_HEADING] = OSD_POS(0, 2) | OSD_VISIBLE_FLAG;
    s_attValid = false;
    s_yawCdeg = 9000;

    osdRender();

    assertRowText(0, 2, "HDG ---");
}

static void test_heading_graph_starts_west_and_centers_north_at_zero(void)
{
    osdLayouts()->item_pos[0][OSD_HEADING_GRAPH] =
        OSD_POS(0, 3) | OSD_VISIBLE_FLAG;
    s_attValid = true;
    s_yawCdeg = 0;

    osdRender();

    TEST_ASSERT_EQUAL_HEX16(SYM_HEADING_W, osdCharAt(0, 3));
    TEST_ASSERT_EQUAL_HEX16(SYM_HEADING_LINE, osdCharAt(1, 3));
    TEST_ASSERT_EQUAL_HEX16(SYM_HEADING_DIVIDED_LINE, osdCharAt(2, 3));
    TEST_ASSERT_EQUAL_HEX16(SYM_HEADING_LINE, osdCharAt(3, 3));
    TEST_ASSERT_EQUAL_HEX16(SYM_HEADING_N, osdCharAt(4, 3));
    TEST_ASSERT_EQUAL_HEX16(SYM_HEADING_LINE, osdCharAt(5, 3));
    TEST_ASSERT_EQUAL_HEX16(SYM_HEADING_DIVIDED_LINE, osdCharAt(6, 3));
    TEST_ASSERT_EQUAL_HEX16(SYM_HEADING_LINE, osdCharAt(7, 3));
    TEST_ASSERT_EQUAL_HEX16(SYM_HEADING_E, osdCharAt(8, 3));
}

static void test_heading_graph_centers_east_at_ninety_degrees(void)
{
    osdLayouts()->item_pos[0][OSD_HEADING_GRAPH] =
        OSD_POS(0, 3) | OSD_VISIBLE_FLAG;
    s_attValid = true;
    s_yawCdeg = 9000;

    osdRender();

    TEST_ASSERT_EQUAL_HEX16(SYM_HEADING_N, osdCharAt(0, 3));
    TEST_ASSERT_EQUAL_HEX16(SYM_HEADING_E, osdCharAt(4, 3));
}

static void test_heading_graph_invalid_draws_alternating_lines(void)
{
    osdLayouts()->item_pos[0][OSD_HEADING_GRAPH] =
        OSD_POS(0, 3) | OSD_VISIBLE_FLAG;
    s_attValid = false;

    osdRender();

    for (uint8_t i = 0; i < OSD_HEADING_GRAPH_WIDTH; ++i) {
        uint16_t want = (i & 1u) != 0u ? SYM_HEADING_DIVIDED_LINE
                                       : SYM_HEADING_LINE;
        TEST_ASSERT_EQUAL_HEX16(want, osdCharAt(i, 3));
    }
}

static void test_attitude_roll_uses_centidegrees(void)
{
    osdLayouts()->item_pos[0][OSD_ATTITUDE_ROLL] =
        OSD_POS(0, 5) | OSD_VISIBLE_FLAG;
    s_rollCdeg = 60;

    osdRender();
    assertRowText(0, 5, "ROLL  0.6");

    s_rollCdeg = -60;
    osdRender();
    assertRowText(0, 5, "ROLL -0.6");
}

static void test_attitude_pitch_uses_centidegrees(void)
{
    osdLayouts()->item_pos[0][OSD_ATTITUDE_PITCH] =
        OSD_POS(0, 6) | OSD_VISIBLE_FLAG;
    s_pitchCdeg = 60;

    osdRender();

    assertRowText(0, 6, "PITCH  0.6");
}

static void showGpsItem(osdItem_e item, uint8_t x, uint8_t y)
{
    osdLayouts()->item_pos[0][item] = OSD_POS(x, y) | OSD_VISIBLE_FLAG;
    osdSetLayout(0);
}

static void assertRowBytes(uint8_t x, uint8_t y, const uint8_t *bytes,
                           size_t count)
{
    for (size_t i = 0; i < count; ++i) {
        TEST_ASSERT_EQUAL_HEX16((uint16_t)(uint8_t)bytes[i],
                                osdCharAt((uint8_t)(x + i), y));
    }
}

static void test_gps_sats_zero_no_alert(void)
{
    s_gnssFix.satellites = 0;
    s_gnssFix.valid = false;
    s_gnssHwStatus = 0;
    showGpsItem(OSD_GPS_SATS, 0, 2);

    osdRender();

    TEST_ASSERT_EQUAL_HEX16(SYM_SAT_L, osdCharAt(0, 2));
    TEST_ASSERT_EQUAL_HEX16(SYM_SAT_R, osdCharAt(1, 2));
    TEST_ASSERT_EQUAL_HEX16(' ', osdCharAt(2, 2));
    TEST_ASSERT_EQUAL_HEX16('0', osdCharAt(3, 2));
    TEST_ASSERT_EQUAL_HEX16(SYM_BLANK, osdCharAt(4, 2));
}

static void test_gps_sats_seven_rendered(void)
{
    s_gnssFix.satellites = 7;
    s_gnssFix.valid = true;
    s_gnssHwStatus = 0;
    showGpsItem(OSD_GPS_SATS, 0, 2);

    osdRender();

    TEST_ASSERT_EQUAL_HEX16(SYM_SAT_L, osdCharAt(0, 2));
    TEST_ASSERT_EQUAL_HEX16(SYM_SAT_R, osdCharAt(1, 2));
    TEST_ASSERT_EQUAL_HEX16(' ', osdCharAt(2, 2));
    TEST_ASSERT_EQUAL_HEX16('7', osdCharAt(3, 2));
}

static void test_gps_sats_hw_unavailable_no_fix_shows_alert(void)
{
    s_gnssFix.satellites = 7;
    s_gnssFix.valid = false;
    s_gnssHwStatus = 2;
    showGpsItem(OSD_GPS_SATS, 0, 2);

    osdRender();

    TEST_ASSERT_EQUAL_HEX16(SYM_SAT_L, osdCharAt(0, 2));
    TEST_ASSERT_EQUAL_HEX16(SYM_SAT_R, osdCharAt(1, 2));
    TEST_ASSERT_EQUAL_HEX16(SYM_ALERT, osdCharAt(2, 2));
    TEST_ASSERT_EQUAL_HEX16(SYM_BLANK, osdCharAt(3, 2));
}

static void test_gps_speed_metric_kmh(void)
{
    s_gnssFix.speedCms = 1000;
    showGpsItem(OSD_GPS_SPEED, 0, 3);

    osdRender();

    TEST_ASSERT_EQUAL_HEX16(' ', osdCharAt(0, 3));
    TEST_ASSERT_EQUAL_HEX16('3', osdCharAt(1, 3));
    TEST_ASSERT_EQUAL_HEX16('6', osdCharAt(2, 3));
    TEST_ASSERT_EQUAL_HEX16(SYM_KMH, osdCharAt(3, 3));
    TEST_ASSERT_EQUAL_HEX16(SYM_BLANK, osdCharAt(4, 3));
}

static void test_gps_lat_coordinate_bytes(void)
{
    static const uint8_t expected[] = {
        SYM_LAT, 0x34, 0xA9, SYM_ZERO_HALF_LEADING_DOT,
        '0', '0', '0', '0', '0', '0',
    };

    s_gnssFix.latE7 = 480000000;
    showGpsItem(OSD_GPS_LAT, 0, 4);

    osdRender();

    assertRowBytes(0, 4, expected, sizeof(expected));
    TEST_ASSERT_EQUAL_HEX16(SYM_BLANK, osdCharAt(10, 4));
}

static void test_gps_lon_coordinate_bytes(void)
{
    static const uint8_t expected[] = {
        SYM_LON, 0x31, 0xA2, SYM_ZERO_HALF_LEADING_DOT,
        '0', '0', '0', '0', '0', '0',
    };

    s_gnssFix.lonE7 = 110000000;
    showGpsItem(OSD_GPS_LON, 0, 5);

    osdRender();

    assertRowBytes(0, 5, expected, sizeof(expected));
    TEST_ASSERT_EQUAL_HEX16(SYM_BLANK, osdCharAt(10, 5));
}

static void test_gps_hdop_centi_bytes(void)
{
    static const uint8_t expected[] = {SYM_HDP_L, SYM_HDP_R, 0xA2, 0xB3};

    s_gnssFix.hdop = 123;
    showGpsItem(OSD_GPS_HDOP, 0, 6);

    osdRender();

    assertRowBytes(0, 6, expected, sizeof(expected));
    TEST_ASSERT_EQUAL_HEX16(SYM_BLANK, osdCharAt(4, 6));
}

static void showGeozoneMessage(geozoneMessageState_e state)
{
    showSystemMessages();
    s_geozoneActive = true;
    geozone.messageState = state;
}

static void test_osd_item_count_and_layout_blob_are_pinned(void)
{
    TEST_ASSERT_EQUAL_INT(167, OSD_ITEM_COUNT);
    TEST_ASSERT_EQUAL_UINT32(1336u, (uint32_t)sizeof(osdLayoutsConfig_t));
    TEST_ASSERT_EQUAL_INT(OSD_NAV_FW_ALT_CONTROL_RESPONSE,
                          OSD_ITEM_COUNT - 1);
}

static void test_geozone_messages_match_states(void)
{
    showGeozoneMessage(GEOZONE_MESSAGE_STATE_NFZ);
    osdRender();
    assertSystemMessage("NO FLY ZONE");

    showGeozoneMessage(GEOZONE_MESSAGE_STATE_OUTSIDE_FZ);
    osdRender();
    assertSystemMessage("OUTSIDE FZ");

    showGeozoneMessage(GEOZONE_MESSAGE_STATE_AVOIDING_FB);
    osdRender();
    assertSystemMessage("AVOIDING FENCE BREACH");

    showGeozoneMessage(GEOZONE_MESSAGE_STATE_RETURN_TO_ZONE);
    osdRender();
    assertSystemMessage("RETURN TO FZ");

    showGeozoneMessage(GEOZONE_MESSAGE_STATE_AVOIDING_ALTITUDE_BREACH);
    osdRender();
    assertSystemMessage("REACHED ZONE ALTITUDE LIMIT");

    showGeozoneMessage(GEOZONE_MESSAGE_STATE_FLYOUT_NFZ);
    osdRender();
    assertSystemMessage("FLY OUT NFZ");

    showGeozoneMessage(GEOZONE_MESSAGE_STATE_POS_HOLD);
    osdRender();
    assertSystemMessage("AVOIDING FENCE BREACH");
}

static void test_geozone_messages_include_distance_and_altitude(void)
{
    char expected[32];

    showGeozoneMessage(GEOZONE_MESSAGE_STATE_LEAVING_FZ);
    geozone.distanceToZoneBorder3d = 12345u;
    snprintf(expected, sizeof(expected), "LEAVING FZ IN 123%c",
             (char)SYM_DIST_M);
    osdRender();
    assertSystemMessage(expected);

    showGeozoneMessage(GEOZONE_MESSAGE_STATE_ENTERING_NFZ);
    geozone.distanceToZoneBorder3d = 5000u;
    geozone.zoneInfo = 3000;
    snprintf(expected, sizeof(expected), "ENTERING NFZ IN  50%c   30%c",
             (char)SYM_DIST_M, (char)SYM_ALT_M);
    osdRender();
    assertSystemMessage(expected);
}

static void test_geozone_arming_block_shows_nfz(void)
{
    showSystemMessages();
    s_geozoneBlocksArming = true;

    osdRender();

    assertSystemMessage("NO FLY ZONE");
}

static void test_geozone_fence_elements_render(void)
{
    char expected[16];

    s_geozoneActive = true;
    s_geozoneHealthy = true;

    showGpsItem(OSD_COURSE_TO_FENCE, 0, 8);
    showGpsItem(OSD_H_DIST_TO_FENCE, 0, 9);
    showGpsItem(OSD_V_DIST_TO_FENCE, 0, 10);
    geozone.directionToNearestZone = 9000;
    geozone.distanceHorToNearestZone = 12345;
    geozone.distanceVertToNearestZone = -5000;

    osdRender();

    TEST_ASSERT_EQUAL_HEX16((uint16_t)(SYM_ARROW_UP + 4u),
                            osdCharAt(0, 8));
    snprintf(expected, sizeof(expected), "FD 123%c", (char)SYM_DIST_M);
    assertRowText(0, 9, expected);
    snprintf(expected, sizeof(expected), "FD  50%c", (char)SYM_ALT_M);
    assertRowText(0, 10, expected);
    TEST_ASSERT_EQUAL_HEX16((uint16_t)(SYM_DECORATION + 4u),
                            osdCharAt(8, 10));

    s_geozoneActive = false;
    osdRender();
    TEST_ASSERT_EQUAL_HEX16((uint16_t)'-', osdCharAt(0, 8));
    assertRowText(0, 9, "FD ---");
    assertRowText(0, 10, "FD ---");
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_horizontal_renders_inav_symbols_and_kmh);
    RUN_TEST(test_horizontal_direction_follows_yaw);
    RUN_TEST(test_vertical_up_and_down_symbols);
    RUN_TEST(test_invalid_estimate_leaves_the_element_blank);
    RUN_TEST(test_factory_layout_messages_and_copies);
    RUN_TEST(test_messages_blank_when_idle);
    RUN_TEST(test_messages_failsafe_shows_link_lost);
    RUN_TEST(test_messages_rearm_shows_turn_arm_switch_off);
    RUN_TEST(test_messages_boxfailsafe_shows_failsafe_enabled);
    RUN_TEST(test_messages_emergency_landing);
    RUN_TEST(test_messages_autoland_shows_landing);
    RUN_TEST(test_messages_rth_shows_en_route_home);
    RUN_TEST(test_messages_mission_loaded_when_disarmed);
    RUN_TEST(test_messages_mission_loaded_hidden_when_armed);
    RUN_TEST(test_messages_autotune_shows_active_switch);
    RUN_TEST(test_messages_autotune_requires_airplane);
    RUN_TEST(test_messages_autotune_preserves_precedence);
    RUN_TEST(test_flight_mode_failsafe_uses_failsafe_mode);
    RUN_TEST(test_system_message_failsafe_phases);
    RUN_TEST(test_heading_numeric_uses_centidegrees);
    RUN_TEST(test_heading_numeric_invalid_draws_dashes);
    RUN_TEST(test_heading_graph_starts_west_and_centers_north_at_zero);
    RUN_TEST(test_heading_graph_centers_east_at_ninety_degrees);
    RUN_TEST(test_heading_graph_invalid_draws_alternating_lines);
    RUN_TEST(test_attitude_roll_uses_centidegrees);
    RUN_TEST(test_attitude_pitch_uses_centidegrees);
    RUN_TEST(test_gps_sats_zero_no_alert);
    RUN_TEST(test_gps_sats_seven_rendered);
    RUN_TEST(test_gps_sats_hw_unavailable_no_fix_shows_alert);
    RUN_TEST(test_gps_speed_metric_kmh);
    RUN_TEST(test_gps_lat_coordinate_bytes);
    RUN_TEST(test_gps_lon_coordinate_bytes);
    RUN_TEST(test_gps_hdop_centi_bytes);
    RUN_TEST(test_osd_item_count_and_layout_blob_are_pinned);
    RUN_TEST(test_geozone_messages_match_states);
    RUN_TEST(test_geozone_messages_include_distance_and_altitude);
    RUN_TEST(test_geozone_arming_block_shows_nfz);
    RUN_TEST(test_geozone_fence_elements_render);
    return UNITY_END();
}
