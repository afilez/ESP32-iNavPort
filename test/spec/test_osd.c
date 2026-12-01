/*
 * P11 - OSD wind element tests.
 *
 * The estimator getters are stubbed so the test pins the renderer format:
 * iNav's wind symbols, the decoration index and the centi-km/h 3-character
 * number.  An invalid estimate must leave the element blank.
 */
#include "unity.h"

#include "config/feature_map.h"
#include "config/pg.h"
#include "fc/controlrate_profile.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "math/fixed.h"
#include "nav/alt_estimator.h"
#include "nav/gnss_solution.h"
#include "nav/nav.h"
#include "nav/nmea.h"
#include "nav/position.h"
#include "nav/waypoint.h"
#include "osd/osd.h"
#include "sensors/mpu6050.h"
#include "rc/failsafe.h"
#include "rc/rc_output.h"
#include "rx/rx.h"
#include "sensors/battery.h"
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
static float s_diffPressure;
static altEstimate_t s_altEstimate;
static bool s_baroValid;
static baroSample_t s_baroSample;
static bool s_imuValid;
static imuSample_t s_imuSample;
static position_t s_position;
static int32_t s_climbCms;
static bool s_climbValid;
static imuSample_t s_preparedImu;
static bool s_preparedValid;
static uint16_t s_wpActive;
static int32_t s_crossTrackCm;
static uint16_t s_avgCellVoltage;
static uint32_t s_remainingCapacity;
static batteryProfile_t s_batteryProfile;
static controlRateConfig_t s_rateProfile;
static int32_t s_levelTrimDeciDeg;
static uint32_t s_homeDistanceSq;

systemConfig_t systemConfig;
boardAlignment_t boardAlignment;

uint16_t getBatteryAverageCellVoltage(void)
{
    return s_avgCellVoltage;
}

uint32_t getBatteryRemainingCapacity(void)
{
    return s_remainingCapacity;
}

const batteryProfile_t *currentBatteryProfile(void)
{
    return &s_batteryProfile;
}

const controlRateConfig_t *controlRateProfileActive(void)
{
    return &s_rateProfile;
}

int32_t levelTrimGetDecidegrees(void)
{
    return s_levelTrimDeciDeg;
}

bool navGetDistanceToHomeSq(uint32_t *distanceSqCm2)
{
    if (distanceSqCm2 != NULL) {
        *distanceSqCm2 = s_homeDistanceSq;
    }
    return true;
}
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
static bool s_throttleNotLow;
static bool s_navBlocksArming;
static uint32_t s_navBlockerMask;
static bool s_gnssHaveFix;
static gnssFix_t s_gnssFix;
static uint8_t s_gnssHwStatus;

static uint16_t s_batteryVoltage;
static int16_t s_amperage;
static int32_t s_mahDrawn;

static bool s_positionHealthy;

bool navigationPositionEstimateIsHealthy(void)
{
    return s_positionHealthy;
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
    if (!s_baroValid) {
        return false;
    }
    *out = s_baroSample;
    return true;
}

bool sensorBusGetImu(imuSample_t *out)
{
    if (!s_imuValid) {
        return false;
    }
    *out = s_imuSample;
    return true;
}

const position_t *positionGet(void)
{
    return &s_position;
}

q16_t altEstimatorClimbCms(void)
{
    return (q16_t)(s_climbCms << 16);
}

bool altEstimatorClimbValid(void)
{
    return s_climbValid;
}

bool attitudeGetPreparedImu(imuSample_t *out)
{
    if (!s_preparedValid) {
        return false;
    }
    *out = s_preparedImu;
    return true;
}

float mspSensorGetDiffPressure(void)
{
    return s_diffPressure;
}

const altEstimate_t *altEstimatorGet(void)
{
    return &s_altEstimate;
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

/*
 * The arm decision owner is not linked here; this double reproduces the same
 * flag word from the test state, using the iNav bit positions
 * (fc/runtime_config.h:21-40).
 */
uint32_t rcOutputArmingDisableFlags(void)
{
    uint32_t flags = 0;

    if ((s_boxMask & (1u << BOXFAILSAFE)) != 0u) {
        flags |= ARMING_DISABLED_BOXFAILSAFE;
    }
    if (!s_failsafeReceiving) {
        flags |= ARMING_DISABLED_RC_LINK;
    }
    if (s_throttleNotLow) {
        flags |= ARMING_DISABLED_THROTTLE;
    }
    if (s_navBlocksArming) {
        flags |= ARMING_DISABLED_NAVIGATION_UNSAFE;
    }
    if (s_failsafeLatch) {
        flags |= ARMING_DISABLED_FAILSAFE_SYSTEM;
    }
    return flags;
}

uint32_t navArmingBlockerMask(void)
{
    return s_navBlockerMask;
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

uint16_t waypointActiveIndex(void)
{
    return s_wpActive;
}

bool waypointGet(uint16_t wpNumber, waypoint_t *out)
{
    (void)wpNumber;
    if (out == NULL) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    return true;
}

int32_t waypointCrossTrackCm(const position_t *pos, const waypoint_t *from,
                             const waypoint_t *to)
{
    (void)pos;
    (void)from;
    (void)to;
    return s_crossTrackCm;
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

bool mspSensorIsValid(void)
{
    return true;
}

uint16_t getBatteryVoltage(void)
{
    return s_batteryVoltage;
}

int16_t getAmperage(void)
{
    return s_amperage;
}

int32_t getMAhDrawn(void)
{
    return s_mahDrawn;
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
    s_diffPressure = 0.0f;
    memset(&s_altEstimate, 0, sizeof(s_altEstimate));
    s_baroValid = false;
    memset(&s_baroSample, 0, sizeof(s_baroSample));
    s_imuValid = false;
    memset(&s_imuSample, 0, sizeof(s_imuSample));
    memset(&s_position, 0, sizeof(s_position));
    s_climbCms = 0;
    s_climbValid = false;
    memset(&s_preparedImu, 0, sizeof(s_preparedImu));
    s_preparedValid = false;
    s_wpActive = 0;
    s_crossTrackCm = 0;
    s_avgCellVoltage = 0;
    s_remainingCapacity = 0;
    memset(&s_batteryProfile, 0, sizeof(s_batteryProfile));
    memset(&s_rateProfile, 0, sizeof(s_rateProfile));
    s_levelTrimDeciDeg = 0;
    s_homeDistanceSq = 0;
    memset(&systemConfig, 0, sizeof(systemConfig));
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
    s_throttleNotLow = false;
    s_navBlocksArming = false;
    s_navBlockerMask = 0u;
    s_gnssHaveFix = true;
    memset(&s_gnssFix, 0, sizeof(s_gnssFix));
    s_gnssHwStatus = 0;
    s_batteryVoltage = 0;
    s_amperage = 0;
    s_mahDrawn = 0;
    s_positionHealthy = false;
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

    /* iNav io/osd.c:866 maps ARMING_DISABLED_BOXFAILSAFE to this string. */
    assertSystemMessage("FAILSAFE MODE ENABLED");
}

static void test_messages_throttle_shows_not_low(void)
{
    showSystemMessages();
    s_throttleNotLow = true;

    osdRender();

    /* iNav io/osd.c:870 maps ARMING_DISABLED_THROTTLE to this string. */
    assertSystemMessage("THROTTLE IS NOT LOW");
}

static void test_messages_navigation_unsafe_maps_each_blocker(void)
{
    showSystemMessages();
    s_navBlocksArming = true;

    s_navBlockerMask = NAV_ARMING_BLOCKER_MISSING_GPS_FIX;
    osdRender();
    /* iNav io/osd.c:805-806. */
    assertSystemMessage("WAITING FOR GPS FIX");

    s_navBlockerMask = NAV_ARMING_BLOCKER_NAV_IS_ALREADY_ACTIVE;
    osdRender();
    /* iNav io/osd.c:807-808. */
    assertSystemMessage("DISABLE NAVIGATION FIRST");

    s_navBlockerMask = NAV_ARMING_BLOCKER_FIRST_WAYPOINT_TOO_FAR;
    osdRender();
    /* iNav io/osd.c:809-811, distance suffix omitted. */
    assertSystemMessage("FIRST WP TOO FAR");
}

static void test_messages_arming_reasons_follow_inav_priority(void)
{
    showSystemMessages();

    s_failsafeReceiving = false;
    s_boxMask = 1u << BOXFAILSAFE;
    s_throttleNotLow = true;
    osdRender();
    /* io/osd.c:773-897: BOXFAILSAFE is the first reported reason. */
    assertSystemMessage("FAILSAFE MODE ENABLED");

    s_boxMask = 0u;
    osdRender();
    /* RC_LINK outranks THROTTLE. */
    assertSystemMessage("NO RC LINK");

    s_failsafeReceiving = true;
    osdRender();
    assertSystemMessage("THROTTLE IS NOT LOW");
}

static void test_messages_arming_reasons_hidden_when_armed(void)
{
    showSystemMessages();
    s_armed = true;
    s_throttleNotLow = true;
    s_boxMask = 1u << BOXFAILSAFE;

    osdRender();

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
    /* iNav io/osd.c:6165 shows arming reasons only while disarmed. */
    s_armed = false;
    osdRender();
    assertSystemMessage("DISABLED BY FAILSAFE");

    s_failsafeLatch = false;
    s_armed = false;
    s_boxMask = (1u << BOXFAILSAFE);
    osdRender();
    assertSystemMessage("FAILSAFE MODE ENABLED");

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

    TEST_ASSERT_EQUAL_HEX16(SYM_HEADING, osdCharAt(0, 2));
    TEST_ASSERT_EQUAL_HEX16(' ', osdCharAt(1, 2));
    TEST_ASSERT_EQUAL_HEX16('9', osdCharAt(2, 2));
    TEST_ASSERT_EQUAL_HEX16('0', osdCharAt(3, 2));
    TEST_ASSERT_EQUAL_HEX16(SYM_DEGREES, osdCharAt(4, 2));
}

static void test_heading_numeric_invalid_draws_dashes(void)
{
    osdLayouts()->item_pos[0][OSD_HEADING] = OSD_POS(0, 2) | OSD_VISIBLE_FLAG;
    s_attValid = false;
    s_yawCdeg = 9000;

    osdRender();

    TEST_ASSERT_EQUAL_HEX16(SYM_HEADING, osdCharAt(0, 2));
    TEST_ASSERT_EQUAL_HEX16('-', osdCharAt(1, 2));
    TEST_ASSERT_EQUAL_HEX16('-', osdCharAt(2, 2));
    TEST_ASSERT_EQUAL_HEX16('-', osdCharAt(3, 2));
    TEST_ASSERT_EQUAL_HEX16(SYM_DEGREES, osdCharAt(4, 2));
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
    TEST_ASSERT_EQUAL_HEX16((uint16_t)(SYM_ROLL_LEVEL + 1), osdCharAt(0, 5));
    TEST_ASSERT_EQUAL_HEX16(SYM_BLANK, osdCharAt(1, 5));
    TEST_ASSERT_EQUAL_HEX16(SYM_ZERO_HALF_TRAILING_DOT, osdCharAt(2, 5));
    TEST_ASSERT_EQUAL_HEX16(
        (uint16_t)(('6' - '0') + SYM_ZERO_HALF_LEADING_DOT), osdCharAt(3, 5));

    s_rollCdeg = -60;
    osdRender();
    TEST_ASSERT_EQUAL_HEX16((uint16_t)(SYM_ROLL_LEVEL - 1), osdCharAt(0, 5));
}

static void test_attitude_pitch_uses_centidegrees(void)
{
    osdLayouts()->item_pos[0][OSD_ATTITUDE_PITCH] =
        OSD_POS(0, 6) | OSD_VISIBLE_FLAG;
    s_pitchCdeg = 60;

    osdRender();

    TEST_ASSERT_EQUAL_HEX16(SYM_PITCH_DOWN, osdCharAt(0, 6));
    TEST_ASSERT_EQUAL_HEX16(SYM_BLANK, osdCharAt(1, 6));
    TEST_ASSERT_EQUAL_HEX16(SYM_ZERO_HALF_TRAILING_DOT, osdCharAt(2, 6));
    TEST_ASSERT_EQUAL_HEX16(
        (uint16_t)(('6' - '0') + SYM_ZERO_HALF_LEADING_DOT), osdCharAt(3, 6));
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

static void test_osd_item_count_and_layout_blob_are_pinned(void)
{
    TEST_ASSERT_EQUAL_INT(167, OSD_ITEM_COUNT);
    TEST_ASSERT_EQUAL_UINT32(1336u, (uint32_t)sizeof(osdLayoutsConfig_t));
    TEST_ASSERT_EQUAL_INT(OSD_NAV_FW_ALT_CONTROL_RESPONSE,
                          OSD_ITEM_COUNT - 1);
}

static void test_fence_elements_render_placeholders(void)
{
    showGpsItem(OSD_COURSE_TO_FENCE, 0, 8);
    showGpsItem(OSD_H_DIST_TO_FENCE, 0, 9);
    showGpsItem(OSD_V_DIST_TO_FENCE, 0, 10);

    osdRender();

    TEST_ASSERT_EQUAL_HEX16((uint16_t)'-', osdCharAt(0, 8));
    assertRowText(0, 9, "FD ---");
    assertRowText(0, 10, "FD ---");
}

static void test_battery_elements_use_live_values(void)
{
    showGpsItem(OSD_MAIN_BATT_VOLTAGE, 0, 2);
    showGpsItem(OSD_CURRENT_DRAW, 0, 3);
    showGpsItem(OSD_MAH_DRAWN, 0, 4);

    s_batteryVoltage = 1680;
    s_amperage = 1234;
    s_mahDrawn = 5678;

    osdRender();

    TEST_ASSERT_EQUAL_HEX16('1', osdCharAt(0, 2));
    TEST_ASSERT_EQUAL_HEX16(
        (uint16_t)(('6' - '0') + SYM_ZERO_HALF_TRAILING_DOT), osdCharAt(1, 2));
    TEST_ASSERT_EQUAL_HEX16(
        (uint16_t)(('8' - '0') + SYM_ZERO_HALF_LEADING_DOT), osdCharAt(2, 2));
    TEST_ASSERT_EQUAL_HEX16(SYM_VOLT, osdCharAt(3, 2));

    TEST_ASSERT_EQUAL_HEX16('1', osdCharAt(0, 3));
    TEST_ASSERT_EQUAL_HEX16(
        (uint16_t)(('2' - '0') + SYM_ZERO_HALF_TRAILING_DOT), osdCharAt(1, 3));
    TEST_ASSERT_EQUAL_HEX16(
        (uint16_t)(('3' - '0') + SYM_ZERO_HALF_LEADING_DOT), osdCharAt(2, 3));
    TEST_ASSERT_EQUAL_HEX16(SYM_AMP, osdCharAt(3, 3));

    TEST_ASSERT_EQUAL_HEX16('5', osdCharAt(0, 4));
    TEST_ASSERT_EQUAL_HEX16('6', osdCharAt(1, 4));
    TEST_ASSERT_EQUAL_HEX16('7', osdCharAt(2, 4));
    TEST_ASSERT_EQUAL_HEX16('8', osdCharAt(3, 4));
    TEST_ASSERT_EQUAL_HEX16(SYM_MAH, osdCharAt(4, 4));
}

static void test_rssi_uses_symbol_and_two_digits(void)
{
    s_rxState.linkQuality = 75;
    showGpsItem(OSD_RSSI_VALUE, 0, 2);

    osdRender();

    TEST_ASSERT_EQUAL_HEX16(SYM_RSSI, osdCharAt(0, 2));
    TEST_ASSERT_EQUAL_HEX16('7', osdCharAt(1, 2));
    TEST_ASSERT_EQUAL_HEX16('5', osdCharAt(2, 2));
}

static void test_throttle_disarmed_shows_darm(void)
{
    s_armed = false;
    showGpsItem(OSD_THROTTLE_POS, 0, 3);

    osdRender();

    TEST_ASSERT_EQUAL_HEX16(SYM_THR, osdCharAt(0, 3));
    TEST_ASSERT_EQUAL_HEX16('D', osdCharAt(1, 3));
    TEST_ASSERT_EQUAL_HEX16('A', osdCharAt(2, 3));
    TEST_ASSERT_EQUAL_HEX16('R', osdCharAt(3, 3));
    TEST_ASSERT_EQUAL_HEX16('M', osdCharAt(4, 3));
}

static void test_throttle_armed_shows_percent(void)
{
    s_armed = true;
    showGpsItem(OSD_THROTTLE_POS, 0, 3);

    osdRender();

    TEST_ASSERT_EQUAL_HEX16(SYM_THR, osdCharAt(0, 3));
    TEST_ASSERT_EQUAL_HEX16(SYM_BLANK, osdCharAt(1, 3));
    TEST_ASSERT_EQUAL_HEX16(' ', osdCharAt(2, 3));
    TEST_ASSERT_EQUAL_HEX16('5', osdCharAt(3, 3));
    TEST_ASSERT_EQUAL_HEX16('0', osdCharAt(4, 3));
}

static void test_airspeed_uses_symbol_and_kmh(void)
{
    s_diffPressure = 245.0f;
    showGpsItem(OSD_AIR_SPEED, 0, 4);

    osdRender();

    TEST_ASSERT_EQUAL_HEX16(SYM_AIR, osdCharAt(0, 4));
    TEST_ASSERT_EQUAL_HEX16(' ', osdCharAt(1, 4));
    TEST_ASSERT_EQUAL_HEX16('7', osdCharAt(2, 4));
    TEST_ASSERT_EQUAL_HEX16('2', osdCharAt(3, 4));
    TEST_ASSERT_EQUAL_HEX16(SYM_KMH, osdCharAt(4, 4));
}

static void test_gps_speed_imperial_mph(void)
{
    osdConfig.units = OSD_UNIT_IMPERIAL;
    s_gnssHaveFix = true;
    s_gnssFix.speedCms = 1000;
    showGpsItem(OSD_GPS_SPEED, 0, 5);

    osdRender();

    TEST_ASSERT_EQUAL_HEX16(' ', osdCharAt(0, 5));
    TEST_ASSERT_EQUAL_HEX16('2', osdCharAt(1, 5));
    TEST_ASSERT_EQUAL_HEX16('2', osdCharAt(2, 5));
    TEST_ASSERT_EQUAL_HEX16(SYM_MPH, osdCharAt(3, 5));
}

static void test_altitude_metric_symbol(void)
{
    s_altEstimate.valid = true;
    s_altEstimate.altitudeCm = 12345;
    showGpsItem(OSD_ALTITUDE, 0, 6);

    osdRender();

    TEST_ASSERT_EQUAL_HEX16('1', osdCharAt(0, 6));
    TEST_ASSERT_EQUAL_HEX16('2', osdCharAt(1, 6));
    TEST_ASSERT_EQUAL_HEX16('3', osdCharAt(2, 6));
    TEST_ASSERT_EQUAL_HEX16(SYM_ALT_M, osdCharAt(3, 6));
}

static void test_time_course_azimuth_temperature(void)
{
    s_gnssHaveFix = true;
    s_gnssFix.validTime = true;
    s_gnssFix.hour = 12;
    s_gnssFix.minute = 34;
    s_gnssFix.second = 56;

    s_position.valid = true;
    s_position.headingCdeg = 9000;
    s_position.northCm = -300;
    s_position.eastCm = -400;

    s_imuValid = true;
    s_imuSample.tempCentiC = 3450;
    s_baroValid = true;
    s_baroSample.temperatureCentiC = 2100;

    showGpsItem(OSD_RTC_TIME, 0, 2);
    showGpsItem(OSD_GROUND_COURSE, 0, 3);
    showGpsItem(OSD_AZIMUTH, 0, 4);
    showGpsItem(OSD_IMU_TEMPERATURE, 0, 5);
    showGpsItem(OSD_BARO_TEMPERATURE, 0, 6);

    osdRender();

    TEST_ASSERT_EQUAL_HEX16(SYM_CLOCK, osdCharAt(0, 2));
    assertOsdAt(1, 2, "12:34:56");

    TEST_ASSERT_EQUAL_HEX16(SYM_GROUND_COURSE, osdCharAt(0, 3));
    TEST_ASSERT_EQUAL_HEX16(' ', osdCharAt(1, 3));
    TEST_ASSERT_EQUAL_HEX16('9', osdCharAt(2, 3));
    TEST_ASSERT_EQUAL_HEX16('0', osdCharAt(3, 3));
    TEST_ASSERT_EQUAL_HEX16(SYM_DEGREES, osdCharAt(4, 3));

    TEST_ASSERT_EQUAL_HEX16(SYM_AZIMUTH, osdCharAt(0, 4));
    TEST_ASSERT_EQUAL_HEX16(SYM_DEGREES, osdCharAt(4, 4));

    TEST_ASSERT_EQUAL_HEX16(SYM_IMU_TEMP, osdCharAt(0, 5));
    TEST_ASSERT_EQUAL_HEX16(' ', osdCharAt(1, 5));
    TEST_ASSERT_EQUAL_HEX16('3', osdCharAt(2, 5));
    TEST_ASSERT_EQUAL_HEX16('4', osdCharAt(3, 5));
    TEST_ASSERT_EQUAL_HEX16(SYM_TEMP_C, osdCharAt(4, 5));

    TEST_ASSERT_EQUAL_HEX16(SYM_BARO_TEMP, osdCharAt(0, 6));
    TEST_ASSERT_EQUAL_HEX16(' ', osdCharAt(1, 6));
    TEST_ASSERT_EQUAL_HEX16('2', osdCharAt(2, 6));
    TEST_ASSERT_EQUAL_HEX16('1', osdCharAt(3, 6));
    TEST_ASSERT_EQUAL_HEX16(SYM_TEMP_C, osdCharAt(4, 6));
}

static void test_computed_telemetry_batch(void)
{
    osdStatsReset();
    s_gnssHaveFix = true;
    s_gnssFix.valid = true;
    s_gnssFix.altMm = 123450;
    s_armed = true;
    osdStatsUpdate(65000000u);

    s_rxState.linkQuality = 75;
    s_climbCms = -250;
    s_climbValid = true;
    s_preparedValid = true;
    memset(&s_preparedImu, 0, sizeof(s_preparedImu));
    s_preparedImu.az = 2048;

    showGpsItem(OSD_ALTITUDE_MSL, 0, 2);
    showGpsItem(OSD_FLYTIME, 0, 3);
    showGpsItem(OSD_VERSION, 0, 4);
    showGpsItem(OSD_CRSF_LQ, 0, 5);
    showGpsItem(OSD_VARIO_NUM, 0, 6);
    showGpsItem(OSD_GFORCE, 0, 7);

    s_position.valid = true;
    s_position.northCm = 0;
    s_position.eastCm = 0;
    osdStatsUpdate(0u);
    s_position.northCm = 300;
    s_position.eastCm = 400;
    osdStatsUpdate(20000u);
    showGpsItem(OSD_TRIP_DIST, 0, 8);
    showGpsItem(OSD_ODOMETER, 0, 9);

    s_gnssFix.latE7 = 473655900;
    s_gnssFix.lonE7 = 85249970;
    showGpsItem(OSD_PLUS_CODE, 0, 10);

    osdRender();

    TEST_ASSERT_EQUAL_HEX16('1', osdCharAt(0, 2));
    TEST_ASSERT_EQUAL_HEX16('2', osdCharAt(1, 2));
    TEST_ASSERT_EQUAL_HEX16('3', osdCharAt(2, 2));
    TEST_ASSERT_EQUAL_HEX16(SYM_ALT_M, osdCharAt(3, 2));

    TEST_ASSERT_EQUAL_HEX16(SYM_FLY_M, osdCharAt(0, 3));
    assertOsdAt(1, 3, "01:05");

    assertOsdAt(0, 4, "INAV 8.0.0");
    assertOsdAt(0, 5, "LQ 75%");

    TEST_ASSERT_EQUAL_HEX16('-', osdCharAt(0, 6));
    TEST_ASSERT_EQUAL_HEX16('2', osdCharAt(1, 6));
    TEST_ASSERT_EQUAL_HEX16('.', osdCharAt(2, 6));
    TEST_ASSERT_EQUAL_HEX16('5', osdCharAt(3, 6));
    TEST_ASSERT_EQUAL_HEX16(SYM_MS, osdCharAt(4, 6));

    TEST_ASSERT_EQUAL_HEX16(SYM_GFORCE, osdCharAt(0, 7));
    TEST_ASSERT_EQUAL_HEX16(SYM_TOTAL, osdCharAt(0, 8));
    TEST_ASSERT_EQUAL_HEX16(SYM_ODOMETER, osdCharAt(0, 9));
    assertOsdAt(0, 10, "8FVC9G8F+6X");
}

static void test_mission_crosstrack_sidebars(void)
{
    s_wpActive = 3;
    s_position.valid = true;
    s_crossTrackCm = -250;
    showGpsItem(OSD_MISSION, 5, 2);
    showGpsItem(OSD_CROSS_TRACK_ERROR, 5, 3);
    showGpsItem(OSD_HORIZON_SIDEBARS, 10, 10);

    osdRender();

    assertOsdAt(5, 2, "WP 3");
    TEST_ASSERT_EQUAL_HEX16('-', osdCharAt(5, 3));
    TEST_ASSERT_EQUAL_HEX16('|', osdCharAt(0, 5));
    TEST_ASSERT_EQUAL_HEX16('|', osdCharAt(OSD_COLS - 1, 5));
}

static void test_telemetry_batch_elements(void)
{
    s_batteryVoltage = 1680;
    s_amperage = 1234;
    s_avgCellVoltage = 385;
    s_remainingCapacity = 1500;
    systemConfig.current_profile_index = 1;
    s_rateProfile.stabilized.rcExpo8 = 30;
    s_homeDistanceSq = 2500000000u;

    showGpsItem(OSD_POWER, 0, 2);
    showGpsItem(OSD_MAIN_BATT_CELL_VOLTAGE, 0, 3);
    showGpsItem(OSD_BATTERY_REMAINING_CAPACITY, 0, 4);
    showGpsItem(OSD_ACTIVE_PROFILE, 0, 5);
    showGpsItem(OSD_RC_EXPO, 0, 6);
    showGpsItem(OSD_HOME_DIST, 0, 7);

    osdRender();

    TEST_ASSERT_EQUAL_HEX16('2', osdCharAt(0, 2));
    TEST_ASSERT_EQUAL_HEX16('0', osdCharAt(1, 2));
    TEST_ASSERT_EQUAL_HEX16('7', osdCharAt(2, 2));
    TEST_ASSERT_EQUAL_HEX16(SYM_WATT, osdCharAt(3, 2));

    TEST_ASSERT_EQUAL_HEX16(
        (uint16_t)(('3' - '0') + SYM_ZERO_HALF_TRAILING_DOT), osdCharAt(0, 3));
    TEST_ASSERT_EQUAL_HEX16(
        (uint16_t)(('8' - '0') + SYM_ZERO_HALF_LEADING_DOT), osdCharAt(1, 3));
    TEST_ASSERT_EQUAL_HEX16('5', osdCharAt(2, 3));
    TEST_ASSERT_EQUAL_HEX16(SYM_VOLT, osdCharAt(3, 3));

    TEST_ASSERT_EQUAL_HEX16(' ', osdCharAt(0, 4));
    TEST_ASSERT_EQUAL_HEX16('1', osdCharAt(1, 4));
    TEST_ASSERT_EQUAL_HEX16('5', osdCharAt(2, 4));
    TEST_ASSERT_EQUAL_HEX16('0', osdCharAt(3, 4));
    TEST_ASSERT_EQUAL_HEX16('0', osdCharAt(4, 4));
    TEST_ASSERT_EQUAL_HEX16(SYM_MAH, osdCharAt(5, 4));

    TEST_ASSERT_EQUAL_HEX16(SYM_PROFILE, osdCharAt(0, 5));
    TEST_ASSERT_EQUAL_HEX16('2', osdCharAt(1, 5));

    assertOsdAt(0, 6, "EXP  30");

    TEST_ASSERT_EQUAL_HEX16(SYM_HOME, osdCharAt(0, 7));
    TEST_ASSERT_EQUAL_HEX16('5', osdCharAt(1, 7));
    TEST_ASSERT_EQUAL_HEX16('0', osdCharAt(2, 7));
    TEST_ASSERT_EQUAL_HEX16('0', osdCharAt(3, 7));
    TEST_ASSERT_EQUAL_HEX16(SYM_DIST_M, osdCharAt(4, 7));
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
    RUN_TEST(test_messages_throttle_shows_not_low);
    RUN_TEST(test_messages_navigation_unsafe_maps_each_blocker);
    RUN_TEST(test_messages_arming_reasons_follow_inav_priority);
    RUN_TEST(test_messages_arming_reasons_hidden_when_armed);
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
    RUN_TEST(test_fence_elements_render_placeholders);
    RUN_TEST(test_battery_elements_use_live_values);
    RUN_TEST(test_rssi_uses_symbol_and_two_digits);
    RUN_TEST(test_throttle_disarmed_shows_darm);
    RUN_TEST(test_throttle_armed_shows_percent);
    RUN_TEST(test_airspeed_uses_symbol_and_kmh);
    RUN_TEST(test_gps_speed_imperial_mph);
    RUN_TEST(test_altitude_metric_symbol);
    RUN_TEST(test_telemetry_batch_elements);
    RUN_TEST(test_time_course_azimuth_temperature);
    RUN_TEST(test_computed_telemetry_batch);
    RUN_TEST(test_mission_crosstrack_sidebars);
    return UNITY_END();
}
