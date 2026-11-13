#include "unity.h"

#include "attitude/attitude.h"
#include "cli/console.h"
#include "fc/legacy_config.h"
#include "fc/logic_conditions.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "fake_clock.h"
#include "math/units.h"
#include "nav/alt_estimator.h"
#include "nav/fw_launch.h"
#include "nav/nav.h"
#include "nav/nmea.h"
#include "nav/position.h"
#include "nav/waypoint.h"
#include "fake_rx.h"
#include "rx/rx.h"
#include "target_config.h"

#include <stdint.h>
#include <string.h>

#define RC_OP     1
#define FLIGHT    2
#define MODE_OP   3
#define LC_OP     4
#define GVAR_OP   5
#define VALUE_OP  0
#define WP_OP     7

#define LOGIC_LATCH_FLAG 1u

static gnssFix_t s_fix;
static bool s_fixAvailable;
static uint8_t s_hwStatus;
static position_t s_position;
static bool s_positionAvailable;
static bool s_consoleActive;
static outputMode_t s_controlMode;
static navState_t s_navMode;
static bool s_emergencyLanding;
static bool s_launchActive;
static altEstimate_t s_altitude;
static attitudeSnapshot_t s_attitude;
static bool s_attitudeAvailable;
static waypoint_t s_waypoints[NAV_MAX_WAYPOINTS];
static uint16_t s_waypointCount;
static uint16_t s_waypointActive;

bool gnssGetFix(gnssFix_t *out)
{
    if (out == NULL || !s_fixAvailable) {
        return false;
    }
    *out = s_fix;
    return true;
}

uint8_t gnssSolutionHwStatus(void)
{
    return s_hwStatus;
}

const position_t *positionGet(void)
{
    return s_positionAvailable ? &s_position : NULL;
}

bool consoleIsActive(void)
{
    return s_consoleActive;
}

outputMode_t controlGetMode(void)
{
    return s_controlMode;
}

navState_t navGetMode(void)
{
    return s_navMode;
}

bool navEmergencyLandingActive(void)
{
    return s_emergencyLanding;
}

bool fcLaunchIsActive(void)
{
    return s_launchActive;
}

const altEstimate_t *altEstimatorGet(void)
{
    return &s_altitude;
}

bool attitudeGetSnapshot(attitudeSnapshot_t *out)
{
    if (out == NULL || !s_attitudeAvailable) {
        return false;
    }
    *out = s_attitude;
    return true;
}

uint16_t waypointActiveIndex(void)
{
    return s_waypointCount == 0U ? 0U : s_waypointActive;
}

bool waypointGet(uint16_t wpNumber, waypoint_t *out)
{
    if (out == NULL) {
        return false;
    }
    if (wpNumber == 0U) {
        memset(out, 0, sizeof(*out));
        out->flag = NAV_WP_FLAG_HOME;
        return true;
    }
    if (wpNumber > s_waypointCount) {
        return false;
    }
    *out = s_waypoints[wpNumber - 1U];
    return true;
}

/*
 * Test double: the waypoint latitude carries the distance in centimetres so a
 * test can prove which waypoint the operand queried.
 */
int32_t waypointDistanceCm(const position_t *from, const waypoint_t *to)
{
    (void)from;
    return to != NULL ? to->lat : 0;
}

void setUp(void)
{
    rcChannels_t empty;

    logicConditionsInit();
    mspLegacyConfigInit();
    fakeRxReset();
    fakeClockReset(0);
    memset(&empty, 0, sizeof(empty));
    rcModesResetConditions();
    rcModesUpdateActivated(&empty);
    memset(&s_fix, 0, sizeof(s_fix));
    s_fixAvailable = true;
    s_fix.satellites = 12;
    s_fix.valid = false;
    s_hwStatus = 1;
    memset(&s_position, 0, sizeof(s_position));
    s_positionAvailable = false;
    s_consoleActive = false;
    s_controlMode = OUTPUT_MODE_MANUAL;
    s_navMode = NAV_MANUAL;
    s_emergencyLanding = false;
    s_launchActive = false;
    memset(&s_altitude, 0, sizeof(s_altitude));
    memset(&s_attitude, 0, sizeof(s_attitude));
    s_attitudeAvailable = false;
    memset(s_waypoints, 0, sizeof(s_waypoints));
    s_waypointCount = 0;
    s_waypointActive = 0;
    stateFlags = 0;
    flightModeFlags = 0;
}

void tearDown(void)
{
}

static void putCondition(uint8_t index, uint8_t operation,
                         uint8_t aType, int32_t aValue,
                         uint8_t bType, int32_t bValue)
{
    logicCondition_t condition;

    memset(&condition, 0, sizeof(condition));
    condition.enabled = 1;
    condition.activatorId = -1;
    condition.operation = operation;
    condition.operandA.type = aType;
    condition.operandA.value = aValue;
    condition.operandB.type = bType;
    condition.operandB.value = bValue;
    TEST_ASSERT_TRUE(logicConditionsSet(index, &condition));
}

static int32_t runOnce(uint8_t index)
{
    logicConditionUpdateTask(fakeClockNowMs());
    return logicConditionGetValue(index);
}

static int32_t evalOp(uint8_t operation, int32_t a, int32_t b)
{
    putCondition(0, operation, VALUE_OP, a, VALUE_OP, b);
    return runOnce(0);
}

static void assertDefaultCondition(const logicCondition_t *condition)
{
    TEST_ASSERT_EQUAL_UINT8(0, condition->enabled);
    TEST_ASSERT_EQUAL_INT8(-1, condition->activatorId);
    TEST_ASSERT_EQUAL_UINT8(0, condition->operation);
    TEST_ASSERT_EQUAL_UINT8(0, condition->operandA.type);
    TEST_ASSERT_EQUAL_INT32(0, condition->operandA.value);
    TEST_ASSERT_EQUAL_UINT8(0, condition->operandB.type);
    TEST_ASSERT_EQUAL_INT32(0, condition->operandB.value);
    TEST_ASSERT_EQUAL_UINT8(0, condition->flags);
}

static void test_defaults_cover_every_index(void)
{
    TEST_ASSERT_EQUAL_UINT8(MAX_LOGIC_CONDITIONS, logicConditionsCount());
    TEST_ASSERT_EQUAL_UINT8(64, logicConditionsCount());

    for (uint8_t i = 0; i < MAX_LOGIC_CONDITIONS; i++) {
        logicCondition_t condition;

        memset(&condition, 0xA5, sizeof(condition));
        TEST_ASSERT_TRUE(logicConditionsGet(i, &condition));
        assertDefaultCondition(&condition);
    }
}

static void test_get_and_set_bounds(void)
{
    logicCondition_t condition;
    int8_t activatorId;

    memset(&condition, 0, sizeof(condition));
    activatorId = condition.activatorId;

    TEST_ASSERT_FALSE(logicConditionsGet(MAX_LOGIC_CONDITIONS, &condition));
    TEST_ASSERT_FALSE(logicConditionsGet(0, NULL));
    TEST_ASSERT_FALSE(logicConditionsSet(MAX_LOGIC_CONDITIONS, &condition));
    TEST_ASSERT_FALSE(logicConditionsSet(0, NULL));

    condition.enabled = 1;
    condition.activatorId = 3;
    TEST_ASSERT_TRUE(logicConditionsSet(MAX_LOGIC_CONDITIONS - 1, &condition));
    condition.enabled = 0;
    condition.activatorId = activatorId;
    TEST_ASSERT_TRUE(logicConditionsGet(MAX_LOGIC_CONDITIONS - 1, &condition));
    TEST_ASSERT_EQUAL_UINT8(1, condition.enabled);
    TEST_ASSERT_EQUAL_INT8(3, condition.activatorId);
}

static void test_set_get_round_trip(void)
{
    logicCondition_t written;
    logicCondition_t readBack;

    memset(&written, 0, sizeof(written));
    written.enabled = 1;
    written.activatorId = -1;
    written.operation = 14;
    written.operandA.type = 1;
    written.operandA.value = 123456;
    written.operandB.type = 2;
    written.operandB.value = -654321;
    written.flags = 0x03;

    TEST_ASSERT_TRUE(logicConditionsSet(7, &written));
    TEST_ASSERT_TRUE(logicConditionsGet(7, &readBack));
    TEST_ASSERT_EQUAL_MEMORY(&written, &readBack, sizeof(written));

    TEST_ASSERT_TRUE(logicConditionsGet(8, &readBack));
    assertDefaultCondition(&readBack);
}

static void test_serialize_default_record(void)
{
    static const uint8_t expected[LOGIC_CONDITION_WIRE_SIZE] = {
        0x00, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    };
    logicCondition_t condition;
    uint8_t wire[LOGIC_CONDITION_WIRE_SIZE];

    TEST_ASSERT_TRUE(logicConditionsGet(0, &condition));
    memset(wire, 0xA5, sizeof(wire));
    TEST_ASSERT_EQUAL_size_t(LOGIC_CONDITION_WIRE_SIZE,
                             logicConditionSerialize(&condition, wire,
                                                     sizeof(wire)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, wire, LOGIC_CONDITION_WIRE_SIZE);
}

static void test_serialize_byte_order(void)
{
    static const uint8_t expected[LOGIC_CONDITION_WIRE_SIZE] = {
        0xAB, 0xFE, 0x03, 0x04, 0x44, 0x33, 0x22,
        0x11, 0x05, 0xFE, 0xFF, 0xFF, 0xFF, 0x07,
    };
    logicCondition_t condition;
    uint8_t wire[LOGIC_CONDITION_WIRE_SIZE + 1];

    memset(&condition, 0, sizeof(condition));
    condition.enabled = 0xAB;
    condition.activatorId = -2;
    condition.operation = 3;
    condition.operandA.type = 4;
    condition.operandA.value = 0x11223344;
    condition.operandB.type = 5;
    condition.operandB.value = -2;
    condition.flags = 0x07;

    memset(wire, 0xAA, sizeof(wire));
    TEST_ASSERT_EQUAL_size_t(LOGIC_CONDITION_WIRE_SIZE,
                             logicConditionSerialize(&condition, wire,
                                                     LOGIC_CONDITION_WIRE_SIZE));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, wire, LOGIC_CONDITION_WIRE_SIZE);
    TEST_ASSERT_EQUAL_HEX8(0xAA, wire[LOGIC_CONDITION_WIRE_SIZE]);

    TEST_ASSERT_EQUAL_size_t(0,
                             logicConditionSerialize(&condition, wire,
                                                     LOGIC_CONDITION_WIRE_SIZE - 1));
    TEST_ASSERT_EQUAL_size_t(0, logicConditionSerialize(NULL, wire,
                                                        sizeof(wire)));
    TEST_ASSERT_EQUAL_size_t(0, logicConditionSerialize(&condition, NULL,
                                                        sizeof(wire)));
}

static void test_deserialize_round_trip(void)
{
    logicCondition_t written;
    logicCondition_t parsed;
    uint8_t wire[LOGIC_CONDITION_WIRE_SIZE];

    memset(&written, 0, sizeof(written));
    written.enabled = 1;
    written.activatorId = -3;
    written.operation = 9;
    written.operandA.type = 6;
    written.operandA.value = -1000;
    written.operandB.type = 7;
    written.operandB.value = 2000;
    written.flags = 0x02;

    TEST_ASSERT_EQUAL_size_t(LOGIC_CONDITION_WIRE_SIZE,
                             logicConditionSerialize(&written, wire,
                                                     sizeof(wire)));
    memset(&parsed, 0, sizeof(parsed));
    TEST_ASSERT_TRUE(logicConditionDeserialize(&parsed, wire, sizeof(wire)));
    TEST_ASSERT_EQUAL_MEMORY(&written, &parsed, sizeof(written));

    TEST_ASSERT_FALSE(logicConditionDeserialize(&parsed, wire,
                                                sizeof(wire) - 1));
    TEST_ASSERT_FALSE(logicConditionDeserialize(&parsed, wire,
                                                sizeof(wire) + 1));
    TEST_ASSERT_FALSE(logicConditionDeserialize(NULL, wire, sizeof(wire)));
    TEST_ASSERT_FALSE(logicConditionDeserialize(&parsed, NULL, sizeof(wire)));
}

static void test_rc_operand_is_one_based(void)
{
    fakeRxSetChannel(0, 1200);

    putCondition(0, 1, RC_OP, 1, VALUE_OP, 1200);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
    TEST_ASSERT_EQUAL_UINT8(0, fakeRxLastChannel());

    putCondition(0, 1, RC_OP, 0, VALUE_OP, 1200);
    TEST_ASSERT_EQUAL_INT32(0, runOnce(0));

    putCondition(0, 1, RC_OP, 17, VALUE_OP, 1200);
    TEST_ASSERT_EQUAL_INT32(0, runOnce(0));
}

static void test_flight_operands(void)
{
    fakeRxSetChannel((uint8_t)(TARGET_THROTTLE_CHANNEL - 1), 1100);

    putCondition(0, 1, FLIGHT, 14, VALUE_OP, 1100);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    putCondition(0, 1, FLIGHT, 17, VALUE_OP, 0);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    putCondition(0, 1, FLIGHT, 24, VALUE_OP, 0);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    putCondition(0, 2, FLIGHT, 12, VALUE_OP, 1);
    TEST_ASSERT_EQUAL_INT32(0, runOnce(0));
}

static void test_flight_gps_sats_operand(void)
{
    /* iNav logic_condition.c:690: HW unavailable/unhealthy reads 0. */
    putCondition(0, 1, FLIGHT, 8, VALUE_OP, 12);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    /* Communication without a fix still reports the satellite count. */
    s_fix.valid = false;
    putCondition(0, 1, FLIGHT, 8, VALUE_OP, 12);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    s_hwStatus = 2;
    putCondition(0, 1, FLIGHT, 8, VALUE_OP, 0);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    s_hwStatus = 3;
    putCondition(0, 1, FLIGHT, 8, VALUE_OP, 0);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    s_hwStatus = 1;
    s_fixAvailable = false;
    putCondition(0, 1, FLIGHT, 8, VALUE_OP, 0);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
}

static void test_flight_home_distance_operand(void)
{
    /* iNav logic_condition.c:658: whole metres from the home origin. */
    s_positionAvailable = true;
    s_position.originSet = true;
    s_position.northCm = 300;
    s_position.eastCm = 400;

    putCondition(0, 1, FLIGHT, 1, VALUE_OP, 5);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    s_position.northCm = -300;
    putCondition(0, 1, FLIGHT, 1, VALUE_OP, 5);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    s_position.originSet = false;
    putCondition(0, 1, FLIGHT, 1, VALUE_OP, 0);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
}

/* TRIP_DISTANCE (2) needs the odometer, which this firmware does not own. */
static void test_flight_trip_distance_is_unsupported(void)
{
    putCondition(0, 1, FLIGHT, 2, VALUE_OP, 1234);
    TEST_ASSERT_EQUAL_INT32(0, runOnce(0));
}

static void activateBox(boxId_e box)
{
    rcChannels_t rc;

    memset(&rc, 0, sizeof(rc));
    rc.count = 6;
    memset(&modeActivationConditions[1], 0,
           sizeof(modeActivationConditions[1]));
    modeActivationConditions[1].modeId = box;
    modeActivationConditions[1].auxChannelIndex = 1;
    modeActivationConditions[1].range.startStep = 0;
    modeActivationConditions[1].range.endStep = 48;
    rc.us[NON_AUX_CHANNEL_COUNT + 1] = 1500;
    rcModesUpdateActivated(&rc);
}

static void putLatchedCondition(uint8_t index, uint8_t operation,
                                uint8_t aType, int32_t aValue, int32_t bValue)
{
    logicCondition_t condition;

    memset(&condition, 0, sizeof(condition));
    condition.enabled = 1;
    condition.activatorId = -1;
    condition.operation = operation;
    condition.operandA.type = aType;
    condition.operandA.value = aValue;
    condition.operandB.type = VALUE_OP;
    condition.operandB.value = bValue;
    condition.flags = LOGIC_LATCH_FLAG;
    TEST_ASSERT_TRUE(logicConditionsSet(index, &condition));
}

/* iNav logic_condition.h:162-180: operands are numbered, not box ids. */
static void test_flight_mode_operand_numbering(void)
{
    s_navMode = NAV_RTH;
    putCondition(0, 1, MODE_OP, 2, VALUE_OP, 1);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    activateBox(BOXHORIZON);
    putCondition(0, 1, MODE_OP, 2, VALUE_OP, 1);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
    putCondition(0, 1, MODE_OP, 7, VALUE_OP, 1);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    s_navMode = NAV_MANUAL;
    putCondition(0, 1, MODE_OP, 2, VALUE_OP, 1);
    TEST_ASSERT_EQUAL_INT32(0, runOnce(0));
    putCondition(0, 1, MODE_OP, 7, VALUE_OP, 1);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    putCondition(0, 2, MODE_OP, 250, VALUE_OP, 1);
    TEST_ASSERT_EQUAL_INT32(0, runOnce(0));
}

static void test_manual_and_angle_operands_are_distinct(void)
{
    s_controlMode = OUTPUT_MODE_MANUAL;
    putCondition(0, 1, MODE_OP, 1, VALUE_OP, 1);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
    putCondition(0, 1, MODE_OP, 6, VALUE_OP, 1);
    TEST_ASSERT_EQUAL_INT32(0, runOnce(0));

    s_controlMode = OUTPUT_MODE_STAB;
    activateBox(BOXANGLE);
    putCondition(0, 1, MODE_OP, 1, VALUE_OP, 1);
    TEST_ASSERT_EQUAL_INT32(0, runOnce(0));
    putCondition(0, 1, MODE_OP, 6, VALUE_OP, 1);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
}

static void test_flight_mode_remaining_bindings(void)
{
    static const uint8_t unsupported[] = {4, 9, 10, 11, 12, 13, 14, 16};

    flightModeFlags |= FAILSAFE_MODE;
    putCondition(0, 1, MODE_OP, 0, VALUE_OP, 1);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
    flightModeFlags &= ~FAILSAFE_MODE;

    activateBox(BOXNAVPOSHOLD);
    putCondition(0, 1, MODE_OP, 3, VALUE_OP, 1);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    activateBox(BOXNAVALTHOLD);
    putCondition(0, 1, MODE_OP, 5, VALUE_OP, 1);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    stateFlags |= AIRMODE_ACTIVE;
    putCondition(0, 1, MODE_OP, 8, VALUE_OP, 1);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
    stateFlags &= ~AIRMODE_ACTIVE;

    s_navMode = NAV_WP;
    putCondition(0, 1, MODE_OP, 15, VALUE_OP, 1);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    for (size_t i = 0; i < sizeof(unsupported); i++) {
        putCondition(0, 1, MODE_OP, unsupported[i], VALUE_OP, 1);
        TEST_ASSERT_EQUAL_INT32(0, runOnce(0));
    }
}

static void test_flight_state_operands(void)
{
    s_launchActive = true;
    putCondition(0, 1, FLIGHT, 18, VALUE_OP, 1);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    s_emergencyLanding = true;
    putCondition(0, 1, FLIGHT, 21, VALUE_OP, 1);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    s_navMode = NAV_RTH;
    putCondition(0, 1, FLIGHT, 22, VALUE_OP, 1);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    stateFlags |= LANDING_DETECTED;
    putCondition(0, 1, FLIGHT, 23, VALUE_OP, 1);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
    stateFlags &= ~LANDING_DETECTED;

    stateFlags |= GPS_FIX;
    putCondition(0, 1, FLIGHT, 31, VALUE_OP, 1);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
    stateFlags &= ~GPS_FIX;
    putCondition(0, 1, FLIGHT, 31, VALUE_OP, 1);
    TEST_ASSERT_EQUAL_INT32(0, runOnce(0));
}

static void test_flight_numeric_operands(void)
{
    s_positionAvailable = true;
    s_position.groundSpeedCms = 1234;
    putCondition(0, 1, FLIGHT, 9, VALUE_OP, 1234);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    s_altitude.altitudeCm = -450;
    s_altitude.climbCms = 250 * Q16_ONE;
    putCondition(0, 1, FLIGHT, 12, VALUE_OP, -450);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
    putCondition(0, 1, FLIGHT, 13, VALUE_OP, 250);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    s_altitude.climbCms = -3 * Q16_ONE;
    putCondition(0, 1, FLIGHT, 13, VALUE_OP, -3);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    s_attitudeAvailable = true;
    s_attitude.rollCentideg = -1234;
    s_attitude.pitchCentideg = 4500;
    s_attitude.yawCentideg = 35999;
    putCondition(0, 1, FLIGHT, 15, VALUE_OP, -12);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
    putCondition(0, 1, FLIGHT, 16, VALUE_OP, 45);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
    putCondition(0, 1, FLIGHT, 40, VALUE_OP, 359);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    s_attitude.rollCentideg = 20000;
    putCondition(0, 1, FLIGHT, 15, VALUE_OP, 180);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    s_attitudeAvailable = false;
    putCondition(0, 1, FLIGHT, 15, VALUE_OP, 0);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
    putCondition(0, 1, FLIGHT, 18, VALUE_OP, 1);
    TEST_ASSERT_EQUAL_INT32(0, runOnce(0));
}

static void test_waypoint_operands(void)
{
    memset(s_waypoints, 0, sizeof(s_waypoints));
    s_waypoints[0].action = NAV_WP_ACTION_WAYPOINT;
    s_waypoints[0].p3 = NAV_WP_USER1;
    s_waypoints[0].lat = 567;
    s_waypoints[1].action = NAV_WP_ACTION_HOLD_TIME;
    s_waypoints[1].p3 = NAV_WP_USER2 | NAV_WP_USER3;
    s_waypoints[1].lat = 1234;
    s_waypoints[2].action = NAV_WP_ACTION_LAND;
    s_waypoints[2].lat = 890;
    s_waypointCount = 3;
    s_waypointActive = 2;
    s_positionAvailable = true;

    putCondition(0, 1, WP_OP, 0, VALUE_OP, 1);
    TEST_ASSERT_EQUAL_INT32(0, runOnce(0));
    putCondition(0, 1, WP_OP, 1, VALUE_OP, 2);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
    putCondition(0, 1, WP_OP, 2, VALUE_OP, NAV_WP_ACTION_HOLD_TIME);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
    putCondition(0, 1, WP_OP, 4, VALUE_OP, 0);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
    putCondition(0, 1, WP_OP, 5, VALUE_OP, 0);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    s_navMode = NAV_WP;
    putCondition(0, 1, WP_OP, 0, VALUE_OP, 1);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
    putCondition(0, 1, WP_OP, 1, VALUE_OP, 2);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
    putCondition(0, 1, WP_OP, 2, VALUE_OP, NAV_WP_ACTION_HOLD_TIME);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
    putCondition(0, 1, WP_OP, 3, VALUE_OP, NAV_WP_ACTION_LAND);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
    putCondition(0, 1, WP_OP, 4, VALUE_OP, 12);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
    putCondition(0, 1, WP_OP, 5, VALUE_OP, 5);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
    putCondition(0, 1, WP_OP, 6, VALUE_OP, 1);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
    putCondition(0, 1, WP_OP, 7, VALUE_OP, 0);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
    putCondition(0, 1, WP_OP, 10, VALUE_OP, 0);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
    putCondition(0, 1, WP_OP, 11, VALUE_OP, 1);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
    putCondition(0, 1, WP_OP, 12, VALUE_OP, 1);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
    putCondition(0, 1, WP_OP, 13, VALUE_OP, 0);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    s_waypointActive = 1;
    putCondition(0, 1, WP_OP, 3, VALUE_OP, NAV_WP_ACTION_HOLD_TIME);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
    putCondition(0, 1, WP_OP, 4, VALUE_OP, 5);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
    putCondition(0, 1, WP_OP, 5, VALUE_OP, 0);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
    putCondition(0, 1, WP_OP, 6, VALUE_OP, 0);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
    putCondition(0, 1, WP_OP, 10, VALUE_OP, 1);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    s_waypointCount = 0;
    s_waypointActive = 0;
    putCondition(0, 1, WP_OP, 1, VALUE_OP, 0);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
    putCondition(0, 1, WP_OP, 2, VALUE_OP, 0);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
    putCondition(0, 1, WP_OP, 3, VALUE_OP, 0);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
    putCondition(0, 1, WP_OP, 4, VALUE_OP, 0);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
    putCondition(0, 1, WP_OP, 5, VALUE_OP, 0);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
}

static void test_latch_stays_true_after_input_falls(void)
{
    logicCondition_t condition;

    putLatchedCondition(0, 1, VALUE_OP, 1, 1);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    putLatchedCondition(0, 1, VALUE_OP, 0, 1);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    TEST_ASSERT_TRUE(logicConditionsGet(0, &condition));
    condition.enabled = 0;
    TEST_ASSERT_TRUE(logicConditionsSet(0, &condition));
    TEST_ASSERT_EQUAL_INT32(0, runOnce(0));
}

static void test_latch_clears_when_activator_turns_off(void)
{
    logicCondition_t condition;

    putCondition(0, 0, VALUE_OP, 0, VALUE_OP, 0);
    putLatchedCondition(1, 0, VALUE_OP, 0, 0);
    TEST_ASSERT_TRUE(logicConditionsGet(1, &condition));
    condition.activatorId = 0;
    TEST_ASSERT_TRUE(logicConditionsSet(1, &condition));
    TEST_ASSERT_EQUAL_INT32(1, runOnce(1));

    putCondition(0, 1, VALUE_OP, 1, VALUE_OP, 2);
    TEST_ASSERT_EQUAL_INT32(0, runOnce(1));
}

static void test_cli_gate_zeroes_every_condition(void)
{
    putCondition(0, 0, VALUE_OP, 0, VALUE_OP, 0);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    s_consoleActive = true;
    logicConditionUpdateTask(fakeClockNowMs());
    for (uint8_t i = 0; i < MAX_LOGIC_CONDITIONS; i++) {
        TEST_ASSERT_EQUAL_INT32(0, logicConditionGetValue(i));
    }

    s_consoleActive = false;
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
}

static void test_cli_gate_keeps_the_latch_state_flag(void)
{
    putLatchedCondition(0, 1, VALUE_OP, 1, 1);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    s_consoleActive = true;
    logicConditionUpdateTask(fakeClockNowMs());
    TEST_ASSERT_EQUAL_INT32(0, logicConditionGetValue(0));

    s_consoleActive = false;
    logicConditionUpdateTask(fakeClockNowMs());
    TEST_ASSERT_EQUAL_INT32(0, logicConditionGetValue(0));
}

/* Mirrors fc_msp.c writeLogicConditionsStatus(): one u32 per condition. */
static void test_msp_status_cache_tracks_latch_and_cli(void)
{
    uint32_t status[MAX_LOGIC_CONDITIONS];

    putLatchedCondition(3, 1, VALUE_OP, 1, 1);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(3));
    putLatchedCondition(3, 1, VALUE_OP, 0, 1);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(3));

    for (uint8_t i = 0; i < MAX_LOGIC_CONDITIONS; i++) {
        status[i] = (uint32_t)logicConditionGetValue(i);
    }
    TEST_ASSERT_EQUAL_UINT32(1, status[3]);
    TEST_ASSERT_EQUAL_UINT32(0, status[2]);

    s_consoleActive = true;
    logicConditionUpdateTask(fakeClockNowMs());
    for (uint8_t i = 0; i < MAX_LOGIC_CONDITIONS; i++) {
        status[i] = (uint32_t)logicConditionGetValue(i);
        TEST_ASSERT_EQUAL_UINT32(0, status[i]);
    }
}

static void test_t1_arithmetic_vector(void)
{
    TEST_ASSERT_EQUAL_INT32(1, evalOp(0, 0, 0));
    TEST_ASSERT_EQUAL_INT32(1, evalOp(1, 5, 5));
    TEST_ASSERT_EQUAL_INT32(0, evalOp(1, 5, 6));
    TEST_ASSERT_EQUAL_INT32(1, evalOp(2, 6, 5));
    TEST_ASSERT_EQUAL_INT32(1, evalOp(3, 5, 6));
    TEST_ASSERT_EQUAL_INT32(5, evalOp(14, 2, 3));
    TEST_ASSERT_EQUAL_INT32(2, evalOp(15, 5, 3));
    TEST_ASSERT_EQUAL_INT32(12, evalOp(16, 3, 4));
    TEST_ASSERT_EQUAL_INT32(3, evalOp(17, 7, 2));
    TEST_ASSERT_EQUAL_INT32(7, evalOp(17, 7, 0));
    TEST_ASSERT_EQUAL_INT32(1, evalOp(40, 7, 3));
    TEST_ASSERT_EQUAL_INT32(7, evalOp(40, 7, 0));
    TEST_ASSERT_EQUAL_INT32(3, evalOp(43, 3, 5));
    TEST_ASSERT_EQUAL_INT32(5, evalOp(44, 3, 5));
}

static void test_low_mid_high_boundaries(void)
{
    TEST_ASSERT_EQUAL_INT32(1, evalOp(4, 1332, 0));
    TEST_ASSERT_EQUAL_INT32(0, evalOp(4, 1333, 0));
    TEST_ASSERT_EQUAL_INT32(1, evalOp(5, 1333, 0));
    TEST_ASSERT_EQUAL_INT32(1, evalOp(5, 1666, 0));
    TEST_ASSERT_EQUAL_INT32(0, evalOp(5, 1332, 0));
    TEST_ASSERT_EQUAL_INT32(0, evalOp(5, 1667, 0));
    TEST_ASSERT_EQUAL_INT32(0, evalOp(6, 1666, 0));
    TEST_ASSERT_EQUAL_INT32(1, evalOp(6, 1667, 0));
}

static void test_boolean_vector(void)
{
    TEST_ASSERT_EQUAL_INT32(1, evalOp(7, 1, 1));
    TEST_ASSERT_EQUAL_INT32(0, evalOp(7, 1, 0));
    TEST_ASSERT_EQUAL_INT32(1, evalOp(8, 0, 1));
    TEST_ASSERT_EQUAL_INT32(1, evalOp(9, 1, 0));
    TEST_ASSERT_EQUAL_INT32(0, evalOp(9, 2, 2));
    TEST_ASSERT_EQUAL_INT32(0, evalOp(10, 1, 1));
    TEST_ASSERT_EQUAL_INT32(1, evalOp(10, 0, 1));
    TEST_ASSERT_EQUAL_INT32(1, evalOp(11, 0, 0));
    TEST_ASSERT_EQUAL_INT32(0, evalOp(11, 1, 0));
    TEST_ASSERT_EQUAL_INT32(1, evalOp(12, 0, 0));
    TEST_ASSERT_EQUAL_INT32(0, evalOp(12, 1, 0));
}

static void test_math_vector(void)
{
    TEST_ASSERT_INT32_WITHIN(1, 500, evalOp(33, 30, 1000));
    TEST_ASSERT_EQUAL_INT32(1000, evalOp(34, 0, 1000));
    TEST_ASSERT_EQUAL_INT32(0, evalOp(35, 0, 1000));
    TEST_ASSERT_EQUAL_INT32(500, evalOp(36, 50, 100));
    TEST_ASSERT_EQUAL_INT32(500, evalOp(37, 500, 1000));
    TEST_ASSERT_EQUAL_INT32(1, evalOp(51, 1000, 1005));
    TEST_ASSERT_EQUAL_INT32(0, evalOp(51, 1000, 1200));
}

static void test_sticky_keeps_previous_value(void)
{
    putCondition(0, 13, VALUE_OP, 1, VALUE_OP, 0);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    putCondition(0, 13, VALUE_OP, 0, VALUE_OP, 0);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    putCondition(0, 13, VALUE_OP, 0, VALUE_OP, 1);
    TEST_ASSERT_EQUAL_INT32(0, runOnce(0));

    putCondition(0, 13, VALUE_OP, 0, VALUE_OP, 0);
    TEST_ASSERT_EQUAL_INT32(0, runOnce(0));
}

static void test_edge_fires_then_times_out(void)
{
    putCondition(0, 47, VALUE_OP, 1, VALUE_OP, 100);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    fakeClockAdvanceMs(50);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    fakeClockAdvanceMs(60);
    TEST_ASSERT_EQUAL_INT32(0, runOnce(0));

    putCondition(0, 47, VALUE_OP, 0, VALUE_OP, 100);
    TEST_ASSERT_EQUAL_INT32(0, runOnce(0));

    putCondition(0, 47, VALUE_OP, 1, VALUE_OP, 100);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
}

static void test_delay_waits_for_timeout(void)
{
    putCondition(0, 48, VALUE_OP, 1, VALUE_OP, 100);
    TEST_ASSERT_EQUAL_INT32(0, runOnce(0));

    fakeClockAdvanceMs(50);
    TEST_ASSERT_EQUAL_INT32(0, runOnce(0));

    fakeClockAdvanceMs(60);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    putCondition(0, 48, VALUE_OP, 1, VALUE_OP, 100);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    putCondition(0, 48, VALUE_OP, 0, VALUE_OP, 100);
    TEST_ASSERT_EQUAL_INT32(0, runOnce(0));
}

static void test_timer_alternates(void)
{
    putCondition(0, 49, VALUE_OP, 100, VALUE_OP, 100);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    fakeClockAdvanceMs(60);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    fakeClockAdvanceMs(60);
    TEST_ASSERT_EQUAL_INT32(0, runOnce(0));

    fakeClockAdvanceMs(160);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
}

static void test_delta_reports_change(void)
{
    putCondition(0, 50, VALUE_OP, 100, VALUE_OP, 10);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    putCondition(0, 50, VALUE_OP, 100, VALUE_OP, 10);
    TEST_ASSERT_EQUAL_INT32(0, runOnce(0));

    putCondition(0, 50, VALUE_OP, 105, VALUE_OP, 10);
    TEST_ASSERT_EQUAL_INT32(0, runOnce(0));

    putCondition(0, 50, VALUE_OP, 115, VALUE_OP, 10);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));
}

static void test_get_value_uses_frame_cache(void)
{
    putCondition(0, 49, VALUE_OP, 100, VALUE_OP, 100);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(0));

    fakeClockAdvanceMs(150);
    TEST_ASSERT_EQUAL_INT32(1, logicConditionGetValue(0));
    TEST_ASSERT_EQUAL_INT32(1, logicConditionGetValue(0));
    TEST_ASSERT_EQUAL_INT32(1, logicConditionGetValue(0));

    TEST_ASSERT_EQUAL_INT32(0, runOnce(0));
    TEST_ASSERT_EQUAL_INT32(0, logicConditionGetValue(0));
    TEST_ASSERT_EQUAL_INT32(0, logicConditionGetValue(0));
}

static void test_gvar_set_inc_dec_clamps(void)
{
    putCondition(0, 18, VALUE_OP, 5, VALUE_OP, 100);
    TEST_ASSERT_EQUAL_INT32(100, runOnce(0));
    TEST_ASSERT_EQUAL_INT32(100, mspLegacyConfig()->globalVariables[5]);

    putCondition(0, 19, VALUE_OP, 5, VALUE_OP, 1);
    TEST_ASSERT_EQUAL_INT32(101, runOnce(0));
    TEST_ASSERT_EQUAL_INT32(101, mspLegacyConfig()->globalVariables[5]);

    putCondition(0, 20, VALUE_OP, 5, VALUE_OP, 1);
    TEST_ASSERT_EQUAL_INT32(100, runOnce(0));
    TEST_ASSERT_EQUAL_INT32(100, mspLegacyConfig()->globalVariables[5]);

    putCondition(0, 19, VALUE_OP, 5, VALUE_OP, 5000);
    TEST_ASSERT_EQUAL_INT32(1000, runOnce(0));
    TEST_ASSERT_EQUAL_INT32(1000, mspLegacyConfig()->globalVariables[5]);

    putCondition(0, 20, VALUE_OP, 5, VALUE_OP, 5000);
    TEST_ASSERT_EQUAL_INT32(-1000, runOnce(0));
    TEST_ASSERT_EQUAL_INT32(-1000, mspLegacyConfig()->globalVariables[5]);
}

static void test_lc_and_activator_operands(void)
{
    putCondition(0, 0, VALUE_OP, 0, VALUE_OP, 0);
    putCondition(1, 1, LC_OP, 0, VALUE_OP, 1);
    TEST_ASSERT_EQUAL_INT32(1, runOnce(1));

    putCondition(2, 0, VALUE_OP, 0, VALUE_OP, 0);
    {
        logicCondition_t condition;

        TEST_ASSERT_TRUE(logicConditionsGet(2, &condition));
        condition.activatorId = 0;
        TEST_ASSERT_TRUE(logicConditionsSet(2, &condition));
    }
    TEST_ASSERT_EQUAL_INT32(1, runOnce(2));

    putCondition(0, 0, VALUE_OP, 1, VALUE_OP, 0);
    {
        logicCondition_t condition;

        TEST_ASSERT_TRUE(logicConditionsGet(0, &condition));
        condition.enabled = 0;
        TEST_ASSERT_TRUE(logicConditionsSet(0, &condition));
    }
    TEST_ASSERT_EQUAL_INT32(0, runOnce(2));
}

static void test_t3_opcodes_are_unsupported_and_queryable(void)
{
    static const uint8_t t3[] = {
        21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32,
        38, 39, 41, 42, 45, 46, 52,
    };

    for (size_t i = 0; i < sizeof(t3); i++) {
        TEST_ASSERT_FALSE(logicConditionOperationSupported(t3[i]));
        TEST_ASSERT_EQUAL_INT32(0, evalOp(t3[i], 1, 1));
    }
    TEST_ASSERT_FALSE(logicConditionOperationSupported(42));
    TEST_ASSERT_FALSE(logicConditionOperationSupported(53));
    TEST_ASSERT_TRUE(logicConditionOperationSupported(0));
    TEST_ASSERT_TRUE(logicConditionOperationSupported(51));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_defaults_cover_every_index);
    RUN_TEST(test_get_and_set_bounds);
    RUN_TEST(test_set_get_round_trip);
    RUN_TEST(test_serialize_default_record);
    RUN_TEST(test_serialize_byte_order);
    RUN_TEST(test_deserialize_round_trip);
    RUN_TEST(test_rc_operand_is_one_based);
    RUN_TEST(test_flight_operands);
    RUN_TEST(test_flight_gps_sats_operand);
    RUN_TEST(test_flight_home_distance_operand);
    RUN_TEST(test_flight_trip_distance_is_unsupported);
    RUN_TEST(test_flight_mode_operand_numbering);
    RUN_TEST(test_manual_and_angle_operands_are_distinct);
    RUN_TEST(test_flight_mode_remaining_bindings);
    RUN_TEST(test_flight_state_operands);
    RUN_TEST(test_flight_numeric_operands);
    RUN_TEST(test_waypoint_operands);
    RUN_TEST(test_latch_stays_true_after_input_falls);
    RUN_TEST(test_latch_clears_when_activator_turns_off);
    RUN_TEST(test_cli_gate_zeroes_every_condition);
    RUN_TEST(test_cli_gate_keeps_the_latch_state_flag);
    RUN_TEST(test_msp_status_cache_tracks_latch_and_cli);
    RUN_TEST(test_t1_arithmetic_vector);
    RUN_TEST(test_low_mid_high_boundaries);
    RUN_TEST(test_boolean_vector);
    RUN_TEST(test_math_vector);
    RUN_TEST(test_sticky_keeps_previous_value);
    RUN_TEST(test_edge_fires_then_times_out);
    RUN_TEST(test_delay_waits_for_timeout);
    RUN_TEST(test_timer_alternates);
    RUN_TEST(test_delta_reports_change);
    RUN_TEST(test_get_value_uses_frame_cache);
    RUN_TEST(test_gvar_set_inc_dec_clamps);
    RUN_TEST(test_lc_and_activator_operands);
    RUN_TEST(test_t3_opcodes_are_unsupported_and_queryable);
    return UNITY_END();
}
