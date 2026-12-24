/*
 * N5 navigation state machine host tests.
 *
 * Contract: docs/fc/components/n5-nav-fsm.md section 7.
 * Local positions are centimetres north/east; waypoints are iNav-style E7
 * coordinates projected around the captured origin.
 */

#include "unity.h"

#include "fake_clock.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "nav/alt_estimator.h"
#include "nav/fw_autoland.h"
#include "nav/nav.h"
#include "nav/safehome.h"
#include "rc/failsafe.h"

#include <string.h>

#define TEST_ORIGIN_TS_MS 0U
#define TEST_FIX_TS_MS    1000U
#define TEST_CM_PER_E7_NUM 1000000000LL
#define TEST_CM_PER_E7_DEN 1111949266LL

static gnssFix_t s_fix;
static uint16_t s_yawUs;
static uint16_t s_rollUs;
static uint16_t s_pitchUs;

modeActivationCondition_t
    modeActivationConditions[MAX_MODE_ACTIVATION_CONDITION_COUNT];
failsafeConfig_t s_failsafeConfig;

extern void stubParamSet(const char *name, int32_t value);
extern void stubParamReset(void);
extern uint32_t stubParamGetCount(void);
extern void stubParamGetReset(void);

static int s_missionLoadCalls;

bool loadNonVolatileWaypointList(bool clearIfLoaded)
{
    (void)clearIfLoaded;
    ++s_missionLoadCalls;
    return false;
}

/* Strong override of the weak symbol nav.c uses for arming. */
bool failsafeMayRequireNavigationMode(void)
{
    return s_failsafeConfig.failsafe_procedure == FAILSAFE_PROCEDURE_RTH ||
           s_failsafeConfig.failsafe_min_distance_procedure ==
               FAILSAFE_PROCEDURE_RTH;
}

bool gnssGetFix(gnssFix_t *out)
{
    if (out == NULL) {
        return false;
    }
    *out = s_fix;
    return true;
}

uint16_t rxGetChannelValue(uint8_t channel)
{
    if (channel == 0U) {
        return s_rollUs;
    }
    if (channel == 1U) {
        return s_pitchUs;
    }
    return channel == RC_CHANNEL_YAW ? s_yawUs : 1500U;
}

static int32_t cmToE7(int32_t cm)
{
    if (cm >= 0) {
        return (int32_t)(((int64_t)cm * TEST_CM_PER_E7_NUM +
                          TEST_CM_PER_E7_DEN / 2) /
                         TEST_CM_PER_E7_DEN);
    }
    return -(int32_t)(((int64_t)(-cm) * TEST_CM_PER_E7_NUM +
                       TEST_CM_PER_E7_DEN / 2) /
                      TEST_CM_PER_E7_DEN);
}

static void makeFix(gnssFix_t *fix, int32_t latE7, int32_t lonE7,
                    int32_t speedCms, int32_t courseCdeg, uint32_t timestampMs,
                    bool valid)
{
    memset(fix, 0, sizeof(*fix));
    fix->latE7 = latE7;
    fix->lonE7 = lonE7;
    fix->speedCms = speedCms;
    fix->courseCdeg = courseCdeg;
    fix->timestampMs = timestampMs;
    fix->valid = valid;
    fix->fixType = valid ? 3U : 0U;
}

static void makeAttitude(attitudeSnapshot_t *att, int32_t yawCdeg, bool valid)
{
    memset(att, 0, sizeof(*att));
    att->yawCentideg = yawCdeg;
    att->valid = valid;
}

static waypoint_t makeWaypointAlt(int32_t northCm, int32_t eastCm,
                                  int32_t altCm)
{
    waypoint_t wp;

    memset(&wp, 0, sizeof(wp));
    wp.lat = cmToE7(northCm);
    wp.lon = cmToE7(eastCm);
    wp.alt = altCm;
    wp.action = NAV_WP_ACTION_WAYPOINT;
    return wp;
}

static waypoint_t makeWaypoint(int32_t northCm, int32_t eastCm)
{
    return makeWaypointAlt(northCm, eastCm, 0);
}

static waypoint_t makeWaypointAction(int32_t northCm, int32_t eastCm,
                                     uint8_t action, int16_t p1, int16_t p2)
{
    waypoint_t wp = makeWaypoint(northCm, eastCm);

    wp.action = action;
    wp.p1 = p1;
    wp.p2 = p2;
    return wp;
}

static void setPositionCm(int32_t northCm, int32_t eastCm, int32_t speedCms,
                          int32_t courseCdeg)
{
    gnssFix_t origin;

    altEstimatorReset();
    makeFix(&origin, 0, 0, 0, 0, TEST_ORIGIN_TS_MS, true);
    fakeClockReset(TEST_ORIGIN_TS_MS);
    positionUpdate(&origin);

    makeFix(&s_fix, cmToE7(northCm), cmToE7(eastCm), speedCms, courseCdeg,
            TEST_FIX_TS_MS, true);
    fakeClockAdvanceMs(TEST_FIX_TS_MS - TEST_ORIGIN_TS_MS);
    positionUpdate(&s_fix);
}

static void setPositionCmAlt(int32_t northCm, int32_t eastCm, int32_t altCm,
                             int32_t speedCms, int32_t courseCdeg)
{
    gnssFix_t origin;

    altEstimatorReset();
    makeFix(&origin, 0, 0, 0, 0, TEST_ORIGIN_TS_MS, true);
    fakeClockReset(TEST_ORIGIN_TS_MS);
    positionUpdate(&origin);

    makeFix(&s_fix, cmToE7(northCm), cmToE7(eastCm), speedCms, courseCdeg,
            TEST_FIX_TS_MS, true);
    s_fix.altMm = altCm * 10;
    fakeClockAdvanceMs(TEST_FIX_TS_MS - TEST_ORIGIN_TS_MS);
    positionUpdate(&s_fix);
}

void setUp(void)
{
    uint8_t index;

    fakeClockReset(TEST_ORIGIN_TS_MS);
    memset(&s_fix, 0, sizeof(s_fix));
    memset(&s_failsafeConfig, 0, sizeof(s_failsafeConfig));
    for (index = 0; index < MAX_MODE_ACTIVATION_CONDITION_COUNT; index++) {
        modeActivationConditions[index].modeId = BOXID_NONE;
        modeActivationConditions[index].auxChannelIndex = 0U;
        modeActivationConditions[index].range.startStep = 0U;
        modeActivationConditions[index].range.endStep = 0U;
    }
    s_yawUs = 1500U;
    s_rollUs = 1500U;
    s_pitchUs = 1500U;
    stubParamReset();
    safehomeReset();
    fwAutolandApproachReset();
    positionInit(NULL);
    navInit();
    waypointInit();
}

void tearDown(void)
{
}

static void test_periodic_update_does_not_lookup_parameters(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;

    setPositionCm(0, 0, 0, 0);
    makeAttitude(&att, 0, true);

    /* First pass fills every lazily refreshed cache. */
    navUpdate(&s_fix, &att, &out);
    stubParamGetReset();
    navUpdate(&s_fix, &att, &out);

    TEST_ASSERT_EQUAL_UINT32(0U, stubParamGetCount());
}

static void test_manual_output_is_invalid(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;

    setPositionCm(0, 0, 0, 0);
    makeAttitude(&att, 0, true);
    memset(&out, 0xFF, sizeof(out));

    navUpdate(&s_fix, &att, &out);

    TEST_ASSERT_EQUAL_INT(NAV_MANUAL, navGetMode());
    TEST_ASSERT_FALSE(out.valid);
    TEST_ASSERT_EQUAL_INT(0, out.axis[3]);
    TEST_ASSERT_FALSE(out.axesValid);
}

static void test_empty_waypoints_reject_wp(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;
    waypoint_t dummy = makeWaypoint(0, 0);

    makeAttitude(&att, 0, true);

    TEST_ASSERT_FALSE(navSetMode(NAV_WP));
    TEST_ASSERT_EQUAL_INT(NAV_MANUAL, navGetMode());
    TEST_ASSERT_FALSE(navLoadWaypoints(NULL, 0));
    TEST_ASSERT_FALSE(navSetMode(NAV_WP));
    TEST_ASSERT_EQUAL_INT(NAV_MANUAL, navGetMode());
    TEST_ASSERT_TRUE(navLoadWaypoints(&dummy, 0));
    TEST_ASSERT_EQUAL_UINT16(0U, waypointCount());

    setPositionCm(0, 0, 0, 0);
    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_FALSE(out.valid);
}

static void test_heading_error_sign(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;
    const waypoint_t wp = makeWaypoint(0, 2000);

    setPositionCm(10000, 0, 0, 0);
    makeAttitude(&att, 0, true);
    /* Stay outside nav_min_rth_distance so the waypoint RTH action is not
     * suppressed by navigation.c:1510-1513. */
    TEST_ASSERT_TRUE(navLoadWaypoints(&wp, 1U));
    TEST_ASSERT_TRUE(navSetMode(NAV_WP));

    navUpdate(&s_fix, &att, &out);

    TEST_ASSERT_EQUAL_INT(NAV_WP, navGetMode());
    TEST_ASSERT_TRUE(out.valid);
    TEST_ASSERT_TRUE(out.rollDeg > 0);
    TEST_ASSERT_EQUAL_INT32(0, out.yawRateDps);
    TEST_ASSERT_FALSE(out.axesValid);
}

static void test_waypoint_advance(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;
    const waypoint_t list[2] = {
        makeWaypoint(1000, 0),
        makeWaypoint(2000, 0),
    };

    setPositionCm(1000, 0, 0, 0);
    makeAttitude(&att, 0, true);
    TEST_ASSERT_TRUE(navLoadWaypoints(list, 2U));
    TEST_ASSERT_TRUE(navSetMode(NAV_WP));

    navUpdate(&s_fix, &att, &out);

    TEST_ASSERT_EQUAL_INT(NAV_WP, navGetMode());
    TEST_ASSERT_EQUAL_UINT16(2U, waypointActiveIndex());
    TEST_ASSERT_FALSE(waypointHolding());
    TEST_ASSERT_TRUE(out.valid);
}

static void test_last_waypoint_switches_to_loiter(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;
    const waypoint_t wp = makeWaypoint(1000, 0);

    setPositionCm(1000, 0, 0, 0);
    makeAttitude(&att, 0, true);
    TEST_ASSERT_TRUE(navLoadWaypoints(&wp, 1U));
    TEST_ASSERT_TRUE(navSetMode(NAV_WP));

    navUpdate(&s_fix, &att, &out);

    TEST_ASSERT_EQUAL_INT(NAV_LOITER, navGetMode());
    TEST_ASSERT_TRUE(waypointHolding());
    TEST_ASSERT_TRUE(out.valid);
}

/*
 * iNav WAYPOINT_IN_PROGRESS: desired Z runs from the altitude captured on
 * waypoint entry to the waypoint altitude over the last 90% of the leg.
 */
static void test_wp_altitude_linear_profile(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;
    int32_t target = -1;
    const waypoint_t wp = makeWaypointAlt(10000, 0, 1000);

    makeAttitude(&att, 0, true);
    setPositionCmAlt(0, 0, 0, 0, 0);
    TEST_ASSERT_TRUE(navLoadWaypoints(&wp, 1U));
    TEST_ASSERT_TRUE(navSetMode(NAV_WP));

    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_TRUE(navGetAltitudeTargetCm(&target));
    TEST_ASSERT_EQUAL_INT32(0, target);

    setPositionCmAlt(5000, 0, 250, 0, 0);
    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_TRUE(navGetAltitudeTargetCm(&target));
    /* 5000 cm travelled of the 9000 cm transition: 1000 * 5000 / 9000. */
    TEST_ASSERT_EQUAL_INT32(555, target);

    setPositionCmAlt(9000, 0, 900, 0, 0);
    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_TRUE(navGetAltitudeTargetCm(&target));
    TEST_ASSERT_EQUAL_INT32(1000, target);
}

/* iNav nav_wp_enforce_altitude: hold the WP altitude before advancing. */
static void test_wp_enforce_altitude_holds_before_advance(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;
    int32_t target = -1;
    const waypoint_t wp = makeWaypointAlt(1000, 0, 1000);

    stubParamSet("nav_wp_enforce_altitude", 100);
    makeAttitude(&att, 0, true);
    setPositionCmAlt(1000, 0, 200, 0, 0);
    TEST_ASSERT_TRUE(navLoadWaypoints(&wp, 1U));
    TEST_ASSERT_TRUE(navSetMode(NAV_WP));

    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_EQUAL_INT(NAV_WP, navGetMode());
    TEST_ASSERT_EQUAL_UINT16(1U, waypointActiveIndex());
    TEST_ASSERT_TRUE(navGetAltitudeTargetCm(&target));
    TEST_ASSERT_EQUAL_INT32(1000, target);

    setPositionCmAlt(1000, 0, 1000, 0, 0);
    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_EQUAL_INT(NAV_LOITER, navGetMode());
    TEST_ASSERT_TRUE(navGetAltitudeTargetCm(&target));
    TEST_ASSERT_EQUAL_INT32(1000, target);
}

/* iNav ALTHOLD/POSHOLD entry: hold the altitude at mode entry. */
static void test_loiter_holds_entry_altitude(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;
    int32_t target = -1;

    makeAttitude(&att, 0, true);
    setPositionCmAlt(0, 0, 650, 0, 0);
    TEST_ASSERT_TRUE(navSetMode(NAV_LOITER));
    navUpdate(&s_fix, &att, &out);

    TEST_ASSERT_TRUE(navGetAltitudeTargetCm(&target));
    TEST_ASSERT_EQUAL_INT32(650, target);
}

/* iNav waypoint_radius is a setting, not the old 15 m constant. */
static void test_waypoint_radius_parameter_drives_arrival(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;
    const waypoint_t wp = makeWaypoint(1500, 0);

    stubParamSet("nav_wp_radius", 2000);
    makeAttitude(&att, 0, true);
    setPositionCm(0, 0, 0, 0);
    TEST_ASSERT_TRUE(navLoadWaypoints(&wp, 1U));
    TEST_ASSERT_TRUE(navSetMode(NAV_WP));

    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_EQUAL_INT(NAV_LOITER, navGetMode());
}

static void test_passed_by_bearing_advances(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;
    const waypoint_t list[2] = {
        makeWaypoint(0, 1000),
        makeWaypoint(20000, 0),
    };

    setPositionCm(0, 0, 0, 0);
    makeAttitude(&att, 0, true);
    TEST_ASSERT_TRUE(navLoadWaypoints(list, 2U));
    TEST_ASSERT_TRUE(navSetMode(NAV_WP));

    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_EQUAL_UINT16(1U, waypointActiveIndex());

    setPositionCm(-1000, 5000, 0, 0);
    navUpdate(&s_fix, &att, &out);

    TEST_ASSERT_EQUAL_INT(NAV_WP, navGetMode());
    TEST_ASSERT_EQUAL_UINT16(2U, waypointActiveIndex());
}

/*
 * navigation_fixedwing.c:301-331 arms the smoothing turn inside
 * velXY + radius * factor of the waypoint; navigation.c:3047-3056 keeps the
 * 100 deg passed-by limit when it is off and lowers it to 60 deg when on.
 */
static void test_wp_turn_smoothing_off_keeps_100_degree_limit(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;
    const waypoint_t list[2] = {
        makeWaypoint(0, 3000),
        makeWaypoint(3000, 3000),
    };

    setPositionCm(0, 0, 0, 0);
    makeAttitude(&att, 0, true);
    stubParamSet("nav_fw_wp_turn_smoothing", 0);
    TEST_ASSERT_TRUE(navLoadWaypoints(list, 2U));
    TEST_ASSERT_TRUE(navSetMode(NAV_WP));

    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_EQUAL_UINT16(1U, waypointActiveIndex());

    setPositionCm(1000, 3000, 0, 0);
    navUpdate(&s_fix, &att, &out);

    TEST_ASSERT_EQUAL_INT(NAV_WP, navGetMode());
    TEST_ASSERT_EQUAL_UINT16(1U, waypointActiveIndex());
}

static void test_wp_turn_smoothing_on_lowers_passed_by_limit(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;
    const waypoint_t list[2] = {
        makeWaypoint(0, 3000),
        makeWaypoint(3000, 3000),
    };

    setPositionCm(0, 0, 0, 0);
    makeAttitude(&att, 0, true);
    stubParamSet("nav_fw_wp_turn_smoothing", 1);
    TEST_ASSERT_TRUE(navLoadWaypoints(list, 2U));
    TEST_ASSERT_TRUE(navSetMode(NAV_WP));

    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_EQUAL_UINT16(1U, waypointActiveIndex());

    setPositionCm(1000, 3000, 0, 0);
    navUpdate(&s_fix, &att, &out);

    TEST_ASSERT_EQUAL_UINT16(2U, waypointActiveIndex());
}

static void test_wp_turn_smoothing_on_cut_reaches_at_turn_start(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;
    const waypoint_t list[2] = {
        makeWaypoint(0, 3000),
        makeWaypoint(3000, 3000),
    };

    setPositionCm(0, 0, 0, 0);
    makeAttitude(&att, 0, true);
    stubParamSet("nav_fw_wp_turn_smoothing", 2);
    stubParamSet("nav_fw_loiter_radius", 500);
    TEST_ASSERT_TRUE(navLoadWaypoints(list, 2U));
    TEST_ASSERT_TRUE(navSetMode(NAV_WP));
    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_EQUAL_UINT16(1U, waypointActiveIndex());

    /* 300 cm from the waypoint: inside the 500 cm turn start radius but
     * outside the 100 cm nav_wp_radius.  ON-CUT counts it as reached. */
    setPositionCm(0, 2700, 0, 0);
    navUpdate(&s_fix, &att, &out);

    TEST_ASSERT_EQUAL_UINT16(2U, waypointActiveIndex());
}

static void test_wp_turn_smoothing_on_keeps_waypoint_inside_turn(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;
    const waypoint_t list[2] = {
        makeWaypoint(0, 3000),
        makeWaypoint(3000, 3000),
    };

    setPositionCm(0, 0, 0, 0);
    makeAttitude(&att, 0, true);
    stubParamSet("nav_fw_wp_turn_smoothing", 1);
    stubParamSet("nav_fw_loiter_radius", 500);
    TEST_ASSERT_TRUE(navLoadWaypoints(list, 2U));
    TEST_ASSERT_TRUE(navSetMode(NAV_WP));
    navUpdate(&s_fix, &att, &out);

    setPositionCm(0, 2700, 0, 0);
    navUpdate(&s_fix, &att, &out);

    TEST_ASSERT_EQUAL_INT(NAV_WP, navGetMode());
    TEST_ASSERT_EQUAL_UINT16(1U, waypointActiveIndex());
}

static void test_hold_time_waits_then_advances(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;
    waypoint_t list[2];

    list[0] = makeWaypointAction(1000, 0, NAV_WP_ACTION_HOLD_TIME, 2, 0);
    list[1] = makeWaypoint(2000, 0);

    setPositionCm(1000, 0, 0, 0);
    makeAttitude(&att, 0, true);
    TEST_ASSERT_TRUE(navLoadWaypoints(list, 2U));
    TEST_ASSERT_TRUE(navSetMode(NAV_WP));

    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_EQUAL_UINT16(1U, waypointActiveIndex());

    fakeClockAdvanceMs(1999U);
    s_fix.timestampMs = fakeClockNowMs();
    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_EQUAL_UINT16(1U, waypointActiveIndex());

    fakeClockAdvanceMs(1U);
    s_fix.timestampMs = fakeClockNowMs();
    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_EQUAL_UINT16(2U, waypointActiveIndex());
    TEST_ASSERT_EQUAL_INT(NAV_WP, navGetMode());
}

static void jumpMission(waypoint_t *list, int16_t repeat)
{
    list[0] = makeWaypointAction(10000, 0, NAV_WP_ACTION_JUMP, 2, repeat);
    list[1] = makeWaypoint(20000, 0);
    list[2] = makeWaypoint(30000, 0);
}

static void test_jump_goes_to_p1_and_repeats_p2(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;
    waypoint_t list[3];

    jumpMission(list, 2);
    setPositionCm(0, 0, 0, 0);
    makeAttitude(&att, 0, true);
    TEST_ASSERT_TRUE(navLoadWaypoints(list, 3U));
    TEST_ASSERT_TRUE(navSetMode(NAV_WP));

    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_EQUAL_UINT16(3U, waypointActiveIndex());

    TEST_ASSERT_TRUE(waypointActivate(1U));
    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_EQUAL_UINT16(3U, waypointActiveIndex());

    TEST_ASSERT_TRUE(waypointActivate(1U));
    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_EQUAL_UINT16(2U, waypointActiveIndex());
}

static void test_jump_zero_repeat_skips_and_infinite_repeats(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;
    waypoint_t list[3];

    jumpMission(list, 0);
    setPositionCm(0, 0, 0, 0);
    makeAttitude(&att, 0, true);
    TEST_ASSERT_TRUE(navLoadWaypoints(list, 3U));
    TEST_ASSERT_TRUE(navSetMode(NAV_WP));
    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_EQUAL_UINT16(2U, waypointActiveIndex());

    jumpMission(list, -1);
    TEST_ASSERT_TRUE(navLoadWaypoints(list, 3U));
    TEST_ASSERT_TRUE(navSetMode(NAV_WP));
    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_EQUAL_UINT16(3U, waypointActiveIndex());
    TEST_ASSERT_TRUE(waypointActivate(1U));
    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_EQUAL_UINT16(3U, waypointActiveIndex());
}

static void test_self_jump_advances_instead_of_looping(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;
    const waypoint_t list[2] = {
        makeWaypointAction(10000, 0, NAV_WP_ACTION_JUMP, 0, -1),
        makeWaypoint(20000, 0),
    };

    setPositionCm(0, 0, 0, 0);
    makeAttitude(&att, 0, true);
    TEST_ASSERT_TRUE(navLoadWaypoints(list, 2U));
    TEST_ASSERT_TRUE(navSetMode(NAV_WP));

    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_EQUAL_UINT16(2U, waypointActiveIndex());
}

static void test_rth_action_switches_mode(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;
    const waypoint_t wp =
        makeWaypointAction(10000, 0, NAV_WP_ACTION_RTH, 0, 0);

    setPositionCm(10000, 0, 0, 0);
    makeAttitude(&att, 0, true);
    /* Outside nav_min_rth_distance so navigation.c:1510-1513 does not turn
     * the waypoint RTH action into an immediate MANUAL switch. */
    TEST_ASSERT_TRUE(navLoadWaypoints(&wp, 1U));
    TEST_ASSERT_TRUE(navSetMode(NAV_WP));

    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_EQUAL_INT(NAV_RTH, navGetMode());
}

static void test_set_head_and_poi_skip_on_fixed_wing(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;
    const waypoint_t list[3] = {
        makeWaypointAction(1000, 0, NAV_WP_ACTION_SET_HEAD, 90, 0),
        makeWaypointAction(1000, 0, NAV_WP_ACTION_SET_POI, 0, 0),
        makeWaypoint(20000, 0),
    };

    setPositionCm(0, 0, 0, 0);
    makeAttitude(&att, 0, true);
    TEST_ASSERT_TRUE(navLoadWaypoints(list, 3U));
    TEST_ASSERT_TRUE(navSetMode(NAV_WP));

    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_EQUAL_INT(NAV_WP, navGetMode());
    TEST_ASSERT_EQUAL_UINT16(3U, waypointActiveIndex());
}

/* iNav navigationInit loads the stored mission when the setting is ON. */
static void test_boot_loads_mission_when_configured(void)
{
    stubParamSet("nav_wp_load_on_boot", 1);
    s_missionLoadCalls = 0;
    TEST_ASSERT_TRUE(navInit());
    TEST_ASSERT_EQUAL_INT(1, s_missionLoadCalls);
}

static void test_cross_track_sign(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t rightOut;
    controlSetpoint_t leftOut;
    const waypoint_t wp = makeWaypoint(5000, 0);

    makeAttitude(&att, 0, true);
    TEST_ASSERT_TRUE(navLoadWaypoints(&wp, 1U));
    TEST_ASSERT_TRUE(navSetMode(NAV_WP));

    setPositionCm(450, 90, 0, 0);
    navUpdate(&s_fix, &att, &rightOut);
    TEST_ASSERT_TRUE(rightOut.valid);
    TEST_ASSERT_TRUE(rightOut.rollDeg < 0);

    setPositionCm(450, -90, 0, 0);
    navUpdate(&s_fix, &att, &leftOut);
    TEST_ASSERT_TRUE(leftOut.valid);
    TEST_ASSERT_TRUE(leftOut.rollDeg > 0);
}

static void test_turn_limit_and_throttle_clamp(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;
    const waypoint_t wp = makeWaypoint(5000, 0);

    setPositionCm(0, 0, 0, 0);
    makeAttitude(&att, 17000, true);
    TEST_ASSERT_TRUE(navLoadWaypoints(&wp, 1U));
    TEST_ASSERT_TRUE(navSetMode(NAV_WP));

    for (int i = 0; i < 20; i++) {
        navUpdate(&s_fix, &att, &out);
    }

    TEST_ASSERT_TRUE(out.valid);
    TEST_ASSERT_INT_WITHIN(Q16_ONE, -(35 << 16), out.rollDeg);
    TEST_ASSERT_EQUAL_INT32(0, out.yawRateDps);
    TEST_ASSERT_TRUE(out.axis[3] >= 0);
    TEST_ASSERT_TRUE(out.axis[3] <= 32767);
}

static void test_rth_entry_and_arrival(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;
    const waypoint_t wp = makeWaypoint(5000, 0);

    TEST_ASSERT_TRUE(navLoadWaypoints(&wp, 1U));
    makeAttitude(&att, 0, true);

    stubParamSet("nav_rth_climb_first", 0);
    stubParamSet("nav_rth_allow_landing", 0);
    setPositionCm(0, 3000, 0, 0);
    TEST_ASSERT_TRUE(navSetMode(NAV_RTH));
    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_EQUAL_INT(NAV_RTH, navGetMode());
    TEST_ASSERT_TRUE(out.valid);
    TEST_ASSERT_TRUE(out.rollDeg < 0);

    setPositionCm(0, 0, 0, 0);
    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_EQUAL_INT(NAV_LOITER, navGetMode());
    TEST_ASSERT_TRUE(out.valid);
}

static void enterRthAt(int32_t northCm, int32_t eastCm, int32_t altCm,
                       navRthPhase_t *phase, int32_t *target)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;

    makeAttitude(&att, 0, true);
    setPositionCmAlt(northCm, eastCm, altCm, 0, 0);
    TEST_ASSERT_TRUE(navSetMode(NAV_RTH));
    navUpdate(&s_fix, &att, &out);
    if (phase != NULL) {
        *phase = navRthGetPhase();
    }
    if (target != NULL) {
        TEST_ASSERT_TRUE(navRthGetAltitudeTarget(target));
    }
}

static void moveTo(int32_t northCm, int32_t eastCm, int32_t altCm)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;

    makeAttitude(&att, 0, true);
    setPositionCmAlt(northCm, eastCm, altCm, 0, 0);
    navUpdate(&s_fix, &att, &out);
}

/* Move without a 10 Hz sanity sample, so the sanity gate is visible.  A
 * position change is a new fix, so the clock advances 1 ms to keep the fix
 * timestamp unique while staying inside the 100 ms gate window. */
static void moveFixTo(int32_t northCm, int32_t eastCm, int32_t altCm)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;

    makeAttitude(&att, 0, true);
    fakeClockAdvanceMs(1U);
    s_fix.timestampMs = fakeClockNowMs();
    s_fix.latE7 = cmToE7(northCm);
    s_fix.lonE7 = cmToE7(eastCm);
    s_fix.altMm = altCm * 10;
    navUpdate(&s_fix, &att, &out);
}

static void configureRth(int32_t mode, int32_t altitudeCm, int32_t climbFirst,
                         int32_t stageMode, int32_t stageAltitudeCm,
                         int32_t allowLanding, int32_t homeAltitudeCm)
{
    stubParamSet("nav_rth_alt_mode", mode);
    stubParamSet("nav_rth_altitude", altitudeCm);
    stubParamSet("nav_rth_climb_first", climbFirst);
    stubParamSet("nav_rth_climb_first_stage_mode", stageMode);
    stubParamSet("nav_rth_climb_first_stage_altitude", stageAltitudeCm);
    stubParamSet("nav_rth_allow_landing", allowLanding);
    stubParamSet("nav_rth_home_altitude", homeAltitudeCm);
}

static void test_rth_at_least_keeps_current_above_target(void)
{
    navRthPhase_t phase;
    int32_t target = 0;

    configureRth(4, 1000, 1, 0, 0, 1, 0);
    enterRthAt(3000, 0, 1500, &phase, &target);

    TEST_ASSERT_EQUAL_INT(NAV_RTH_PHASE_HEAD_HOME, phase);
    TEST_ASSERT_EQUAL_INT32(1500, target);
}

static void test_rth_fixed_uses_home_plus_altitude(void)
{
    navRthPhase_t phase;
    int32_t target = 0;

    configureRth(2, 1000, 1, 0, 0, 1, 0);
    enterRthAt(3000, 0, 1500, &phase, &target);

    TEST_ASSERT_EQUAL_INT(NAV_RTH_PHASE_HEAD_HOME, phase);
    TEST_ASSERT_EQUAL_INT32(1000, target);
}

static void test_rth_current_mode_holds_current_altitude(void)
{
    navRthPhase_t phase;
    int32_t target = 0;

    configureRth(0, 1000, 1, 0, 0, 1, 0);
    enterRthAt(3000, 0, 1500, &phase, &target);

    TEST_ASSERT_EQUAL_INT(NAV_RTH_PHASE_HEAD_HOME, phase);
    TEST_ASSERT_EQUAL_INT32(1500, target);
}

static void test_rth_extra_mode_adds_altitude_to_current(void)
{
    navRthPhase_t phase;
    int32_t target = 0;

    configureRth(1, 1000, 1, 0, 0, 1, 0);
    enterRthAt(3000, 0, 500, &phase, &target);

    TEST_ASSERT_EQUAL_INT(NAV_RTH_PHASE_CLIMB, phase);
    /* navigation.c:1629: the climb target carries the 100 cm overshoot. */
    TEST_ASSERT_EQUAL_INT32(1600, target);
}

static void test_rth_max_mode_tracks_the_high_water_altitude(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;
    navRthPhase_t phase;
    int32_t target = 0;

    configureRth(3, 1000, 1, 0, 0, 1, 0);
    makeAttitude(&att, 0, true);
    setPositionCmAlt(3000, 0, 2000, 0, 0);
    navUpdate(&s_fix, &att, &out);

    enterRthAt(3000, 0, 500, &phase, &target);

    TEST_ASSERT_EQUAL_INT(NAV_RTH_PHASE_CLIMB, phase);
    TEST_ASSERT_EQUAL_INT32(2100, target);
}

static void test_rth_climb_first_on_climbs_before_head_home(void)
{
    navRthPhase_t phase;
    int32_t target = 0;

    configureRth(4, 1000, 1, 0, 0, 1, 0);
    enterRthAt(3000, 0, 200, &phase, &target);

    TEST_ASSERT_EQUAL_INT(NAV_RTH_PHASE_CLIMB, phase);
    TEST_ASSERT_EQUAL_INT32(1100, target);

    moveTo(3000, 0, 1000);
    TEST_ASSERT_EQUAL_INT(NAV_RTH_PHASE_HEAD_HOME, navRthGetPhase());
    TEST_ASSERT_TRUE(navRthGetAltitudeTarget(&target));
    TEST_ASSERT_EQUAL_INT32(1000, target);
}

static void test_rth_climb_first_off_heads_home_immediately(void)
{
    navRthPhase_t phase;
    int32_t target = 0;

    configureRth(4, 1000, 0, 0, 0, 1, 0);
    enterRthAt(3000, 0, 200, &phase, &target);

    TEST_ASSERT_EQUAL_INT(NAV_RTH_PHASE_HEAD_HOME, phase);
    TEST_ASSERT_EQUAL_INT32(1000, target);
}

static void test_rth_climb_stage_at_least_transitions_on_home_altitude(void)
{
    navRthPhase_t phase;
    int32_t target = 0;

    configureRth(4, 1000, 1, 0, 300, 1, 0);
    enterRthAt(3000, 0, 500, &phase, &target);

    TEST_ASSERT_EQUAL_INT(NAV_RTH_PHASE_HEAD_HOME, phase);
    TEST_ASSERT_EQUAL_INT32(1000, target);
}

static void test_rth_climb_stage_extra_adds_current_altitude(void)
{
    navRthPhase_t phase;
    int32_t target = 0;

    configureRth(4, 1000, 1, 1, 300, 1, 0);
    enterRthAt(3000, 0, 500, &phase, &target);

    TEST_ASSERT_EQUAL_INT(NAV_RTH_PHASE_CLIMB, phase);
    TEST_ASSERT_EQUAL_INT32(1100, target);
}

static void test_rth_home_altitude_applies_after_arrival(void)
{
    int32_t target = 0;

    configureRth(4, 1000, 1, 0, 0, 0, 1200);
    enterRthAt(3000, 0, 500, NULL, NULL);
    moveTo(0, 0, 1000);

    TEST_ASSERT_EQUAL_INT(NAV_LOITER, navGetMode());
    TEST_ASSERT_EQUAL_INT(NAV_RTH_PHASE_LOITER, navRthGetPhase());
    TEST_ASSERT_TRUE(navRthGetAltitudeTarget(&target));
    TEST_ASSERT_EQUAL_INT32(1200, target);
}

static void test_rth_home_altitude_zero_keeps_final_enroute_altitude(void)
{
    int32_t target = 0;

    configureRth(4, 1000, 1, 0, 0, 0, 0);
    enterRthAt(3000, 0, 500, NULL, NULL);
    moveTo(0, 0, 1000);

    TEST_ASSERT_EQUAL_INT(NAV_RTH_PHASE_LOITER, navRthGetPhase());
    TEST_ASSERT_TRUE(navRthGetAltitudeTarget(&target));
    TEST_ASSERT_EQUAL_INT32(1000, target);
}

static void test_rth_landing_always_enters_landing_phase(void)
{
    int32_t target = 0;

    configureRth(4, 1000, 1, 0, 0, 1, 0);
    enterRthAt(3000, 0, 1000, NULL, NULL);
    moveTo(0, 0, 1000);

    TEST_ASSERT_EQUAL_INT(NAV_RTH, navGetMode());
    TEST_ASSERT_EQUAL_INT(NAV_RTH_PHASE_LANDING, navRthGetPhase());
    TEST_ASSERT_FALSE(navEmergencyLandingActive());
    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_STAGE_NONE, navAutolandGetStage());
    TEST_ASSERT_TRUE(navAutolandLandThrottle());
    TEST_ASSERT_TRUE(navRthGetAltitudeTarget(&target));
    TEST_ASSERT_EQUAL_INT32(0, target);
}

/*
 * navigation.c:1699-1783: with no FW approach configured the landing descent
 * ramps linearly from nav_land_minalt_vspd at nav_land_slowdown_minalt to
 * nav_land_maxalt_vspd at nav_land_slowdown_maxalt and clamps outside.
 */
static void test_rth_landing_descent_rate_ramp(void)
{
    int32_t descent = -1;
    int32_t previous = 0;
    int32_t altitudeCm;

    stubParamSet("nav_land_slowdown_minalt", 200);
    stubParamSet("nav_land_slowdown_maxalt", 1000);
    stubParamSet("nav_land_minalt_vspd", 50);
    stubParamSet("nav_land_maxalt_vspd", 300);

    TEST_ASSERT_EQUAL_INT32(50, navRthLandingDescentRateCmS(100));
    TEST_ASSERT_EQUAL_INT32(50, navRthLandingDescentRateCmS(200));
    TEST_ASSERT_EQUAL_INT32(175, navRthLandingDescentRateCmS(600));
    TEST_ASSERT_EQUAL_INT32(300, navRthLandingDescentRateCmS(1000));
    TEST_ASSERT_EQUAL_INT32(300, navRthLandingDescentRateCmS(2000));

    for (altitudeCm = 0; altitudeCm <= 1200; altitudeCm += 25) {
        const int32_t rate = navRthLandingDescentRateCmS(altitudeCm);

        TEST_ASSERT_GREATER_OR_EQUAL_INT32(50, rate);
        TEST_ASSERT_LESS_OR_EQUAL_INT32(300, rate);
        TEST_ASSERT_TRUE(rate >= previous);
        previous = rate;
    }

    /* MANUAL is not the no-approach RTH landing path. */
    TEST_ASSERT_FALSE(navGetLandingDescentRateCmS(&descent));
    TEST_ASSERT_EQUAL_INT32(-1, descent);

    configureRth(4, 1000, 1, 0, 0, 1, 0);
    enterRthAt(3000, 0, 1000, NULL, NULL);
    moveTo(0, 0, 1000);
    moveTo(0, 0, 1000);

    TEST_ASSERT_EQUAL_INT(NAV_RTH_PHASE_LANDING, navRthGetPhase());
    TEST_ASSERT_TRUE(navGetLandingDescentRateCmS(&descent));
    TEST_ASSERT_EQUAL_INT32(300, descent);
}

/*
 * navigation.c:1526-1531: a forced RTH inside nav_min_rth_distance re-anchors
 * home to the current point and goes straight to landing.  The test runs on
 * entry only, so the landing is not restarted by the per-tick navSetMode.
 */
static void test_forced_rth_inside_min_distance_lands_once(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;

    configureRth(4, 1000, 1, 0, 0, 1, 0);
    makeAttitude(&att, 0, true);
    setPositionCm(0, 0, 0, 0);
    navActivateForcedRth();
    TEST_ASSERT_TRUE(navSetMode(NAV_RTH));
    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_EQUAL_INT(NAV_RTH_PHASE_LANDING, navRthGetPhase());

    TEST_ASSERT_TRUE(navSetMode(NAV_RTH));
    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_EQUAL_INT(NAV_RTH, navGetMode());
    TEST_ASSERT_EQUAL_INT(NAV_RTH_PHASE_LANDING, navRthGetPhase());
}

/*
 * navigation.c:1491-1531: the minimum-distance test runs only on entry to
 * RTH_INITIALIZE.  Once the aircraft arrives (nav_wp_radius, 100 cm by
 * default, is smaller than nav_min_rth_distance, 500 cm), the per-tick
 * navSetMode(NAV_RTH) must not cancel the landing.
 */
static void test_rth_arrival_survives_the_per_tick_mode_call(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;

    configureRth(4, 1000, 1, 0, 0, 1, 0);
    enterRthAt(3000, 0, 1000, NULL, NULL);
    moveTo(0, 0, 1000);
    TEST_ASSERT_EQUAL_INT(NAV_RTH_PHASE_LANDING, navRthGetPhase());

    makeAttitude(&att, 0, true);
    TEST_ASSERT_TRUE(navSetMode(NAV_RTH));
    navUpdate(&s_fix, &att, &out);

    TEST_ASSERT_EQUAL_INT(NAV_RTH, navGetMode());
    TEST_ASSERT_EQUAL_INT(NAV_RTH_PHASE_LANDING, navRthGetPhase());
}

/* navigation.c:1826-1857: the safehome approach configuration selects the FW
 * autoland handover instead of the emergency-landing controller. */
static void test_rth_landing_hands_over_to_fw_autoland(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;
    navFwAutolandApproach_t approach;
    int32_t target = 0;

    configureRth(4, 1000, 1, 0, 0, 1, 0);
    makeAttitude(&att, 0, true);
    safeHomeConfig[0].enabled = 1;
    safeHomeConfig[0].lat = 0;
    safeHomeConfig[0].lon = 0;
    memset(&approach, 0, sizeof(approach));
    approach.landApproachHeading1 = 9000;
    approach.approachAlt = 5000;
    TEST_ASSERT_TRUE(fwAutolandSetApproach(0, &approach));

    setPositionCmAlt(3000, 0, 1000, 0, 0);
    TEST_ASSERT_TRUE(safehomeFindNearest());
    TEST_ASSERT_TRUE(navSetMode(NAV_RTH));
    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_EQUAL_INT(NAV_RTH_PHASE_HEAD_HOME, navRthGetPhase());

    setPositionCmAlt(0, 0, 1000, 0, 0);
    navUpdate(&s_fix, &att, &out);

    TEST_ASSERT_EQUAL_INT(NAV_RTH_PHASE_LANDING, navRthGetPhase());
    TEST_ASSERT_FALSE(navEmergencyLandingActive());
    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_STAGE_CLIMB_TO_LOITER,
                          navAutolandGetStage());

    stubParamGetReset();
    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_EQUAL_UINT32(0U, stubParamGetCount());
    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_STAGE_CLIMB_TO_LOITER,
                          navAutolandGetStage());
    TEST_ASSERT_TRUE(navRthGetAltitudeTarget(&target));
    TEST_ASSERT_EQUAL_INT32(5000, target);
}

static void test_nav_owner_getters_follow_param_set(void)
{
    TEST_ASSERT_EQUAL_UINT16(0U, navWpEnforceAltitudeCm());
    TEST_ASSERT_EQUAL_UINT16(7500U, navFwLoiterRadiusCm());

    stubParamSet("nav_wp_enforce_altitude", 120);
    stubParamSet("nav_fw_loiter_radius", 640);

    TEST_ASSERT_EQUAL_UINT16(120U, navWpEnforceAltitudeCm());
    TEST_ASSERT_EQUAL_UINT16(640U, navFwLoiterRadiusCm());
}

/* navigation.c:1812-1813 and 1883-1905: LANDING succeeds on the landing
 * detector and the finished phase keeps the motor idle. */
static void test_rth_landing_finished_latches_idle(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;

    configureRth(4, 1000, 1, 0, 0, 1, 0);
    enterRthAt(3000, 0, 1000, NULL, NULL);
    moveTo(0, 0, 1000);
    TEST_ASSERT_EQUAL_INT(NAV_RTH_PHASE_LANDING, navRthGetPhase());
    TEST_ASSERT_FALSE(navEmergencyLandingActive());

    navEmergencyLandingSetLandingDetected(true);
    makeAttitude(&att, 0, true);
    navUpdate(&s_fix, &att, &out);

    TEST_ASSERT_EQUAL_INT(NAV_RTH_PHASE_FINISHED, navRthGetPhase());
    TEST_ASSERT_TRUE(navAutolandThrottleIdleLatched());
    TEST_ASSERT_TRUE(out.valid);
    TEST_ASSERT_EQUAL_INT(0, out.axis[3]);
}

/* navigation.c:3158-3190 validateRTHSanityChecker(): 10 Hz sample of the
 * current home distance against the closest distance seen so far. */
static void test_rth_sanity_check_samples_at_10hz(void)
{
    configureRth(4, 1000, 0, 0, 0, 0, 0);
    stubParamSet("nav_rth_abort_threshold", 500);
    enterRthAt(3000, 0, 1000, NULL, NULL);
    TEST_ASSERT_EQUAL_INT(NAV_RTH_PHASE_HEAD_HOME, navRthGetPhase());

    /* Inside the 100 ms sanity gate: a 20 m swing must not be sampled,
     * otherwise the 500 cm threshold would trip on the return to 30 m. */
    moveFixTo(1000, 0, 1000);
    moveFixTo(3000, 0, 1000);
    TEST_ASSERT_FALSE(navEmergencyLandingActive());

    fakeClockAdvanceMs(101U);
    moveFixTo(3000, 0, 1000);
    TEST_ASSERT_FALSE(navEmergencyLandingActive());
    TEST_ASSERT_EQUAL_INT(NAV_RTH_PHASE_HEAD_HOME, navRthGetPhase());
}

static void test_rth_sanity_check_bypassed_with_estimated_fix(void)
{
    configureRth(4, 1000, 0, 0, 0, 0, 0);
    stubParamSet("nav_rth_abort_threshold", 500);
    enterRthAt(3000, 0, 1000, NULL, NULL);
    TEST_ASSERT_EQUAL_INT(NAV_RTH_PHASE_HEAD_HOME, navRthGetPhase());

    ENABLE_STATE(GPS_ESTIMATED_FIX);
    fakeClockAdvanceMs(101U);
    moveFixTo(0, 0, 1000);
    fakeClockAdvanceMs(101U);
    moveFixTo(3000, 0, 1000);
    DISABLE_STATE(GPS_ESTIMATED_FIX);

    TEST_ASSERT_FALSE(navEmergencyLandingActive());
}

static void test_rth_sanity_abort_distance_switches_to_emergency(void)
{
    configureRth(4, 1000, 0, 0, 0, 0, 0);
    stubParamSet("nav_rth_abort_threshold", 500);
    enterRthAt(3000, 0, 1000, NULL, NULL);

    fakeClockAdvanceMs(101U);
    moveFixTo(2000, 0, 1000);
    TEST_ASSERT_FALSE(navEmergencyLandingActive());

    fakeClockAdvanceMs(101U);
    moveFixTo(2800, 0, 1000);
    TEST_ASSERT_TRUE(navEmergencyLandingActive());
    TEST_ASSERT_EQUAL_INT(NAV_EMERG_CAUSE_RTH, navEmergencyLandingCause());
}

static void test_rth_landing_never_keeps_home_loiter(void)
{
    int32_t target = 0;

    configureRth(4, 1000, 1, 0, 0, 0, 0);
    enterRthAt(3000, 0, 1000, NULL, NULL);
    moveTo(0, 0, 1000);

    TEST_ASSERT_EQUAL_INT(NAV_RTH_PHASE_LOITER, navRthGetPhase());
    TEST_ASSERT_TRUE(navRthGetAltitudeTarget(&target));
    TEST_ASSERT_EQUAL_INT32(1000, target);
}

static void test_rth_landing_fs_only_waits_without_failsafe(void)
{
    configureRth(4, 1000, 1, 0, 0, 2, 0);
    enterRthAt(3000, 0, 1000, NULL, NULL);
    moveTo(0, 0, 1000);

    TEST_ASSERT_EQUAL_INT(NAV_RTH_PHASE_LOITER, navRthGetPhase());
}

static void test_rth_landing_fs_only_lands_during_failsafe(void)
{
    configureRth(4, 1000, 1, 0, 0, 2, 0);
    navActivateForcedRth();
    enterRthAt(3000, 0, 1000, NULL, NULL);
    moveTo(0, 0, 1000);

    TEST_ASSERT_EQUAL_INT(NAV_RTH_PHASE_LANDING, navRthGetPhase());
}

static void test_rth_linear_descent_interpolates_to_home_altitude(void)
{
    int32_t target = 0;

    configureRth(4, 1000, 1, 0, 0, 0, 200);
    stubParamSet("nav_rth_use_linear_descent", 1);
    stubParamSet("nav_rth_linear_descent_start_distance", 0);
    enterRthAt(3000, 0, 500, NULL, NULL);
    moveTo(1800, 0, 1000);

    TEST_ASSERT_EQUAL_INT(NAV_RTH_PHASE_HEAD_HOME, navRthGetPhase());
    TEST_ASSERT_TRUE(navRthGetAltitudeTarget(&target));
    /* navigation.c:2721-2726: with initialDistance - loiterRadius < 100 cm
     * the proportional profile falls back to the final altitude. */
    TEST_ASSERT_EQUAL_INT32(200, target);
}

static void test_rth_pitch_override_resets_target_to_current(void)
{
    navRthPhase_t phase;
    int32_t target = 0;

    configureRth(4, 1000, 1, 0, 0, 1, 0);
    stubParamSet("nav_rth_alt_control_override", 1);
    enterRthAt(3000, 0, 500, &phase, &target);
    TEST_ASSERT_EQUAL_INT(NAV_RTH_PHASE_CLIMB, phase);
    TEST_ASSERT_EQUAL_INT32(1100, target);

    s_pitchUs = 2000U;
    {
        attitudeSnapshot_t att;
        controlSetpoint_t out;

        moveTo(3000, 0, 500); /* start the 1 s hold */
        /* Re-seed the altitude estimator from a fix at the held altitude: the
           500 cm teleport must not leave a 5 m/s climb seed behind. */
        altEstimatorReset();
        makeAttitude(&att, 0, true);
        fakeClockAdvanceMs(1U);
        s_fix.timestampMs = fakeClockNowMs();
        navUpdate(&s_fix, &att, &out);
        fakeClockAdvanceMs(1000U);
        s_fix.timestampMs = fakeClockNowMs();
        navUpdate(&s_fix, &att, &out);
    }
    TEST_ASSERT_TRUE(navRthGetAltitudeTarget(&target));
    TEST_ASSERT_EQUAL_INT32(500, target);
    TEST_ASSERT_EQUAL_INT(NAV_RTH_PHASE_HEAD_HOME, navRthGetPhase());
}

static void test_rth_roll_override_cancels_climb_first(void)
{
    navRthPhase_t phase;

    configureRth(4, 1000, 1, 0, 0, 1, 0);
    stubParamSet("nav_rth_alt_control_override", 1);
    enterRthAt(3000, 0, 500, &phase, NULL);
    TEST_ASSERT_EQUAL_INT(NAV_RTH_PHASE_CLIMB, phase);

    s_rollUs = 2000U;
    {
        attitudeSnapshot_t att;
        controlSetpoint_t out;

        moveTo(3000, 0, 500); /* start the 1 s hold */
        fakeClockAdvanceMs(1000U);
        makeAttitude(&att, 0, true);
        navUpdate(&s_fix, &att, &out);
    }
    TEST_ASSERT_EQUAL_INT(NAV_RTH_PHASE_HEAD_HOME, navRthGetPhase());
}

static void test_invalid_fix_keeps_dead_reckoned_output(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;
    const waypoint_t wp = makeWaypoint(5000, 0);
    gnssFix_t bad = s_fix;

    setPositionCm(0, 0, 0, 0);
    makeAttitude(&att, 0, true);
    TEST_ASSERT_TRUE(navLoadWaypoints(&wp, 1U));
    TEST_ASSERT_TRUE(navSetMode(NAV_WP));

    bad = s_fix;
    bad.valid = false;
    navUpdate(&bad, &att, &out);

    TEST_ASSERT_EQUAL_INT(NAV_WP, navGetMode());
    TEST_ASSERT_TRUE(out.valid);
    TEST_ASSERT_FALSE(navEmergencyLandingActive());

    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_TRUE(out.valid);
}

static void test_invalid_attitude_invalidates_output(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;
    const waypoint_t wp = makeWaypoint(5000, 0);

    setPositionCm(0, 0, 0, 0);
    makeAttitude(&att, 0, false);
    TEST_ASSERT_TRUE(navLoadWaypoints(&wp, 1U));
    TEST_ASSERT_TRUE(navSetMode(NAV_WP));

    navUpdate(&s_fix, &att, &out);

    TEST_ASSERT_EQUAL_INT(NAV_WP, navGetMode());
    TEST_ASSERT_FALSE(out.valid);
}

static void test_gnss_loss_dead_reckons_then_emergency(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;
    const waypoint_t wp = makeWaypoint(5000, 0);

    setPositionCm(0, 0, 0, 0);
    makeAttitude(&att, 0, true);
    TEST_ASSERT_TRUE(navLoadWaypoints(&wp, 1U));
    TEST_ASSERT_TRUE(navSetMode(NAV_WP));
    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_TRUE(out.valid);

    fakeClockAdvanceMs(NAV_GNSS_LOSS_MS + 1U);
    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_EQUAL_INT(NAV_RTH, navGetMode());
    TEST_ASSERT_TRUE(out.valid);
    TEST_ASSERT_FALSE(navEmergencyLandingActive());

    fakeClockAdvanceMs(2998U);
    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_EQUAL_INT(NAV_RTH, navGetMode());
    TEST_ASSERT_TRUE(out.valid);
    TEST_ASSERT_FALSE(navEmergencyLandingActive());

    s_fix.valid = false;
    fakeClockAdvanceMs(1002U);
    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_TRUE(navEmergencyLandingActive());
    TEST_ASSERT_EQUAL_INT(NAV_EMERG_CAUSE_FAILSAFE,
                          navEmergencyLandingCause());
    TEST_ASSERT_EQUAL_INT(EMERG_LAND_IN_PROGRESS,
                          navGetForcedEmergLandingState());
    TEST_ASSERT_TRUE(out.valid);
}

static void test_position_timeout_zero_never_lands(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;
    const waypoint_t wp = makeWaypoint(5000, 0);

    stubParamSet("nav_position_timeout", 0);
    setPositionCm(0, 0, 0, 0);
    makeAttitude(&att, 0, true);
    TEST_ASSERT_TRUE(navLoadWaypoints(&wp, 1U));
    TEST_ASSERT_TRUE(navSetMode(NAV_WP));
    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_TRUE(out.valid);

    fakeClockAdvanceMs(NAV_GNSS_LOSS_MS + 1U);
    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_EQUAL_INT(NAV_RTH, navGetMode());
    TEST_ASSERT_FALSE(out.valid);
    TEST_ASSERT_FALSE(navEmergencyLandingActive());

    fakeClockAdvanceMs(30000U);
    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_EQUAL_INT(NAV_RTH, navGetMode());
    TEST_ASSERT_FALSE(out.valid);
    TEST_ASSERT_FALSE(navEmergencyLandingActive());
}

static void test_waypoint_load_rejects_overflow(void)
{
    waypoint_t list[NAV_MAX_WAYPOINTS + 1U];
    unsigned int i;

    for (i = 0; i < NAV_MAX_WAYPOINTS + 1U; i++) {
        list[i] = makeWaypoint((int32_t)i, 0);
    }

    TEST_ASSERT_FALSE(navLoadWaypoints(list, (uint8_t)(NAV_MAX_WAYPOINTS + 1U)));
    TEST_ASSERT_EQUAL_UINT16(0U, waypointCount());
}

static void test_mode_transitions(void)
{
    const waypoint_t wp = makeWaypoint(1000, 0);

    TEST_ASSERT_TRUE(navLoadWaypoints(&wp, 1U));
    TEST_ASSERT_TRUE(navSetMode(NAV_RTH));
    TEST_ASSERT_EQUAL_INT(NAV_RTH, navGetMode());
    TEST_ASSERT_TRUE(navSetMode(NAV_LOITER));
    TEST_ASSERT_EQUAL_INT(NAV_LOITER, navGetMode());
    TEST_ASSERT_TRUE(navSetMode(NAV_WP));
    TEST_ASSERT_EQUAL_INT(NAV_WP, navGetMode());
    TEST_ASSERT_TRUE(navSetMode(NAV_MANUAL));
    TEST_ASSERT_EQUAL_INT(NAV_MANUAL, navGetMode());

    TEST_ASSERT_FALSE(navSetMode((navState_t)99));
    TEST_ASSERT_EQUAL_INT(NAV_MANUAL, navGetMode());
}

static void test_emergency_fallback_runs_without_a_fix(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;

    makeAttitude(&att, 9000, true);
    navEmergencyLandingRequest(NAV_EMERG_CAUSE_MANUAL);
    navUpdate(NULL, &att, &out);

    TEST_ASSERT_TRUE(out.valid);
    TEST_ASSERT_EQUAL_INT(NAV_STATE_EMERGENCY_LANDING_IN_PROGRESS,
                          navEmergencyLandingGetState());
    TEST_ASSERT_EQUAL_INT32(-20 * Q16_ONE, out.rollDeg);
    TEST_ASSERT_EQUAL_INT32(-45 * Q16_ONE, out.yawRateDps);
    /* failsafe_fw_pitch_angle is positive-dive (settings.yaml:1046-1050),
     * which is already the iNav nose-down pitchDeg frame. */
    TEST_ASSERT_EQUAL_INT32(10 * Q16_ONE, out.pitchDeg);
}

static void test_emergency_landing_event_sequence(void)
{
    attitudeSnapshot_t att;
    controlSetpoint_t out;

    setPositionCm(0, 0, 0, 0);
    makeAttitude(&att, 9000, true);

    navEmergencyLandingRequest(NAV_EMERG_CAUSE_MANUAL);
    TEST_ASSERT_TRUE(navEmergencyLandingActive());
    TEST_ASSERT_EQUAL_INT(NAV_STATE_EMERGENCY_LANDING_INITIALIZE,
                          navEmergencyLandingGetState());

    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_TRUE(out.valid);
    TEST_ASSERT_EQUAL_INT(NAV_STATE_EMERGENCY_LANDING_IN_PROGRESS,
                          navEmergencyLandingGetState());

    navEmergencyLandingSetLandingDetected(true);
    navUpdate(&s_fix, &att, &out);
    TEST_ASSERT_EQUAL_INT(NAV_STATE_EMERGENCY_LANDING_FINISHED,
                          navEmergencyLandingGetState());

    navEmergencyLandingAbort();
    TEST_ASSERT_FALSE(navEmergencyLandingActive());
}

static void configureNavBox(boxId_e box)
{
    modeActivationConditions[0].modeId = box;
    modeActivationConditions[0].auxChannelIndex = 1U;
    modeActivationConditions[0].range.startStep = 24U;
    modeActivationConditions[0].range.endStep = 48U;
}

static void makeEstimateUnhealthy(void)
{
    fakeClockAdvanceMs(6001U);
    positionUpdate(NULL);
}

static void test_position_estimate_health_requires_fix_position_and_origin(void)
{
    setPositionCm(0, 0, 0, 0);
    TEST_ASSERT_TRUE(navigationPositionEstimateIsHealthy());

    s_fix.valid = false;
    TEST_ASSERT_FALSE(navigationPositionEstimateIsHealthy());

    s_fix.valid = true;
    makeEstimateUnhealthy();
    TEST_ASSERT_FALSE(navigationPositionEstimateIsHealthy());

    setPositionCm(0, 0, 0, 0);
    positionInit(NULL);
    TEST_ASSERT_FALSE(navigationPositionEstimateIsHealthy());
}

static void test_arming_blocked_by_configured_nav_mode(void)
{
    configureNavBox(BOXNAVRTH);
    setPositionCm(0, 0, 0, 0);
    TEST_ASSERT_FALSE(navigationIsBlockingArming());

    makeEstimateUnhealthy();
    TEST_ASSERT_TRUE(navigationIsBlockingArming());

    configureNavBox(BOXNAVWP);
    TEST_ASSERT_TRUE(navigationIsBlockingArming());
    configureNavBox(BOXNAVPOSHOLD);
    TEST_ASSERT_TRUE(navigationIsBlockingArming());
    configureNavBox(BOXNAVALTHOLD);
    TEST_ASSERT_TRUE(navigationIsBlockingArming());
}

static void test_arming_blocked_by_failsafe_rth(void)
{
    setPositionCm(0, 0, 0, 0);
    makeEstimateUnhealthy();

    s_failsafeConfig.failsafe_procedure = FAILSAFE_PROCEDURE_RTH;
    TEST_ASSERT_TRUE(navigationIsBlockingArming());

    s_failsafeConfig.failsafe_procedure = FAILSAFE_PROCEDURE_AUTO_LANDING;
    s_failsafeConfig.failsafe_min_distance_procedure = FAILSAFE_PROCEDURE_RTH;
    TEST_ASSERT_TRUE(navigationIsBlockingArming());

    s_failsafeConfig.failsafe_min_distance_procedure =
        FAILSAFE_PROCEDURE_AUTO_LANDING;
    TEST_ASSERT_FALSE(navigationIsBlockingArming());
}

static void test_yaw_high_bypasses_arming_block(void)
{
    configureNavBox(BOXNAVRTH);
    setPositionCm(0, 0, 0, 0);
    makeEstimateUnhealthy();

    s_yawUs = 1750U;
    TEST_ASSERT_TRUE(navigationIsBlockingArming());
    s_yawUs = 1751U;
    TEST_ASSERT_FALSE(navigationIsBlockingArming());
}

static void test_arming_blocker_mask_manual_mode_is_zero(void)
{
    makeEstimateUnhealthy();

    TEST_ASSERT_EQUAL_UINT32(0u, navArmingBlockerMask());
    TEST_ASSERT_FALSE(navigationIsBlockingArming());
}

static void test_arming_blocker_mask_nav_mode_without_fix(void)
{
    configureNavBox(BOXNAVRTH);
    makeEstimateUnhealthy();

    TEST_ASSERT_EQUAL_UINT32(NAV_ARMING_BLOCKER_MISSING_GPS_FIX,
                             navArmingBlockerMask());
    TEST_ASSERT_TRUE(navigationIsBlockingArming());
}

static void test_arming_blocker_mask_clears_after_recovery(void)
{
    configureNavBox(BOXNAVRTH);
    setPositionCm(0, 0, 0, 0);

    TEST_ASSERT_EQUAL_UINT32(0u, navArmingBlockerMask());
    TEST_ASSERT_FALSE(navigationIsBlockingArming());

    makeEstimateUnhealthy();
    TEST_ASSERT_EQUAL_UINT32(NAV_ARMING_BLOCKER_MISSING_GPS_FIX,
                             navArmingBlockerMask());
    TEST_ASSERT_TRUE(navigationIsBlockingArming());

    setPositionCm(0, 0, 0, 0);
    TEST_ASSERT_EQUAL_UINT32(0u, navArmingBlockerMask());
    TEST_ASSERT_FALSE(navigationIsBlockingArming());
}

static void test_arming_blocker_mask_failsafe_rth(void)
{
    makeEstimateUnhealthy();

    s_failsafeConfig.failsafe_procedure = FAILSAFE_PROCEDURE_RTH;
    TEST_ASSERT_EQUAL_UINT32(NAV_ARMING_BLOCKER_MISSING_GPS_FIX,
                             navArmingBlockerMask());

    s_failsafeConfig.failsafe_procedure = FAILSAFE_PROCEDURE_AUTO_LANDING;
    s_failsafeConfig.failsafe_min_distance_procedure = FAILSAFE_PROCEDURE_RTH;
    TEST_ASSERT_EQUAL_UINT32(NAV_ARMING_BLOCKER_MISSING_GPS_FIX,
                             navArmingBlockerMask());

    s_failsafeConfig.failsafe_min_distance_procedure =
        FAILSAFE_PROCEDURE_AUTO_LANDING;
    TEST_ASSERT_EQUAL_UINT32(0u, navArmingBlockerMask());
}

static void test_arming_blocker_mask_yaw_bypass(void)
{
    configureNavBox(BOXNAVRTH);
    makeEstimateUnhealthy();

    s_yawUs = 1750U;
    TEST_ASSERT_EQUAL_UINT32(NAV_ARMING_BLOCKER_MISSING_GPS_FIX,
                             navArmingBlockerMask());
    s_yawUs = 1751U;
    TEST_ASSERT_EQUAL_UINT32(0u, navArmingBlockerMask());
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_periodic_update_does_not_lookup_parameters);
    RUN_TEST(test_manual_output_is_invalid);
    RUN_TEST(test_empty_waypoints_reject_wp);
    RUN_TEST(test_heading_error_sign);
    RUN_TEST(test_waypoint_advance);
    RUN_TEST(test_wp_altitude_linear_profile);
    RUN_TEST(test_wp_enforce_altitude_holds_before_advance);
    RUN_TEST(test_loiter_holds_entry_altitude);
    RUN_TEST(test_waypoint_radius_parameter_drives_arrival);
    RUN_TEST(test_passed_by_bearing_advances);
    RUN_TEST(test_wp_turn_smoothing_off_keeps_100_degree_limit);
    RUN_TEST(test_wp_turn_smoothing_on_lowers_passed_by_limit);
    RUN_TEST(test_wp_turn_smoothing_on_cut_reaches_at_turn_start);
    RUN_TEST(test_wp_turn_smoothing_on_keeps_waypoint_inside_turn);
    RUN_TEST(test_hold_time_waits_then_advances);
    RUN_TEST(test_jump_goes_to_p1_and_repeats_p2);
    RUN_TEST(test_jump_zero_repeat_skips_and_infinite_repeats);
    RUN_TEST(test_self_jump_advances_instead_of_looping);
    RUN_TEST(test_rth_action_switches_mode);
    RUN_TEST(test_set_head_and_poi_skip_on_fixed_wing);
    RUN_TEST(test_boot_loads_mission_when_configured);
    RUN_TEST(test_last_waypoint_switches_to_loiter);
    RUN_TEST(test_cross_track_sign);
    RUN_TEST(test_turn_limit_and_throttle_clamp);
    RUN_TEST(test_rth_entry_and_arrival);
    RUN_TEST(test_rth_at_least_keeps_current_above_target);
    RUN_TEST(test_rth_fixed_uses_home_plus_altitude);
    RUN_TEST(test_rth_current_mode_holds_current_altitude);
    RUN_TEST(test_rth_extra_mode_adds_altitude_to_current);
    RUN_TEST(test_rth_max_mode_tracks_the_high_water_altitude);
    RUN_TEST(test_rth_climb_first_on_climbs_before_head_home);
    RUN_TEST(test_rth_climb_first_off_heads_home_immediately);
    RUN_TEST(test_rth_climb_stage_at_least_transitions_on_home_altitude);
    RUN_TEST(test_rth_climb_stage_extra_adds_current_altitude);
    RUN_TEST(test_rth_home_altitude_applies_after_arrival);
    RUN_TEST(test_rth_home_altitude_zero_keeps_final_enroute_altitude);
    RUN_TEST(test_rth_landing_always_enters_landing_phase);
    RUN_TEST(test_rth_landing_descent_rate_ramp);
    RUN_TEST(test_rth_arrival_survives_the_per_tick_mode_call);
    RUN_TEST(test_forced_rth_inside_min_distance_lands_once);
    RUN_TEST(test_rth_landing_hands_over_to_fw_autoland);
    RUN_TEST(test_nav_owner_getters_follow_param_set);
    RUN_TEST(test_rth_landing_finished_latches_idle);
    RUN_TEST(test_rth_sanity_check_samples_at_10hz);
    RUN_TEST(test_rth_sanity_check_bypassed_with_estimated_fix);
    RUN_TEST(test_rth_sanity_abort_distance_switches_to_emergency);
    RUN_TEST(test_rth_landing_never_keeps_home_loiter);
    RUN_TEST(test_rth_landing_fs_only_waits_without_failsafe);
    RUN_TEST(test_rth_landing_fs_only_lands_during_failsafe);
    RUN_TEST(test_rth_linear_descent_interpolates_to_home_altitude);
    RUN_TEST(test_rth_pitch_override_resets_target_to_current);
    RUN_TEST(test_rth_roll_override_cancels_climb_first);
    RUN_TEST(test_invalid_fix_keeps_dead_reckoned_output);
    RUN_TEST(test_invalid_attitude_invalidates_output);
    RUN_TEST(test_gnss_loss_dead_reckons_then_emergency);
    RUN_TEST(test_position_timeout_zero_never_lands);
    RUN_TEST(test_waypoint_load_rejects_overflow);
    RUN_TEST(test_mode_transitions);
    RUN_TEST(test_emergency_fallback_runs_without_a_fix);
    RUN_TEST(test_emergency_landing_event_sequence);
    RUN_TEST(test_position_estimate_health_requires_fix_position_and_origin);
    RUN_TEST(test_arming_blocked_by_configured_nav_mode);
    RUN_TEST(test_arming_blocked_by_failsafe_rth);
    RUN_TEST(test_yaw_high_bypasses_arming_block);
    RUN_TEST(test_arming_blocker_mask_manual_mode_is_zero);
    RUN_TEST(test_arming_blocker_mask_nav_mode_without_fix);
    RUN_TEST(test_arming_blocker_mask_clears_after_recovery);
    RUN_TEST(test_arming_blocker_mask_failsafe_rth);
    RUN_TEST(test_arming_blocker_mask_yaw_bypass);
    return UNITY_END();
}
