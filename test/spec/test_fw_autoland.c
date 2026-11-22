/*
 * P10 fixed-wing autoland host tests.
 *
 * Provenance: iNav 8.0 navigation/navigation.c:102-109 (config reset
 * template), navigation.h:70-115 (approach/config/waypoint/state types) and
 * navigation.c:2270-2450 (LOITER geometry and the stage order).
 */

#include "unity.h"

#include "nav/fw_autoland.h"
#include "nav/waypoint.h"

#include <string.h>

static uint32_t s_nowMs;
static int32_t s_loiterRadiusCm;
static int32_t s_approachLengthCm;
static int32_t s_finalP2t;
static int32_t s_glideAltCm;
static int32_t s_flareAltCm;
static int32_t s_flarePitchDeg;
static int32_t s_maxTailwindCms;
static int32_t s_glidePitchDeg;

uint32_t platformMillis(void)
{
    return s_nowMs;
}

bool paramGet(const char *name, int32_t *out)
{
    if (name == NULL || out == NULL) {
        return false;
    }
    if (strcmp(name, "nav_fw_land_approach_length") == 0) {
        *out = s_approachLengthCm;
        return true;
    }
    if (strcmp(name, "nav_fw_land_final_approach_pitch2throttle_mod") == 0) {
        *out = s_finalP2t;
        return true;
    }
    if (strcmp(name, "nav_fw_land_glide_alt") == 0) {
        *out = s_glideAltCm;
        return true;
    }
    if (strcmp(name, "nav_fw_land_flare_alt") == 0) {
        *out = s_flareAltCm;
        return true;
    }
    if (strcmp(name, "nav_fw_land_flare_pitch") == 0) {
        *out = s_flarePitchDeg;
        return true;
    }
    if (strcmp(name, "nav_fw_land_max_tailwind") == 0) {
        *out = s_maxTailwindCms;
        return true;
    }
    if (strcmp(name, "nav_fw_land_glide_pitch") == 0) {
        *out = s_glidePitchDeg;
        return true;
    }
    if (strcmp(name, "nav_fw_loiter_radius") == 0) {
        *out = s_loiterRadiusCm;
        return true;
    }
    return false;
}

static void setDefaultParams(void)
{
    s_loiterRadiusCm = 7500;
    s_approachLengthCm = 35000;
    s_finalP2t = 100;
    s_glideAltCm = 200;
    s_flareAltCm = 150;
    s_flarePitchDeg = 8;
    s_maxTailwindCms = 140;
    s_glidePitchDeg = 0;
}

static void makePosition(position_t *pos, int32_t northCm, int32_t eastCm,
                         int32_t altitudeCm)
{
    memset(pos, 0, sizeof(*pos));
    pos->valid = true;
    pos->originSet = true;
    pos->northCm = northCm;
    pos->eastCm = eastCm;
    pos->altMm = altitudeCm * 10L;
}

static void setApproach(uint8_t index)
{
    navFwAutolandApproach_t approach;

    memset(&approach, 0, sizeof(approach));
    approach.approachAlt = 5000;
    approach.landAlt = 0;
    approach.isSeaLevelRef = false;
    approach.approachDirection = FW_AUTOLAND_APPROACH_DIRECTION_RIGHT;
    approach.landApproachHeading1 = 180;
    TEST_ASSERT_TRUE(fwAutolandSetApproach(index, &approach));
}

void setUp(void)
{
    s_nowMs = 0U;
    setDefaultParams();
    fwAutolandReset();
    resetFwAutolandApproach(-1);
}

void tearDown(void)
{
}

static void test_config_defaults_match_inav(void)
{
    const navFwAutolandConfig_t *config = fwAutolandConfigDefault();

    TEST_ASSERT_NOT_NULL(config);
    TEST_ASSERT_EQUAL_UINT32(35000U, config->approachLength);
    TEST_ASSERT_EQUAL_UINT16(100U, config->finalApproachPitchToThrottleMod);
    TEST_ASSERT_EQUAL_UINT16(200U, config->glideAltitude);
    TEST_ASSERT_EQUAL_UINT16(150U, config->flareAltitude);
    TEST_ASSERT_EQUAL_INT8(8, config->flarePitch);
    TEST_ASSERT_EQUAL_UINT16(140U, config->maxTailwind);
    TEST_ASSERT_EQUAL_INT8(0, config->glidePitch);
}

static void test_approach_array_defaults_to_zero_and_resets(void)
{
    navFwAutolandApproach_t approach;

    TEST_ASSERT_EQUAL_UINT32(17U, FW_AUTOLAND_APPROACH_COUNT);
    for (uint8_t i = 0; i < FW_AUTOLAND_APPROACH_COUNT; i++) {
        const navFwAutolandApproach_t *entry = fwAutolandApproach(i);

        TEST_ASSERT_NOT_NULL(entry);
        TEST_ASSERT_EQUAL_INT32(0, entry->approachAlt);
        TEST_ASSERT_EQUAL_INT32(0, entry->landAlt);
        TEST_ASSERT_EQUAL_HEX16(0, entry->landApproachHeading1);
        TEST_ASSERT_EQUAL_HEX16(0, entry->landApproachHeading2);
    }
    TEST_ASSERT_NULL(fwAutolandApproach(FW_AUTOLAND_APPROACH_COUNT));

    setApproach(FW_AUTOLAND_MISSION_APPROACH_BASE);
    TEST_ASSERT_EQUAL_INT16(180,
                            fwAutolandApproach(FW_AUTOLAND_MISSION_APPROACH_BASE)
                                ->landApproachHeading1);

    resetFwAutolandApproach((int8_t)FW_AUTOLAND_MISSION_APPROACH_BASE);
    TEST_ASSERT_EQUAL_INT16(0,
                            fwAutolandApproach(FW_AUTOLAND_MISSION_APPROACH_BASE)
                                ->landApproachHeading1);

    setApproach(0U);
    resetFwAutolandApproach(-1);
    TEST_ASSERT_EQUAL_INT16(0,
                            fwAutolandApproach(0U)->landApproachHeading1);
    memset(&approach, 0, sizeof(approach));
    TEST_ASSERT_FALSE(fwAutolandSetApproach(FW_AUTOLAND_APPROACH_COUNT,
                                            &approach));
    TEST_ASSERT_FALSE(fwAutolandSetApproach(0U, NULL));
}

static void test_config_reload_maps_the_global_parameters(void)
{
    const navFwAutolandConfig_t *config;

    s_approachLengthCm = 42000;
    s_finalP2t = 150;
    s_glideAltCm = 300;
    s_flareAltCm = 250;
    s_flarePitchDeg = -3;
    s_maxTailwindCms = 200;
    s_glidePitchDeg = -5;
    fwAutolandConfigReload();
    config = fwAutolandConfig();

    TEST_ASSERT_EQUAL_UINT32(42000U, config->approachLength);
    TEST_ASSERT_EQUAL_UINT16(150U, config->finalApproachPitchToThrottleMod);
    TEST_ASSERT_EQUAL_UINT16(300U, config->glideAltitude);
    TEST_ASSERT_EQUAL_UINT16(250U, config->flareAltitude);
    TEST_ASSERT_EQUAL_INT8(-3, config->flarePitch);
    TEST_ASSERT_EQUAL_UINT16(200U, config->maxTailwind);
    TEST_ASSERT_EQUAL_INT8(-5, config->glidePitch);
}

static void test_fsm_reaches_stages_in_inav_order(void)
{
    position_t pos;
    fwAutolandOutput_t output;
    int32_t north;
    int32_t east;
    int32_t altitude;

    setApproach(FW_AUTOLAND_MISSION_APPROACH_BASE);
    makePosition(&pos, 0, 0, 5000);
    s_nowMs = 0U;
    fwAutolandStart(0, 0, 0, FW_AUTOLAND_MISSION_APPROACH_BASE, 0, 5000,
                    s_nowMs);

    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_STAGE_CLIMB_TO_LOITER,
                          fwAutolandStage());
    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_STAGE_LOITER,
                          fwAutolandUpdate(&pos, false, 0, 0, s_nowMs, false,
                                           15U, &output));
    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_STATE_LOITER, output.subState);
    TEST_ASSERT_EQUAL_INT32(5000, output.targetAltCm);

    s_nowMs = 30000U;
    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_STAGE_APPROACH,
                          fwAutolandUpdate(&pos, true, 0, 0, s_nowMs, false,
                                           15U, &output));
    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_STATE_DOWNWIND, output.subState);
    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_WP_TURN, output.currentWaypoint);
    TEST_ASSERT_EQUAL_INT32(18000, output.landingDirectionCdeg);

    TEST_ASSERT_TRUE(fwAutolandWaypointPosition(FW_AUTOLAND_WP_LAND, &north,
                                                &east, &altitude));
    TEST_ASSERT_INT32_WITHIN(20, -35000, north);
    TEST_ASSERT_EQUAL_INT32(0, east);
    TEST_ASSERT_INT32_WITHIN(20, -3332, altitude);

    TEST_ASSERT_TRUE(fwAutolandWaypointPosition(
        FW_AUTOLAND_WP_FINAL_APPROACH, &north, &east, &altitude));
    TEST_ASSERT_INT32_WITHIN(20, 35000, north);
    TEST_ASSERT_EQUAL_INT32(0, east);
    TEST_ASSERT_INT32_WITHIN(20, 3332, altitude);

    TEST_ASSERT_TRUE(fwAutolandWaypointPosition(FW_AUTOLAND_WP_TURN, &north,
                                                &east, &altitude));
    TEST_ASSERT_INT32_WITHIN(20, 35000, north);
    TEST_ASSERT_INT32_WITHIN(20, -30000, east);
    TEST_ASSERT_INT32_WITHIN(20, 5000, altitude);

    makePosition(&pos, 35000, -30000, 5000);
    s_nowMs = 30010U;
    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_STAGE_APPROACH,
                          fwAutolandUpdate(&pos, true, 0, 0, s_nowMs, false,
                                           15U, &output));
    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_STATE_BASE_LEG, output.subState);
    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_WP_FINAL_APPROACH,
                          output.currentWaypoint);

    makePosition(&pos, 35000, 0, 3333);
    s_nowMs = 30020U;
    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_STAGE_APPROACH,
                          fwAutolandUpdate(&pos, true, 0, 0, s_nowMs, false,
                                           15U, &output));
    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_STATE_FINAL_APPROACH, output.subState);
    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_WP_LAND, output.currentWaypoint);

    makePosition(&pos, 0, 0, 200);
    s_nowMs = 30030U;
    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_STAGE_GLIDE,
                          fwAutolandUpdate(&pos, true, 0, 0, s_nowMs, false,
                                           15U, &output));
    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_STATE_GLIDE, output.subState);
    TEST_ASSERT_TRUE(output.havePitchOverride);
    TEST_ASSERT_FALSE(output.landThrottle);
    TEST_ASSERT_TRUE(output.throttleIdle);

    makePosition(&pos, 0, 0, 150);
    s_nowMs = 30040U;
    /* iNav navigation.c:2526-2529: no hardware rangefinder, so GLIDE never
     * switches to FLARE; the glide continues until landing is detected. */
    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_STAGE_GLIDE,
                          fwAutolandUpdate(&pos, true, 0, 0, s_nowMs, false,
                                           15U, &output));
    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_STATE_GLIDE, output.subState);
    TEST_ASSERT_TRUE(output.throttleIdle);
    s_nowMs = 30050U;
    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_STAGE_GLIDE,
                          fwAutolandUpdate(&pos, true, 0, 0, s_nowMs, false,
                                           15U, &output));
    TEST_ASSERT_TRUE(output.havePitchOverride);

    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_STAGE_FINISHED,
                          fwAutolandUpdate(&pos, true, 0, 0, s_nowMs, true,
                                           15U, &output));
    TEST_ASSERT_FALSE(output.active);
    TEST_ASSERT_TRUE(output.throttleIdle);
}

static void test_loiter_timer_starts_at_the_climb_stage(void)
{
    position_t pos;
    fwAutolandOutput_t output;

    setApproach(FW_AUTOLAND_MISSION_APPROACH_BASE);
    makePosition(&pos, 0, 0, 4500);
    fwAutolandStart(0, 0, 0, FW_AUTOLAND_MISSION_APPROACH_BASE, 0, 5000, 0U);
    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_STAGE_CLIMB_TO_LOITER,
                          fwAutolandUpdate(&pos, true, 0, 0, 0U, false, 15U,
                                           &output));

    makePosition(&pos, 0, 0, 4800);
    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_STAGE_CLIMB_TO_LOITER,
                          fwAutolandUpdate(&pos, true, 0, 0, 6000U, false,
                                           15U, &output));

    makePosition(&pos, 0, 0, 5000);
    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_STAGE_LOITER,
                          fwAutolandUpdate(&pos, true, 0, 0, 10000U, false,
                                           15U, &output));

    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_STAGE_LOITER,
                          fwAutolandUpdate(&pos, true, 0, 0, 29999U, false,
                                           15U, &output));
    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_STAGE_APPROACH,
                          fwAutolandUpdate(&pos, true, 0, 0, 30000U, false,
                                           15U, &output));
}

static void test_waypoint_write_preserves_the_approach_config(void)
{
    waypoint_t waypoint;
    waypoint_t list[2];

    setApproach(FW_AUTOLAND_MISSION_APPROACH_BASE);
    memset(&waypoint, 0, sizeof(waypoint));
    waypoint.action = NAV_WP_ACTION_LAND;
    TEST_ASSERT_TRUE(waypointSet(1U, &waypoint));
    TEST_ASSERT_EQUAL_INT16(180,
                            fwAutolandApproach(FW_AUTOLAND_MISSION_APPROACH_BASE)
                                ->landApproachHeading1);

    setApproach(FW_AUTOLAND_MISSION_APPROACH_BASE);
    memset(list, 0, sizeof(list));
    list[0].action = NAV_WP_ACTION_LAND;
    list[1].action = NAV_WP_ACTION_LAND;
    list[1].flag = NAV_WP_FLAG_LAST;
    TEST_ASSERT_TRUE(waypointLoad(list, 2U));
    TEST_ASSERT_EQUAL_INT16(180,
                            fwAutolandApproach(FW_AUTOLAND_MISSION_APPROACH_BASE)
                                ->landApproachHeading1);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_config_defaults_match_inav);
    RUN_TEST(test_approach_array_defaults_to_zero_and_resets);
    RUN_TEST(test_config_reload_maps_the_global_parameters);
    RUN_TEST(test_fsm_reaches_stages_in_inav_order);
    RUN_TEST(test_loiter_timer_starts_at_the_climb_stage);
    RUN_TEST(test_waypoint_write_preserves_the_approach_config);
    return UNITY_END();
}
