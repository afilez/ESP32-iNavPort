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
static int32_t s_ownerFinalP2t;

typedef struct {
    const char *name;
    int32_t value;
    int32_t defaultValue;
    void *field;
    uint8_t width;
} testParam_t;

static testParam_t s_params[] = {
    {"nav_fw_land_approach_length", 35000, 35000, NULL, 4},
    {"nav_fw_land_glide_alt", 200, 200, NULL, 2},
    {"nav_fw_land_flare_alt", 150, 150, NULL, 2},
    {"nav_fw_land_flare_pitch", 8, 8, NULL, 4},
    {"nav_fw_land_max_tailwind", 140, 140, NULL, 2},
    {"nav_fw_land_glide_pitch", 0, 0, NULL, 4},
};

static uint32_t s_tableGeneration;
static uint32_t s_paramGetCalls;
static uint32_t s_bindCalls;

uint32_t platformMillis(void)
{
    return s_nowMs;
}

static testParam_t *findParam(const char *name)
{
    size_t i;

    if (name == NULL) {
        return NULL;
    }
    for (i = 0U; i < sizeof(s_params) / sizeof(s_params[0]); i++) {
        if (strcmp(name, s_params[i].name) == 0) {
            return &s_params[i];
        }
    }
    return NULL;
}

static void writeField(void *field, uint8_t width, int32_t value)
{
    if (width == 1U) {
        *(uint8_t *)field = (uint8_t)value;
    } else if (width == 2U) {
        *(uint16_t *)field = (uint16_t)value;
    } else {
        *(int32_t *)field = value;
    }
}

bool paramBind(const char *name, void *field)
{
    testParam_t *p = findParam(name);

    ++s_bindCalls;
    if (p == NULL || field == NULL) {
        return false;
    }
    p->field = field;
    writeField(field, p->width, p->value);
    return true;
}

bool paramGet(const char *name, int32_t *out)
{
    testParam_t *p = findParam(name);

    ++s_paramGetCalls;
    if (p == NULL || out == NULL) {
        return false;
    }
    *out = p->value;
    return true;
}

uint32_t paramTableGeneration(void)
{
    return s_tableGeneration;
}

static void setParam(const char *name, int32_t value)
{
    testParam_t *p = findParam(name);

    if (p == NULL) {
        return;
    }
    p->value = value;
    if (p->field != NULL) {
        writeField(p->field, p->width, value);
    }
}

/* The full firmware binds this parameter in fw_throttle.c. */
uint16_t fwThrottleFinalApproachPitch2ThrottleMod(void)
{
    return (uint16_t)s_ownerFinalP2t;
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
    size_t i;

    s_nowMs = 0U;
    s_ownerFinalP2t = 100;
    for (i = 0U; i < sizeof(s_params) / sizeof(s_params[0]); i++) {
        s_params[i].field = NULL;
        s_params[i].value = s_params[i].defaultValue;
    }
    ++s_tableGeneration;
    s_paramGetCalls = 0U;
    s_bindCalls = 0U;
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

    setParam("nav_fw_land_approach_length", 42000);
    s_ownerFinalP2t = 150;
    setParam("nav_fw_land_glide_alt", 300);
    setParam("nav_fw_land_flare_alt", 250);
    setParam("nav_fw_land_flare_pitch", -3);
    setParam("nav_fw_land_max_tailwind", 200);
    setParam("nav_fw_land_glide_pitch", -5);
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

static void test_param_set_updates_config_and_update_has_no_param_get(void)
{
    position_t pos;
    fwAutolandOutput_t output;

    setParam("nav_fw_land_glide_alt", 250);
    setApproach(FW_AUTOLAND_MISSION_APPROACH_BASE);
    makePosition(&pos, 0, 0, 5000);
    fwAutolandStart(0, 0, 0, FW_AUTOLAND_MISSION_APPROACH_BASE, 0, 5000, 0U);
    TEST_ASSERT_EQUAL_UINT16(250U, fwAutolandConfig()->glideAltitude);

    setParam("nav_fw_land_glide_alt", 320);
    TEST_ASSERT_EQUAL_UINT16(320U, fwAutolandConfig()->glideAltitude);

    s_paramGetCalls = 0U;
    s_bindCalls = 0U;
    (void)fwAutolandUpdate(&pos, false, 0, 0, 0U, false, 15U, &output);
    (void)fwAutolandUpdate(&pos, false, 0, 0, 100U, false, 15U, &output);
    TEST_ASSERT_EQUAL_UINT32(0U, s_paramGetCalls);
    TEST_ASSERT_EQUAL_UINT32(0U, s_bindCalls);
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
    RUN_TEST(test_param_set_updates_config_and_update_has_no_param_get);
    RUN_TEST(test_fsm_reaches_stages_in_inav_order);
    RUN_TEST(test_loiter_timer_starts_at_the_climb_stage);
    RUN_TEST(test_waypoint_write_preserves_the_approach_config);
    return UNITY_END();
}
