/*
 * T3 - scenario definitions.
 *
 * File names are relative to SIL_SCENARIO_DIR. The generated logs are
 * deterministic (fixed seed, fixed dt).
 */
#include "sil_scenarios.h"

#include <string.h>

#ifndef SIL_SCENARIO_DIR
#define SIL_SCENARIO_DIR "test/sil/scenarios"
#endif

#define SIL_PATH(name, kind) SIL_SCENARIO_DIR "/" name "." kind ".csv"

/* E7 coordinates relative to the scenario origin at (0, 0); alt in cm. */
static const waypoint_t s_gnssTrackWaypoints[] = {
    { .lat = 4497, .lon = 0, .alt = 0,
      .action = NAV_WP_ACTION_WAYPOINT, .flag = NAV_WP_FLAG_LAST }
};

static const waypoint_t s_nav1kmWaypoints[] = {
    { .lat = 89932, .lon = 0, .alt = 0,
      .action = NAV_WP_ACTION_WAYPOINT, .flag = NAV_WP_FLAG_LAST }
};

static const waypoint_t s_nav4wpWaypoints[] = {
    { .lat = 179864, .lon = 0, .alt = 0,
      .action = NAV_WP_ACTION_WAYPOINT, .flag = 0 },
    { .lat = 179864, .lon = 179870, .alt = 0,
      .action = NAV_WP_ACTION_WAYPOINT, .flag = 0 },
    { .lat = 0, .lon = 179870, .alt = 0,
      .action = NAV_WP_ACTION_WAYPOINT, .flag = 0 },
    { .lat = 0, .lon = 0, .alt = 0,
      .action = NAV_WP_ACTION_WAYPOINT, .flag = NAV_WP_FLAG_LAST }
};

static const waypoint_t s_closedLoopWaypoints[] = {
    { .lat = 26980, .lon = 0, .alt = 0,
      .action = NAV_WP_ACTION_WAYPOINT, .flag = NAV_WP_FLAG_LAST }
};

static const waypoint_t s_navAutolandWaypoints[] = {
    { .lat = 0, .lon = 0, .alt = 0,
      .action = NAV_WP_ACTION_LAND, .flag = NAV_WP_FLAG_LAST }
};

static const silScenarioEntry_t s_scenarios[] = {
    {
        { "manual_no_imu", 2400U,
          SIL_PATH("manual_no_imu", "imu"),
          SIL_PATH("manual_no_imu", "gnss"),
          SIL_PATH("manual_no_imu", "rc"),
          0U, NULL, 0, false, false, true },
        true, SIL_FAIL_NONE
    },
    {
        { "level_hover", 3000U,
          SIL_PATH("level_hover", "imu"),
          SIL_PATH("level_hover", "gnss"),
          SIL_PATH("level_hover", "rc"),
          0U, NULL, 0, false, false },
        true, SIL_FAIL_NONE
    },
    {
        { "rc_step", 3000U,
          SIL_PATH("rc_step", "imu"),
          SIL_PATH("rc_step", "gnss"),
          SIL_PATH("rc_step", "rc"),
          0U, NULL, 0, false, false },
        true, SIL_FAIL_NONE
    },
    {
        { "imu_tilt", 3000U,
          SIL_PATH("imu_tilt", "imu"),
          SIL_PATH("imu_tilt", "gnss"),
          SIL_PATH("imu_tilt", "rc"),
          0U, NULL, 0, false, false },
        true, SIL_FAIL_NONE
    },
    {
        { "gnss_track", 4600U,
          SIL_PATH("gnss_track", "imu"),
          SIL_PATH("gnss_track", "gnss"),
          SIL_PATH("gnss_track", "rc"),
          1U, s_gnssTrackWaypoints, 0, false, false },
        true, SIL_FAIL_NONE
    },
    {
        { "failsafe_drop", 2500U,
          SIL_PATH("failsafe_drop", "imu"),
          SIL_PATH("failsafe_drop", "gnss"),
          SIL_PATH("failsafe_drop", "rc"),
          0U, NULL, 0, false, false },
        true, SIL_FAIL_NONE
    },
    {
        { "baro_step", 3000U,
          SIL_PATH("baro_step", "imu"),
          SIL_PATH("baro_step", "gnss"),
          SIL_PATH("baro_step", "rc"),
          0U, NULL, 0, false, false },
        true, SIL_FAIL_NONE
    },
    {
        { "rth_return", 5000U,
          SIL_PATH("rth_return", "imu"),
          SIL_PATH("rth_return", "gnss"),
          SIL_PATH("rth_return", "rc"),
          0U, NULL, 0, false, false },
        true, SIL_FAIL_NONE
    },
    {
        { "service_fault", 1500U,
          SIL_PATH("service_fault", "imu"),
          SIL_PATH("service_fault", "gnss"),
          SIL_PATH("service_fault", "rc"),
          0U, NULL, 0, false, false },
        false, SIL_FAIL_ATTITUDE_SERVICE
    },
    {
        { "threshold_offset", 2000U,
          SIL_PATH("threshold_offset", "imu"),
          SIL_PATH("threshold_offset", "gnss"),
          SIL_PATH("threshold_offset", "rc"),
          0U, NULL, 0, false, false },
        false, SIL_FAIL_PEAK_ATTITUDE
    },
    {
        { "axis_steps", 18500U,
          SIL_PATH("axis_steps", "imu"),
          SIL_PATH("axis_steps", "gnss"),
          SIL_PATH("axis_steps", "rc"),
          0U, NULL, 0, false, true, false, true, SIL_MODE_REPLAY, false,
          true },
        true, SIL_FAIL_NONE
    },
    {
        { "nav_1km", 24800U,
          SIL_PATH("nav_1km", "imu"),
          SIL_PATH("nav_1km", "gnss"),
          SIL_PATH("nav_1km", "rc"),
          1U, s_nav1kmWaypoints, 200, false, false },
        true, SIL_FAIL_NONE
    },
    {
        { "nav_4wp_2km", 199800U,
          SIL_PATH("nav_4wp_2km", "imu"),
          SIL_PATH("nav_4wp_2km", "gnss"),
          SIL_PATH("nav_4wp_2km", "rc"),
          4U, s_nav4wpWaypoints, 1000, true, false },
        true, SIL_FAIL_NONE
    },
    {
        { "angle_step", 9000U,
          NULL,
          SIL_PATH("angle_step", "gnss"),
          SIL_PATH("angle_step", "rc"),
          0U, NULL, 0, false, false, false, false,
          SIL_MODE_CLOSED_LOOP, true },
        true, SIL_FAIL_NONE
    },
    {
        { "closed_loop_nav", 40000U,
          NULL,
          SIL_PATH("closed_loop_nav", "gnss"),
          SIL_PATH("closed_loop_nav", "rc"),
          1U, s_closedLoopWaypoints, 0, true, false, false, false,
          SIL_MODE_CLOSED_LOOP, false, false, 1500U },
        true, SIL_FAIL_NONE
    },
    {
        { "nav_autoland", 140000U,
          NULL,
          SIL_PATH("nav_autoland", "gnss"),
          SIL_PATH("closed_loop_nav", "rc"),
          1U, s_navAutolandWaypoints, 0, false, false, false, false,
          SIL_MODE_CLOSED_LOOP, false, false, 0U, true },
        true, SIL_FAIL_NONE
    },
    {
        /* G5: the geozone action's internal SEND_TO phase, exercised through
         * navSendToActivate() on the nav_1km inputs (40 m/s northbound, a
         * 20 m target, so arrival lands inside the 12 s window). */
        { .name = "geozone_send_to",
          .durationMs = 12000U,
          .imuFile = SIL_PATH("nav_1km", "imu"),
          .gnssFile = SIL_PATH("nav_1km", "gnss"),
          .rcFile = SIL_PATH("nav_1km", "rc"),
          .requireSendToPhase = true },
        true, SIL_FAIL_NONE
    },
    {
        { "nav_emergency", 70000U,
          NULL,
          SIL_PATH("nav_emergency", "gnss"),
          SIL_PATH("nav_emergency", "rc"),
          0U, NULL, 0, false, false, false, false,
          SIL_MODE_CLOSED_LOOP, false, false, 0U, false, true },
        true, SIL_FAIL_NONE
    }
};

const silScenarioEntry_t *silScenarioTable(size_t *count)
{
    if (count != NULL) {
        *count = sizeof(s_scenarios) / sizeof(s_scenarios[0]);
    }
    return s_scenarios;
}

const silScenarioEntry_t *silScenarioFind(const char *name)
{
    if (name == NULL) {
        return NULL;
    }
    for (size_t i = 0; i < sizeof(s_scenarios) / sizeof(s_scenarios[0]); i++) {
        if (strcmp(s_scenarios[i].scenario.name, name) == 0) {
            return &s_scenarios[i];
        }
    }
    return NULL;
}
