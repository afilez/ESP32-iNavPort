/*
 * N4 waypoint math and list host tests.
 *
 * Contract: docs/fc/components/n4-waypoint.md section 7.
 *
 * Waypoints carry iNav's geodetic model (degrees x 1e7, altitude in cm);
 * the math projects them onto the local tangent plane around the captured
 * position origin.  The E7 literals below are the exact encodings of the
 * local-centimetre fixtures at the equator, so the numeric expectations
 * stay in centimetres.
 */

#include "unity.h"

#include "nav/position.h"
#include "nav/waypoint.h"

#include <string.h>

uint32_t platformMillis(void)
{
    return 0U;
}

static void setOrigin(int32_t latE7, int32_t lonE7)
{
    gnssFix_t origin;

    memset(&origin, 0, sizeof(origin));
    origin.latE7 = latE7;
    origin.lonE7 = lonE7;
    origin.fixType = 3U;
    origin.valid = true;
    positionInit(&origin);
}

static position_t makePosition(int32_t northCm, int32_t eastCm)
{
    position_t pos;

    memset(&pos, 0, sizeof(pos));
    pos.northCm = northCm;
    pos.eastCm = eastCm;
    pos.valid = true;
    return pos;
}

static waypoint_t makeWaypoint(int32_t latE7, int32_t lonE7)
{
    waypoint_t wp;

    memset(&wp, 0, sizeof(wp));
    wp.lat = latE7;
    wp.lon = lonE7;
    wp.action = NAV_WP_ACTION_WAYPOINT;
    return wp;
}

void setUp(void)
{
    waypointInit();
    setOrigin(0, 0);
}

void tearDown(void)
{
}

static void test_load_and_clear_list(void)
{
    const waypoint_t list[3] = {
        makeWaypoint(0, 0),
        makeWaypoint(0, 899),   /* 1000 cm east */
        makeWaypoint(899, 899), /* 1000 cm north/east */
    };

    TEST_ASSERT_TRUE(waypointLoad(list, 3U));
    TEST_ASSERT_EQUAL_UINT16(3U, waypointCount());
    TEST_ASSERT_EQUAL_UINT16(1U, waypointActiveIndex());
    TEST_ASSERT_FALSE(waypointHolding());
    TEST_ASSERT_NOT_NULL(waypointActive());
    TEST_ASSERT_EQUAL_INT32(0, waypointActive()->lat);

    waypointClear();
    TEST_ASSERT_EQUAL_UINT16(0U, waypointCount());
    TEST_ASSERT_EQUAL_UINT16(0U, waypointActiveIndex());
    TEST_ASSERT_FALSE(waypointHolding());
    TEST_ASSERT_NULL(waypointActive());
}

static void test_activation_selects_waypoint(void)
{
    const waypoint_t list[3] = {
        makeWaypoint(0, 0),
        makeWaypoint(0, 899),
        makeWaypoint(899, 899),
    };

    TEST_ASSERT_TRUE(waypointLoad(list, 3U));
    TEST_ASSERT_TRUE(waypointActivate(3U));
    TEST_ASSERT_EQUAL_UINT16(3U, waypointActiveIndex());
    TEST_ASSERT_EQUAL_INT32(899, waypointActive()->lat);
    TEST_ASSERT_EQUAL_INT32(899, waypointActive()->lon);

    TEST_ASSERT_FALSE(waypointActivate(4U));
    TEST_ASSERT_FALSE(waypointActivate(0U));
    TEST_ASSERT_EQUAL_UINT16(3U, waypointActiveIndex());
}

static void test_arrival_radius_boundary(void)
{
    position_t pos = makePosition(1000, 0);
    waypoint_t wp = makeWaypoint(0, 0);

    TEST_ASSERT_EQUAL_INT32(1000, waypointDistanceCm(&pos, &wp));
    TEST_ASSERT_TRUE(waypointReached(&pos, &wp, 10U));
    TEST_ASSERT_FALSE(waypointReached(&pos, &wp, 9U));

    pos.northCm = 0;
    TEST_ASSERT_TRUE(waypointReached(&pos, &wp, 0U));
}

static void test_passed_by_bearing_outside_radius(void)
{
    position_t pos = makePosition(-1000, 100);
    waypoint_t wp = makeWaypoint(0, 0);

    TEST_ASSERT_FALSE(waypointReachedPassedBy(&pos, &wp, 0, 0, true));

    pos = makePosition(1000, 0);
    TEST_ASSERT_EQUAL_INT32(1000, waypointDistanceCm(&pos, &wp));
    TEST_ASSERT_TRUE(waypointReachedPassedBy(&pos, &wp, 0, 0, true));
    TEST_ASSERT_FALSE(waypointReachedPassedBy(&pos, &wp, 0, 0, false));
    TEST_ASSERT_TRUE(waypointReachedPassedBy(&pos, &wp, 1000, 0, false));
}

static void test_advance_order(void)
{
    const waypoint_t list[3] = {
        makeWaypoint(0, 0),
        makeWaypoint(0, 899),
        makeWaypoint(899, 899),
    };
    position_t pos = makePosition(0, 0);

    TEST_ASSERT_TRUE(waypointLoad(list, 3U));
    TEST_ASSERT_TRUE(waypointAdvance(&pos, 1U));
    TEST_ASSERT_EQUAL_UINT16(2U, waypointActiveIndex());
    TEST_ASSERT_FALSE(waypointHolding());

    pos = makePosition(0, 1000);
    TEST_ASSERT_TRUE(waypointAdvance(&pos, 1U));
    TEST_ASSERT_EQUAL_UINT16(3U, waypointActiveIndex());
    TEST_ASSERT_FALSE(waypointHolding());

    pos = makePosition(1000, 1000);
    TEST_ASSERT_TRUE(waypointAdvance(&pos, 1U));
    TEST_ASSERT_EQUAL_UINT16(3U, waypointActiveIndex());
    TEST_ASSERT_TRUE(waypointHolding());

    TEST_ASSERT_TRUE(waypointAdvance(&pos, 1U));
    TEST_ASSERT_EQUAL_UINT16(3U, waypointActiveIndex());
    TEST_ASSERT_TRUE(waypointHolding());
}

static void test_last_waypoint_holds_only_after_arrival(void)
{
    const waypoint_t list[2] = {
        makeWaypoint(0, 0),
        makeWaypoint(899, 0),
    };
    position_t pos = makePosition(0, 0);

    TEST_ASSERT_TRUE(waypointLoad(list, 2U));
    TEST_ASSERT_TRUE(waypointActivate(2U));
    TEST_ASSERT_FALSE(waypointHolding());
    TEST_ASSERT_FALSE(waypointAdvance(&pos, 1U));
    TEST_ASSERT_EQUAL_UINT16(2U, waypointActiveIndex());
    TEST_ASSERT_FALSE(waypointHolding());

    pos = makePosition(1000, 0);
    TEST_ASSERT_TRUE(waypointAdvance(&pos, 0U));
    TEST_ASSERT_EQUAL_UINT16(2U, waypointActiveIndex());
    TEST_ASSERT_TRUE(waypointHolding());
}

static void test_bearing_cardinal_directions(void)
{
    position_t pos = makePosition(0, 0);
    waypoint_t north = makeWaypoint(899, 0);
    waypoint_t east = makeWaypoint(0, 899);
    waypoint_t south = makeWaypoint(-899, 0);
    waypoint_t west = makeWaypoint(0, -899);
    waypoint_t northWest = makeWaypoint(899, -899);

    TEST_ASSERT_EQUAL_INT32(0, waypointBearingCdeg(&pos, &north));
    TEST_ASSERT_EQUAL_INT32(9000, waypointBearingCdeg(&pos, &east));
    TEST_ASSERT_EQUAL_INT32(18000, waypointBearingCdeg(&pos, &south));
    TEST_ASSERT_EQUAL_INT32(27000, waypointBearingCdeg(&pos, &west));
    TEST_ASSERT_INT_WITHIN(50, 31500, waypointBearingCdeg(&pos, &northWest));
}

static void test_bearing_is_normalised(void)
{
    position_t pos = makePosition(0, 0);
    waypoint_t pair[4] = {
        makeWaypoint(-899, -899),
        makeWaypoint(899, -899),
        makeWaypoint(-899, 899),
        makeWaypoint(450, 450),
    };
    unsigned int i;

    for (i = 0; i < 4U; i++) {
        int32_t bearing = waypointBearingCdeg(&pos, &pair[i]);

        TEST_ASSERT_TRUE(bearing >= 0);
        TEST_ASSERT_TRUE(bearing < 36000);
    }
    TEST_ASSERT_INT_WITHIN(50, 22500, waypointBearingCdeg(&pos, &pair[0]));
    TEST_ASSERT_INT_WITHIN(50, 31500, waypointBearingCdeg(&pos, &pair[1]));
    TEST_ASSERT_INT_WITHIN(50, 13500, waypointBearingCdeg(&pos, &pair[2]));
    TEST_ASSERT_INT_WITHIN(50, 4500, waypointBearingCdeg(&pos, &pair[3]));
}

static void test_distance_one_kilometre_and_diagonal(void)
{
    position_t pos = makePosition(0, 0);
    waypoint_t north = makeWaypoint(89932, 0);   /* 100000 cm north */
    waypoint_t east = makeWaypoint(0, 89935);    /* 100000 cm east */
    waypoint_t diagonal = makeWaypoint(270, 360); /* 300/400 cm */
    waypoint_t same = makeWaypoint(0, 0);

    TEST_ASSERT_EQUAL_INT32(100000, waypointDistanceCm(&pos, &north));
    TEST_ASSERT_EQUAL_INT32(100000, waypointDistanceCm(&pos, &east));
    TEST_ASSERT_EQUAL_INT32(500, waypointDistanceCm(&pos, &diagonal));
    TEST_ASSERT_EQUAL_INT32(0, waypointDistanceCm(&pos, &same));
}

static void test_cross_track_sign_and_zero_length_leg(void)
{
    position_t right = makePosition(500, 100);
    position_t left = makePosition(500, -100);
    position_t off = makePosition(300, 400);
    position_t origin = makePosition(0, 0);
    waypoint_t from = makeWaypoint(0, 0);
    waypoint_t to = makeWaypoint(899, 0); /* 1000 cm north */

    TEST_ASSERT_EQUAL_INT32(100, waypointCrossTrackCm(&right, &from, &to));
    TEST_ASSERT_EQUAL_INT32(-100, waypointCrossTrackCm(&left, &from, &to));
    TEST_ASSERT_EQUAL_INT32(0, waypointCrossTrackCm(&origin, &from, &to));

    TEST_ASSERT_EQUAL_INT32(500, waypointCrossTrackCm(&off, &from, &from));
}

static void test_identical_waypoint(void)
{
    position_t pos = makePosition(123, 456);
    waypoint_t wp = makeWaypoint(111, 410); /* 123/456 cm */

    TEST_ASSERT_EQUAL_INT32(0, waypointBearingCdeg(&pos, &wp));
    TEST_ASSERT_EQUAL_INT32(0, waypointDistanceCm(&pos, &wp));
    TEST_ASSERT_TRUE(waypointReached(&pos, &wp, 0U));
}

static void test_projection_is_relative_to_the_captured_origin(void)
{
    position_t pos = makePosition(0, 0);
    waypoint_t wp;

    setOrigin(480000000, 110000000);
    wp = makeWaypoint(480000899, 110000000); /* origin + 1000 cm north */
    TEST_ASSERT_EQUAL_INT32(1000, waypointDistanceCm(&pos, &wp));
    TEST_ASSERT_EQUAL_INT32(0, waypointBearingCdeg(&pos, &wp));
}

static void test_capacity_overflow_rejected(void)
{
    waypoint_t list[NAV_MAX_WAYPOINTS + 1];
    const waypoint_t first[2] = {
        makeWaypoint(10, 20),   /* 11/22 cm */
        makeWaypoint(30, 40),   /* 33/44 cm */
    };
    unsigned int i;

    for (i = 0; i < NAV_MAX_WAYPOINTS + 1U; i++) {
        list[i] = makeWaypoint((int32_t)i, (int32_t)(i * 2U));
    }

    TEST_ASSERT_EQUAL_UINT16(15U, NAV_MAX_WAYPOINTS);
    TEST_ASSERT_TRUE(waypointLoad(first, 2U));
    TEST_ASSERT_TRUE(waypointActivate(2U));
    TEST_ASSERT_FALSE(waypointLoad(list, NAV_MAX_WAYPOINTS + 1U));
    TEST_ASSERT_EQUAL_UINT16(2U, waypointCount());
    TEST_ASSERT_EQUAL_UINT16(2U, waypointActiveIndex());
    TEST_ASSERT_EQUAL_INT32(30, waypointActive()->lat);

    TEST_ASSERT_FALSE(waypointLoad(NULL, 1U));
    TEST_ASSERT_EQUAL_UINT16(2U, waypointCount());
}

static void test_fifteen_waypoints_round_trip(void)
{
    waypoint_t list[NAV_MAX_WAYPOINTS];
    unsigned int i;

    for (i = 0; i < NAV_MAX_WAYPOINTS; i++) {
        list[i] = makeWaypoint((int32_t)(100 + i * 10),
                               (int32_t)(200 + i * 20));
        list[i].alt = (int32_t)(300 + i);
        list[i].p1 = (int16_t)i;
        list[i].p2 = (int16_t)(i + 1);
        list[i].p3 = (int16_t)(i + 2);
        list[i].flag = (uint8_t)(i == NAV_MAX_WAYPOINTS - 1U
                                     ? NAV_WP_FLAG_LAST
                                     : 0U);
    }

    TEST_ASSERT_TRUE(waypointLoad(list, NAV_MAX_WAYPOINTS));
    TEST_ASSERT_EQUAL_UINT16(NAV_MAX_WAYPOINTS, waypointCount());
    TEST_ASSERT_EQUAL_UINT16(1U, waypointActiveIndex());

    for (i = 0; i < NAV_MAX_WAYPOINTS; i++) {
        waypoint_t got;

        TEST_ASSERT_TRUE(waypointGet((uint16_t)(i + 1U), &got));
        TEST_ASSERT_EQUAL_INT32(list[i].lat, got.lat);
        TEST_ASSERT_EQUAL_INT32(list[i].lon, got.lon);
        TEST_ASSERT_EQUAL_INT32(list[i].alt, got.alt);
        TEST_ASSERT_EQUAL_INT16(list[i].p1, got.p1);
        TEST_ASSERT_EQUAL_INT16(list[i].p2, got.p2);
        TEST_ASSERT_EQUAL_INT16(list[i].p3, got.p3);
        TEST_ASSERT_EQUAL_UINT8(list[i].action, got.action);
        TEST_ASSERT_EQUAL_UINT8(list[i].flag, got.flag);
    }
    TEST_ASSERT_EQUAL_UINT8(NAV_WP_FLAG_LAST, list[NAV_MAX_WAYPOINTS - 1U].flag);
}

static void test_home_is_waypoint_zero(void)
{
    const waypoint_t list[2] = {
        makeWaypoint(899, 0),
        makeWaypoint(1799, 0),
    };
    waypoint_t home;
    waypoint_t out;

    TEST_ASSERT_TRUE(waypointGet(0U, &home));
    TEST_ASSERT_EQUAL_UINT8(NAV_WP_ACTION_WAYPOINT, home.action);
    TEST_ASSERT_EQUAL_UINT8(NAV_WP_FLAG_HOME, home.flag);
    TEST_ASSERT_EQUAL_INT32(0, home.lat);
    TEST_ASSERT_EQUAL_INT32(0, home.lon);
    TEST_ASSERT_EQUAL_INT32(0, home.alt);

    TEST_ASSERT_TRUE(waypointLoad(list, 2U));
    TEST_ASSERT_TRUE(waypointGet(0U, &home));
    TEST_ASSERT_EQUAL_UINT8(NAV_WP_FLAG_HOME, home.flag);
    TEST_ASSERT_FALSE(waypointGet(3U, &out));
    TEST_ASSERT_FALSE(waypointGet(1U, NULL));
}

static void test_last_flag_survives_on_the_last_mission_point(void)
{
    waypoint_t list[2] = {
        makeWaypoint(899, 0),
        makeWaypoint(1799, 0),
    };
    waypoint_t got;

    list[1].flag = NAV_WP_FLAG_LAST;

    TEST_ASSERT_TRUE(waypointLoad(list, 2U));
    TEST_ASSERT_TRUE(waypointGet(1U, &got));
    TEST_ASSERT_EQUAL_UINT8(0U, got.flag);
    TEST_ASSERT_TRUE(waypointGet(2U, &got));
    TEST_ASSERT_EQUAL_UINT8(NAV_WP_FLAG_LAST, got.flag);
}

static void test_altitude_boundary_is_centimetres_to_millimetres(void)
{
    waypoint_t wp = makeWaypoint(0, 0);

    wp.alt = 12345; /* cm */
    TEST_ASSERT_EQUAL_INT32(123450, waypointAltitudeMm(&wp));
    TEST_ASSERT_EQUAL_INT32(0, waypointAltitudeMm(NULL));
}

static void test_empty_list_has_no_active_waypoint(void)
{
    position_t pos = makePosition(0, 0);
    waypoint_t wp = makeWaypoint(0, 0);

    TEST_ASSERT_FALSE(waypointAdvance(&pos, 100U));
    TEST_ASSERT_EQUAL_INT32(0, waypointActiveBearingCdeg(&pos));
    TEST_ASSERT_EQUAL_INT32(0, waypointActiveDistanceCm(&pos));
    TEST_ASSERT_FALSE(waypointReached(NULL, &wp, 100U));
}

static void test_invalid_position_is_rejected(void)
{
    position_t pos = makePosition(0, 0);
    waypoint_t wp = makeWaypoint(899, 0);

    pos.valid = false;
    TEST_ASSERT_EQUAL_INT32(0, waypointBearingCdeg(&pos, &wp));
    TEST_ASSERT_EQUAL_INT32(0, waypointDistanceCm(&pos, &wp));
    TEST_ASSERT_FALSE(waypointReached(&pos, &wp, 100U));
    TEST_ASSERT_EQUAL_INT32(0, waypointBearingCdeg(NULL, &wp));
    TEST_ASSERT_EQUAL_INT32(0, waypointDistanceCm(NULL, &wp));
}

static void test_active_distance_and_bearing(void)
{
    const waypoint_t list[2] = {
        makeWaypoint(0, 899), /* 1000 cm east */
        makeWaypoint(899, 0), /* 1000 cm north */
    };
    position_t pos = makePosition(0, 0);

    TEST_ASSERT_TRUE(waypointLoad(list, 2U));
    TEST_ASSERT_EQUAL_INT32(1000, waypointActiveDistanceCm(&pos));
    TEST_ASSERT_EQUAL_INT32(9000, waypointActiveBearingCdeg(&pos));

    TEST_ASSERT_TRUE(waypointActivate(2U));
    TEST_ASSERT_EQUAL_INT32(1000, waypointActiveDistanceCm(&pos));
    TEST_ASSERT_EQUAL_INT32(0, waypointActiveBearingCdeg(&pos));
}

static void test_clear_resets_active_and_hold(void)
{
    const waypoint_t list[2] = {
        makeWaypoint(0, 0),
        makeWaypoint(899, 0),
    };
    position_t pos = makePosition(1000, 0);

    TEST_ASSERT_TRUE(waypointLoad(list, 2U));
    TEST_ASSERT_TRUE(waypointActivate(2U));
    TEST_ASSERT_TRUE(waypointAdvance(&pos, 0U));
    TEST_ASSERT_TRUE(waypointHolding());

    waypointClear();
    TEST_ASSERT_EQUAL_UINT16(0U, waypointCount());
    TEST_ASSERT_EQUAL_UINT16(0U, waypointActiveIndex());
    TEST_ASSERT_FALSE(waypointHolding());
    TEST_ASSERT_NULL(waypointActive());
    TEST_ASSERT_EQUAL_INT32(0, waypointActiveDistanceCm(&pos));
}

static void test_set_extends_count_and_stores(void)
{
    waypoint_t first = makeWaypoint(899, 0);
    waypoint_t third = makeWaypoint(1799, -899);
    waypoint_t got;

    first.alt = 150;
    first.p1 = 3;
    first.p2 = -4;
    first.p3 = 5;
    first.action = NAV_WP_ACTION_HOLD_TIME;
    first.flag = 0U;
    third.alt = 250;
    third.flag = NAV_WP_FLAG_LAST;

    waypointClear();
    TEST_ASSERT_TRUE(waypointSet(3U, &third));
    TEST_ASSERT_EQUAL_UINT16(3U, waypointCount());
    TEST_ASSERT_EQUAL_UINT16(1U, waypointActiveIndex());
    TEST_ASSERT_TRUE(waypointGet(3U, &got));
    TEST_ASSERT_EQUAL_INT32(third.lat, got.lat);
    TEST_ASSERT_EQUAL_INT32(third.lon, got.lon);
    TEST_ASSERT_EQUAL_INT32(third.alt, got.alt);
    TEST_ASSERT_EQUAL_UINT8(third.action, got.action);
    TEST_ASSERT_EQUAL_UINT8(third.flag, got.flag);

    TEST_ASSERT_TRUE(waypointSet(1U, &first));
    TEST_ASSERT_EQUAL_UINT16(3U, waypointCount());
    TEST_ASSERT_TRUE(waypointGet(1U, &got));
    TEST_ASSERT_EQUAL_INT32(899, got.lat);
    TEST_ASSERT_EQUAL_INT32(150, got.alt);
    TEST_ASSERT_EQUAL_INT16(3, got.p1);
    TEST_ASSERT_EQUAL_INT16(-4, got.p2);
    TEST_ASSERT_EQUAL_INT16(5, got.p3);
    TEST_ASSERT_EQUAL_UINT8(NAV_WP_ACTION_HOLD_TIME, got.action);
}

static void test_set_rejects_special_and_out_of_range(void)
{
    const waypoint_t list[2] = {
        makeWaypoint(10, 20),
        makeWaypoint(30, 40),
    };
    waypoint_t wp = makeWaypoint(899, 0);
    waypoint_t got;

    TEST_ASSERT_TRUE(waypointLoad(list, 2U));
    TEST_ASSERT_FALSE(waypointSet(0U, &wp));
    TEST_ASSERT_FALSE(waypointSet(255U, &wp));
    TEST_ASSERT_FALSE(waypointSet((uint8_t)(NAV_MAX_WAYPOINTS + 1U), &wp));
    TEST_ASSERT_FALSE(waypointSet(254U, &wp));
    TEST_ASSERT_FALSE(waypointSet(1U, NULL));
    TEST_ASSERT_EQUAL_UINT16(2U, waypointCount());
    TEST_ASSERT_TRUE(waypointGet(1U, &got));
    TEST_ASSERT_EQUAL_INT32(10, got.lat);
    TEST_ASSERT_EQUAL_INT32(20, got.lon);
}

static void test_list_validity_tracks_count_and_coordinates(void)
{
    waypoint_t wp = makeWaypoint(899, 0);
    waypoint_t bad = makeWaypoint(900000001, 0);

    TEST_ASSERT_FALSE(waypointListValid());
    TEST_ASSERT_TRUE(waypointSet(1U, &wp));
    TEST_ASSERT_TRUE(waypointListValid());

    TEST_ASSERT_TRUE(waypointSet(2U, &bad));
    TEST_ASSERT_FALSE(waypointListValid());
    wp.lat = 0;
    TEST_ASSERT_TRUE(waypointSet(2U, &wp));
    TEST_ASSERT_TRUE(waypointListValid());

    waypointClear();
    TEST_ASSERT_FALSE(waypointListValid());
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_load_and_clear_list);
    RUN_TEST(test_activation_selects_waypoint);
    RUN_TEST(test_arrival_radius_boundary);
    RUN_TEST(test_passed_by_bearing_outside_radius);
    RUN_TEST(test_advance_order);
    RUN_TEST(test_last_waypoint_holds_only_after_arrival);
    RUN_TEST(test_bearing_cardinal_directions);
    RUN_TEST(test_bearing_is_normalised);
    RUN_TEST(test_distance_one_kilometre_and_diagonal);
    RUN_TEST(test_cross_track_sign_and_zero_length_leg);
    RUN_TEST(test_identical_waypoint);
    RUN_TEST(test_projection_is_relative_to_the_captured_origin);
    RUN_TEST(test_capacity_overflow_rejected);
    RUN_TEST(test_fifteen_waypoints_round_trip);
    RUN_TEST(test_home_is_waypoint_zero);
    RUN_TEST(test_last_flag_survives_on_the_last_mission_point);
    RUN_TEST(test_altitude_boundary_is_centimetres_to_millimetres);
    RUN_TEST(test_empty_list_has_no_active_waypoint);
    RUN_TEST(test_invalid_position_is_rejected);
    RUN_TEST(test_active_distance_and_bearing);
    RUN_TEST(test_clear_resets_active_and_hold);
    RUN_TEST(test_set_extends_count_and_stores);
    RUN_TEST(test_set_rejects_special_and_out_of_range);
    RUN_TEST(test_list_validity_tracks_count_and_coordinates);
    return UNITY_END();
}
