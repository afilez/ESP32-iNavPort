/*
 * N4 waypoint math and list host tests.
 *
 * Contract: docs/fc/components/n4-waypoint.md section 7.
 * Local-frame positions and waypoints are centimetres north/east.
 */

#include "unity.h"

#include "nav/waypoint.h"

#include <string.h>

static position_t makePosition(int32_t northCm, int32_t eastCm)
{
    position_t pos;

    memset(&pos, 0, sizeof(pos));
    pos.northCm = northCm;
    pos.eastCm = eastCm;
    pos.valid = true;
    return pos;
}

static waypoint_t makeWaypoint(int32_t northCm, int32_t eastCm)
{
    waypoint_t wp;

    memset(&wp, 0, sizeof(wp));
    wp.latE7 = northCm;
    wp.lonE7 = eastCm;
    return wp;
}

void setUp(void)
{
    waypointInit();
}

void tearDown(void)
{
}

static void test_load_and_clear_list(void)
{
    const waypoint_t list[3] = {
        makeWaypoint(0, 0),
        makeWaypoint(0, 1000),
        makeWaypoint(1000, 1000),
    };

    TEST_ASSERT_TRUE(waypointLoad(list, 3U));
    TEST_ASSERT_EQUAL_UINT16(3U, waypointCount());
    TEST_ASSERT_EQUAL_UINT16(0U, waypointActiveIndex());
    TEST_ASSERT_FALSE(waypointHolding());
    TEST_ASSERT_NOT_NULL(waypointActive());
    TEST_ASSERT_EQUAL_INT32(0, waypointActive()->latE7);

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
        makeWaypoint(0, 1000),
        makeWaypoint(1000, 1000),
    };

    TEST_ASSERT_TRUE(waypointLoad(list, 3U));
    TEST_ASSERT_TRUE(waypointActivate(2U));
    TEST_ASSERT_EQUAL_UINT16(2U, waypointActiveIndex());
    TEST_ASSERT_EQUAL_INT32(1000, waypointActive()->latE7);
    TEST_ASSERT_EQUAL_INT32(1000, waypointActive()->lonE7);

    TEST_ASSERT_FALSE(waypointActivate(3U));
    TEST_ASSERT_EQUAL_UINT16(2U, waypointActiveIndex());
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

static void test_advance_order(void)
{
    const waypoint_t list[3] = {
        makeWaypoint(0, 0),
        makeWaypoint(0, 1000),
        makeWaypoint(1000, 1000),
    };
    position_t pos = makePosition(0, 0);

    TEST_ASSERT_TRUE(waypointLoad(list, 3U));
    TEST_ASSERT_TRUE(waypointAdvance(&pos, 1U));
    TEST_ASSERT_EQUAL_UINT16(1U, waypointActiveIndex());
    TEST_ASSERT_FALSE(waypointHolding());

    pos = makePosition(0, 1000);
    TEST_ASSERT_TRUE(waypointAdvance(&pos, 1U));
    TEST_ASSERT_EQUAL_UINT16(2U, waypointActiveIndex());
    TEST_ASSERT_FALSE(waypointHolding());

    pos = makePosition(1000, 1000);
    TEST_ASSERT_TRUE(waypointAdvance(&pos, 1U));
    TEST_ASSERT_EQUAL_UINT16(2U, waypointActiveIndex());
    TEST_ASSERT_TRUE(waypointHolding());

    TEST_ASSERT_TRUE(waypointAdvance(&pos, 1U));
    TEST_ASSERT_EQUAL_UINT16(2U, waypointActiveIndex());
    TEST_ASSERT_TRUE(waypointHolding());
}

static void test_last_waypoint_holds_only_after_arrival(void)
{
    const waypoint_t list[2] = {
        makeWaypoint(0, 0),
        makeWaypoint(1000, 0),
    };
    position_t pos = makePosition(0, 0);

    TEST_ASSERT_TRUE(waypointLoad(list, 2U));
    TEST_ASSERT_TRUE(waypointActivate(1U));
    TEST_ASSERT_FALSE(waypointHolding());
    TEST_ASSERT_FALSE(waypointAdvance(&pos, 1U));
    TEST_ASSERT_EQUAL_UINT16(1U, waypointActiveIndex());
    TEST_ASSERT_FALSE(waypointHolding());

    pos = makePosition(1000, 0);
    TEST_ASSERT_TRUE(waypointAdvance(&pos, 0U));
    TEST_ASSERT_EQUAL_UINT16(1U, waypointActiveIndex());
    TEST_ASSERT_TRUE(waypointHolding());
}

static void test_bearing_cardinal_directions(void)
{
    position_t pos = makePosition(0, 0);
    waypoint_t north = makeWaypoint(1000, 0);
    waypoint_t east = makeWaypoint(0, 1000);
    waypoint_t south = makeWaypoint(-1000, 0);
    waypoint_t west = makeWaypoint(0, -1000);
    waypoint_t northWest = makeWaypoint(1000, -1000);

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
        makeWaypoint(-1000, -1000),
        makeWaypoint(1000, -1000),
        makeWaypoint(-1000, 1000),
        makeWaypoint(500, 500),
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
    waypoint_t north = makeWaypoint(100000, 0);
    waypoint_t east = makeWaypoint(0, 100000);
    waypoint_t diagonal = makeWaypoint(300, 400);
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
    waypoint_t to = makeWaypoint(1000, 0);

    TEST_ASSERT_EQUAL_INT32(100, waypointCrossTrackCm(&right, &from, &to));
    TEST_ASSERT_EQUAL_INT32(-100, waypointCrossTrackCm(&left, &from, &to));
    TEST_ASSERT_EQUAL_INT32(0, waypointCrossTrackCm(&origin, &from, &to));

    TEST_ASSERT_EQUAL_INT32(500, waypointCrossTrackCm(&off, &from, &from));
}

static void test_identical_waypoint(void)
{
    position_t pos = makePosition(123, 456);
    waypoint_t wp = makeWaypoint(123, 456);

    TEST_ASSERT_EQUAL_INT32(0, waypointBearingCdeg(&pos, &wp));
    TEST_ASSERT_EQUAL_INT32(0, waypointDistanceCm(&pos, &wp));
    TEST_ASSERT_TRUE(waypointReached(&pos, &wp, 0U));
}

static void test_capacity_overflow_rejected(void)
{
    waypoint_t list[NAV_MAX_WAYPOINTS + 1];
    const waypoint_t first[2] = {
        makeWaypoint(11, 22),
        makeWaypoint(33, 44),
    };
    unsigned int i;

    for (i = 0; i < NAV_MAX_WAYPOINTS + 1U; i++) {
        list[i] = makeWaypoint((int32_t)i, (int32_t)(i * 2U));
    }

    TEST_ASSERT_TRUE(waypointLoad(first, 2U));
    TEST_ASSERT_TRUE(waypointActivate(1U));
    TEST_ASSERT_FALSE(waypointLoad(list, NAV_MAX_WAYPOINTS + 1U));
    TEST_ASSERT_EQUAL_UINT16(2U, waypointCount());
    TEST_ASSERT_EQUAL_UINT16(1U, waypointActiveIndex());
    TEST_ASSERT_EQUAL_INT32(33, waypointActive()->latE7);

    TEST_ASSERT_FALSE(waypointLoad(NULL, 1U));
    TEST_ASSERT_EQUAL_UINT16(2U, waypointCount());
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
    waypoint_t wp = makeWaypoint(1000, 0);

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
        makeWaypoint(0, 1000),
        makeWaypoint(1000, 0),
    };
    position_t pos = makePosition(0, 0);

    TEST_ASSERT_TRUE(waypointLoad(list, 2U));
    TEST_ASSERT_EQUAL_INT32(1000, waypointActiveDistanceCm(&pos));
    TEST_ASSERT_EQUAL_INT32(9000, waypointActiveBearingCdeg(&pos));

    TEST_ASSERT_TRUE(waypointActivate(1U));
    TEST_ASSERT_EQUAL_INT32(1000, waypointActiveDistanceCm(&pos));
    TEST_ASSERT_EQUAL_INT32(0, waypointActiveBearingCdeg(&pos));
}

static void test_clear_resets_active_and_hold(void)
{
    const waypoint_t list[2] = {
        makeWaypoint(0, 0),
        makeWaypoint(1000, 0),
    };
    position_t pos = makePosition(1000, 0);

    TEST_ASSERT_TRUE(waypointLoad(list, 2U));
    TEST_ASSERT_TRUE(waypointActivate(1U));
    TEST_ASSERT_TRUE(waypointAdvance(&pos, 0U));
    TEST_ASSERT_TRUE(waypointHolding());

    waypointClear();
    TEST_ASSERT_EQUAL_UINT16(0U, waypointCount());
    TEST_ASSERT_EQUAL_UINT16(0U, waypointActiveIndex());
    TEST_ASSERT_FALSE(waypointHolding());
    TEST_ASSERT_NULL(waypointActive());
    TEST_ASSERT_EQUAL_INT32(0, waypointActiveDistanceCm(&pos));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_load_and_clear_list);
    RUN_TEST(test_activation_selects_waypoint);
    RUN_TEST(test_arrival_radius_boundary);
    RUN_TEST(test_advance_order);
    RUN_TEST(test_last_waypoint_holds_only_after_arrival);
    RUN_TEST(test_bearing_cardinal_directions);
    RUN_TEST(test_bearing_is_normalised);
    RUN_TEST(test_distance_one_kilometre_and_diagonal);
    RUN_TEST(test_cross_track_sign_and_zero_length_leg);
    RUN_TEST(test_identical_waypoint);
    RUN_TEST(test_capacity_overflow_rejected);
    RUN_TEST(test_empty_list_has_no_active_waypoint);
    RUN_TEST(test_invalid_position_is_rejected);
    RUN_TEST(test_active_distance_and_bearing);
    RUN_TEST(test_clear_resets_active_and_hold);
    return UNITY_END();
}
