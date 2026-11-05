/*
 * N4 non-volatile mission host tests.
 *
 * Contract: docs/fc/components/n4-waypoint.md sections 3 and 4.
 * The fake storageSaveForce() captures the mission block, so a reload after
 * waypointInit() + waypointMissionReset() is the reboot-equivalent path.
 */

#include "unity.h"

#include "nav/mission.h"
#include "nav/waypoint.h"

#include <string.h>

static bool s_armed;
static uint8_t s_store[WAYPOINT_MISSION_BLOB_SIZE];
static size_t s_storeLen;
static int s_saveCount;
static bool s_saveResult;

bool rcOutputIsArmed(void)
{
    return s_armed;
}

bool storageSaveForce(void)
{
    ++s_saveCount;
    memset(s_store, 0, sizeof(s_store));
    s_storeLen = waypointMissionStorageBlob(s_store, sizeof(s_store));
    return s_saveResult;
}

uint32_t platformMillis(void)
{
    return 0U;
}

static waypoint_t makeWaypoint(int32_t lat, int32_t lon, int32_t alt,
                               uint8_t flag)
{
    waypoint_t wp;

    memset(&wp, 0, sizeof(wp));
    wp.lat = lat;
    wp.lon = lon;
    wp.alt = alt;
    wp.action = NAV_WP_ACTION_WAYPOINT;
    wp.flag = flag;
    return wp;
}

static void writeStoredRecord(uint8_t *out, const waypoint_t *wp)
{
    memcpy(out + 0, &wp->lat, 4);
    memcpy(out + 4, &wp->lon, 4);
    memcpy(out + 8, &wp->alt, 4);
    memcpy(out + 12, &wp->p1, 2);
    memcpy(out + 14, &wp->p2, 2);
    memcpy(out + 16, &wp->p3, 2);
    out[18] = wp->action;
    out[19] = wp->flag;
}

static void readStoredRecord(const uint8_t *in, waypoint_t *wp)
{
    memset(wp, 0, sizeof(*wp));
    memcpy(&wp->lat, in + 0, 4);
    memcpy(&wp->lon, in + 4, 4);
    memcpy(&wp->alt, in + 8, 4);
    memcpy(&wp->p1, in + 12, 2);
    memcpy(&wp->p2, in + 14, 2);
    memcpy(&wp->p3, in + 16, 2);
    wp->action = in[18];
    wp->flag = in[19];
}

void setUp(void)
{
    waypointInit();
    waypointMissionReset();
    s_armed = false;
    memset(s_store, 0, sizeof(s_store));
    s_storeLen = 0U;
    s_saveCount = 0;
    s_saveResult = true;
}

void tearDown(void)
{
}

static void test_save_then_reboot_reloads_the_same_list(void)
{
    const waypoint_t list[3] = {
        makeWaypoint(1000000, 2000000, 3000, 0U),
        makeWaypoint(1100000, 2100000, 4000, 0U),
        makeWaypoint(1200000, 2200000, 5000, NAV_WP_FLAG_LAST),
    };
    waypoint_t stored;
    waypoint_t got;

    TEST_ASSERT_TRUE(waypointLoad(list, 3U));
    TEST_ASSERT_TRUE(saveNonVolatileWaypointList());
    TEST_ASSERT_EQUAL_INT(1, s_saveCount);
    TEST_ASSERT_EQUAL_size_t(WAYPOINT_MISSION_BLOB_SIZE, s_storeLen);

    /* The third mission point is stored verbatim; indexes 3..14 are iNav's
     * default RTH + LAST record. */
    readStoredRecord(s_store + 2U * WAYPOINT_MISSION_RECORD_SIZE, &stored);
    TEST_ASSERT_EQUAL_INT32(1200000, stored.lat);
    TEST_ASSERT_EQUAL_UINT8(NAV_WP_FLAG_LAST, stored.flag);
    readStoredRecord(s_store + 3U * WAYPOINT_MISSION_RECORD_SIZE, &stored);
    TEST_ASSERT_EQUAL_UINT8(NAV_WP_ACTION_RTH, stored.action);
    TEST_ASSERT_EQUAL_UINT8(NAV_WP_FLAG_LAST, stored.flag);
    TEST_ASSERT_EQUAL_INT32(0, stored.lat);

    waypointInit();
    waypointMissionReset();
    TEST_ASSERT_TRUE(waypointMissionStorageLoad(s_store, s_storeLen));
    TEST_ASSERT_TRUE(loadNonVolatileWaypointList(false));

    TEST_ASSERT_EQUAL_UINT16(3U, waypointCount());
    TEST_ASSERT_EQUAL_UINT16(1U, waypointActiveIndex());
    TEST_ASSERT_TRUE(waypointGet(1U, &got));
    TEST_ASSERT_EQUAL_MEMORY(&list[0], &got, sizeof(got));
    TEST_ASSERT_TRUE(waypointGet(2U, &got));
    TEST_ASSERT_EQUAL_MEMORY(&list[1], &got, sizeof(got));
    TEST_ASSERT_TRUE(waypointGet(3U, &got));
    TEST_ASSERT_EQUAL_MEMORY(&list[2], &got, sizeof(got));
}

static void test_load_without_stored_mission_fails_and_stays_empty(void)
{
    TEST_ASSERT_FALSE(loadNonVolatileWaypointList(false));
    TEST_ASSERT_EQUAL_UINT16(0U, waypointCount());
    TEST_ASSERT_EQUAL_UINT16(0U, waypointActiveIndex());
}

static void test_load_and_save_are_refused_while_armed(void)
{
    const waypoint_t list[2] = {
        makeWaypoint(100, 200, 300, 0U),
        makeWaypoint(400, 500, 600, NAV_WP_FLAG_LAST),
    };
    waypoint_t got;

    TEST_ASSERT_TRUE(waypointLoad(list, 2U));
    TEST_ASSERT_TRUE(saveNonVolatileWaypointList());
    TEST_ASSERT_EQUAL_INT(1, s_saveCount);

    waypointInit();
    s_armed = true;
    TEST_ASSERT_FALSE(loadNonVolatileWaypointList(false));
    TEST_ASSERT_EQUAL_UINT16(0U, waypointCount());

    TEST_ASSERT_TRUE(waypointLoad(list, 2U));
    TEST_ASSERT_FALSE(saveNonVolatileWaypointList());
    TEST_ASSERT_EQUAL_INT(1, s_saveCount);

    s_armed = false;
    TEST_ASSERT_TRUE(loadNonVolatileWaypointList(false));
    TEST_ASSERT_TRUE(waypointGet(1U, &got));
    TEST_ASSERT_EQUAL_INT32(100, got.lat);
}

static void test_save_refused_when_the_list_is_invalid(void)
{
    waypoint_t list[1] = {
        makeWaypoint(900000001, 0, 0, NAV_WP_FLAG_LAST),
    };
    uint8_t block[WAYPOINT_MISSION_BLOB_SIZE];

    TEST_ASSERT_TRUE(waypointLoad(list, 1U));
    TEST_ASSERT_FALSE(waypointListValid());
    TEST_ASSERT_FALSE(saveNonVolatileWaypointList());
    TEST_ASSERT_EQUAL_INT(0, s_saveCount);

    memset(block, 0xEE, sizeof(block));
    TEST_ASSERT_EQUAL_size_t(WAYPOINT_MISSION_BLOB_SIZE,
                             waypointMissionStorageBlob(block, sizeof(block)));
    for (size_t i = 0; i < sizeof(block); i++) {
        TEST_ASSERT_EQUAL_HEX8(0, block[i]);
    }
}

static void test_clear_if_loaded_unloads_and_returns_false(void)
{
    const waypoint_t list[2] = {
        makeWaypoint(100, 200, 300, 0U),
        makeWaypoint(400, 500, 600, NAV_WP_FLAG_LAST),
    };

    TEST_ASSERT_TRUE(waypointLoad(list, 2U));
    TEST_ASSERT_FALSE(loadNonVolatileWaypointList(true));
    TEST_ASSERT_EQUAL_UINT16(0U, waypointCount());
}

static void test_load_stops_after_the_last_flag(void)
{
    uint8_t store[WAYPOINT_MISSION_BLOB_SIZE];
    const waypoint_t first = makeWaypoint(100, 200, 300, 0U);
    const waypoint_t last = makeWaypoint(400, 500, 600, NAV_WP_FLAG_LAST);
    const waypoint_t ignored = makeWaypoint(700, 800, 900, NAV_WP_FLAG_LAST);
    waypoint_t got;

    memset(store, 0, sizeof(store));
    writeStoredRecord(store + 0U * WAYPOINT_MISSION_RECORD_SIZE, &first);
    writeStoredRecord(store + 1U * WAYPOINT_MISSION_RECORD_SIZE, &last);
    writeStoredRecord(store + 2U * WAYPOINT_MISSION_RECORD_SIZE, &ignored);
    TEST_ASSERT_TRUE(waypointMissionStorageLoad(store, sizeof(store)));

    TEST_ASSERT_TRUE(loadNonVolatileWaypointList(false));
    TEST_ASSERT_EQUAL_UINT16(2U, waypointCount());
    TEST_ASSERT_TRUE(waypointGet(1U, &got));
    TEST_ASSERT_EQUAL_INT32(100, got.lat);
    TEST_ASSERT_TRUE(waypointGet(2U, &got));
    TEST_ASSERT_EQUAL_INT32(400, got.lat);
    TEST_ASSERT_FALSE(waypointGet(3U, &got));
}

static void test_stored_block_rejects_a_wrong_width(void)
{
    uint8_t store[WAYPOINT_MISSION_BLOB_SIZE + 1U];

    memset(store, 0xA5, sizeof(store));
    TEST_ASSERT_FALSE(waypointMissionStorageLoad(store,
                                                 WAYPOINT_MISSION_BLOB_SIZE + 1U));
    TEST_ASSERT_FALSE(waypointMissionStorageLoad(NULL,
                                                 WAYPOINT_MISSION_BLOB_SIZE));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_save_then_reboot_reloads_the_same_list);
    RUN_TEST(test_load_without_stored_mission_fails_and_stays_empty);
    RUN_TEST(test_load_and_save_are_refused_while_armed);
    RUN_TEST(test_save_refused_when_the_list_is_invalid);
    RUN_TEST(test_clear_if_loaded_unloads_and_returns_false);
    RUN_TEST(test_load_stops_after_the_last_flag);
    RUN_TEST(test_stored_block_rejects_a_wrong_width);
    return UNITY_END();
}
