/* SPDX-License-Identifier: GPL-3.0 */

/*
 * Safehome store and state tests.
 *
 * The fixture captures a (0, 0) E7 origin and optionally a local position, so
 * safeHomeConfig lat/lon can be expressed in centimetres through the same
 * projection the navigation code uses.
 */
#include "unity.h"

#include <string.h>

#include "config/param.h"
#include "fake_clock.h"
#include "nav/nmea.h"
#include "nav/position.h"
#include "nav/safehome.h"

#define TEST_CM_PER_E7_NUM 1111949266LL
#define TEST_CM_PER_E7_DEN 1000000000LL
#define TEST_ORIGIN_MS     1000U

static int32_t cmToE7(int32_t cm)
{
    int64_t e7;

    if (cm >= 0) {
        e7 = ((int64_t)cm * TEST_CM_PER_E7_DEN +
              TEST_CM_PER_E7_NUM / 2) /
             TEST_CM_PER_E7_NUM;
    } else {
        e7 = -((int64_t)(-cm) * TEST_CM_PER_E7_DEN +
               TEST_CM_PER_E7_NUM / 2) /
             TEST_CM_PER_E7_NUM;
    }
    return (int32_t)e7;
}

static void setPosition(int32_t northCm, int32_t eastCm)
{
    gnssFix_t origin;
    gnssFix_t fix;

    memset(&origin, 0, sizeof(origin));
    origin.latE7 = 0;
    origin.lonE7 = 0;
    origin.timestampMs = TEST_ORIGIN_MS;
    origin.valid = true;
    origin.fixType = 3U;
    fakeClockReset(TEST_ORIGIN_MS);
    positionInit(&origin);

    if (northCm == 0 && eastCm == 0) {
        return;
    }

    memset(&fix, 0, sizeof(fix));
    fix.latE7 = cmToE7(northCm);
    fix.lonE7 = cmToE7(eastCm);
    fix.timestampMs = fakeClockNowMs();
    fix.valid = true;
    fix.fixType = 3U;
    positionUpdate(&fix);
}

static void setSafehome(uint8_t index, uint8_t enabled, int32_t northCm,
                        int32_t eastCm)
{
    safeHomeConfig[index].enabled = enabled;
    safeHomeConfig[index].lat = cmToE7(northCm);
    safeHomeConfig[index].lon = cmToE7(eastCm);
}

void setUp(void)
{
    TEST_ASSERT_TRUE(paramInit());
    safehomeReset();
    positionInit(NULL);
    fakeClockReset(0);
}

void tearDown(void)
{
}

static void test_store_readback_and_reset(void)
{
    for (uint8_t i = 0; i < MAX_SAFE_HOMES; i++) {
        safeHomeConfig[i].enabled = (uint8_t)(i & 1U);
        safeHomeConfig[i].lat = (int32_t)(10000000 + i);
        safeHomeConfig[i].lon = (int32_t)(-20000000 - i);
    }

    for (uint8_t i = 0; i < MAX_SAFE_HOMES; i++) {
        const navSafeHome_t *home = safeHomeConfigAt(i);

        TEST_ASSERT_NOT_NULL(home);
        TEST_ASSERT_EQUAL_UINT8((uint8_t)(i & 1U), home->enabled);
        TEST_ASSERT_EQUAL_INT32((int32_t)(10000000 + i), home->lat);
        TEST_ASSERT_EQUAL_INT32((int32_t)(-20000000 - i), home->lon);
        TEST_ASSERT_EQUAL_PTR(home, safeHomeConfigMutable(i));
    }
    TEST_ASSERT_NULL(safeHomeConfigAt(MAX_SAFE_HOMES));
    TEST_ASSERT_NULL(safeHomeConfigMutable(MAX_SAFE_HOMES));

    safehomeReset();
    for (uint8_t i = 0; i < MAX_SAFE_HOMES; i++) {
        TEST_ASSERT_EQUAL_UINT8(0, safeHomeConfigAt(i)->enabled);
        TEST_ASSERT_EQUAL_INT32(0, safeHomeConfigAt(i)->lat);
        TEST_ASSERT_EQUAL_INT32(0, safeHomeConfigAt(i)->lon);
    }
    TEST_ASSERT_EQUAL_INT8(-1, safehomeStateGet()->index);
    TEST_ASSERT_EQUAL_UINT32(0, safehomeStateGet()->distance);
}

static void test_nearest_picks_closest_enabled_slot(void)
{
    setPosition(100, 0);
    setSafehome(0, 0, 1000, 0);
    setSafehome(1, 1, 1000, 0);
    setSafehome(2, 1, 200, 0);
    setSafehome(3, 1, 500, 0);

    TEST_ASSERT_TRUE(safehomeFindNearest());

    TEST_ASSERT_EQUAL_INT8(2, safehomeStateGet()->index);
    TEST_ASSERT_GREATER_THAN(90, (int)safehomeStateGet()->distance);
    TEST_ASSERT_LESS_THAN(110, (int)safehomeStateGet()->distance);
    TEST_ASSERT_GREATER_THAN(190, (int)safehomeStateGet()->northCm);
    TEST_ASSERT_LESS_THAN(210, (int)safehomeStateGet()->northCm);
    TEST_ASSERT_INT_WITHIN(1, 0, (int)safehomeStateGet()->eastCm);

    setSafehome(2, 0, 200, 0);
    TEST_ASSERT_TRUE(safehomeFindNearest());
    TEST_ASSERT_EQUAL_INT8(3, safehomeStateGet()->index);
}

static void test_no_safehome_is_a_noop(void)
{
    setPosition(100, 0);

    TEST_ASSERT_FALSE(safehomeFindNearest());
    TEST_ASSERT_EQUAL_INT8(-1, safehomeStateGet()->index);
    TEST_ASSERT_EQUAL_UINT32(0, safehomeStateGet()->distance);
    TEST_ASSERT_EQUAL_INT32(0, safehomeStateGet()->northCm);
    TEST_ASSERT_EQUAL_INT32(0, safehomeStateGet()->eastCm);

    safehomeCheckState(true, true);
    TEST_ASSERT_FALSE(safehomeStateGet()->isApplied);
    TEST_ASSERT_FALSE(safehomeAppliedHomeE7(NULL, NULL));
}

static void test_nearest_respects_max_distance(void)
{
    setPosition(0, 0);
    setSafehome(0, 1, 30000, 0);

    TEST_ASSERT_FALSE(safehomeFindNearest());
    TEST_ASSERT_EQUAL_INT8(-1, safehomeStateGet()->index);

    TEST_ASSERT_TRUE(paramSet("safehome_max_distance", 40000, NULL));
    TEST_ASSERT_TRUE(safehomeFindNearest());
    TEST_ASSERT_EQUAL_INT8(0, safehomeStateGet()->index);
    TEST_ASSERT_GREATER_THAN(29990, (int)safehomeStateGet()->distance);
    TEST_ASSERT_LESS_THAN(30010, (int)safehomeStateGet()->distance);
}

static void test_usage_mode_rth_applies_and_releases(void)
{
    int32_t latE7 = 0;
    int32_t lonE7 = 0;

    setPosition(1000, 0);
    setSafehome(0, 1, 5000, 0);
    TEST_ASSERT_TRUE(safehomeFindNearest());

    TEST_ASSERT_TRUE(paramSet("safehome_usage_mode", SAFEHOME_USAGE_OFF, NULL));
    safehomeCheckState(true, false);
    TEST_ASSERT_FALSE(safehomeStateGet()->isApplied);

    TEST_ASSERT_TRUE(paramSet("safehome_usage_mode", SAFEHOME_USAGE_RTH, NULL));
    safehomeCheckState(true, false);
    TEST_ASSERT_TRUE(safehomeStateGet()->isApplied);
    TEST_ASSERT_TRUE(safehomeAppliedHomeE7(&latE7, &lonE7));
    TEST_ASSERT_EQUAL_INT32(safeHomeConfig[0].lat, latE7);
    TEST_ASSERT_EQUAL_INT32(safeHomeConfig[0].lon, lonE7);

    safehomeCheckState(false, false);
    TEST_ASSERT_FALSE(safehomeStateGet()->isApplied);
    TEST_ASSERT_FALSE(safehomeAppliedHomeE7(&latE7, &lonE7));
}

static void test_usage_mode_off_disables_an_applied_home(void)
{
    setPosition(1000, 0);
    setSafehome(0, 1, 5000, 0);
    TEST_ASSERT_TRUE(safehomeFindNearest());

    TEST_ASSERT_TRUE(paramSet("safehome_usage_mode", SAFEHOME_USAGE_RTH, NULL));
    safehomeCheckState(true, false);
    TEST_ASSERT_TRUE(safehomeStateGet()->isApplied);

    TEST_ASSERT_TRUE(paramSet("safehome_usage_mode", SAFEHOME_USAGE_OFF, NULL));
    safehomeCheckState(true, false);
    TEST_ASSERT_FALSE(safehomeStateGet()->isApplied);
}

static void test_usage_mode_rth_fs_needs_forced_rth(void)
{
    setPosition(1000, 0);
    setSafehome(0, 1, 5000, 0);
    TEST_ASSERT_TRUE(safehomeFindNearest());
    TEST_ASSERT_TRUE(
        paramSet("safehome_usage_mode", SAFEHOME_USAGE_RTH_FS, NULL));

    safehomeCheckState(true, false);
    TEST_ASSERT_FALSE(safehomeStateGet()->isApplied);

    safehomeCheckState(true, true);
    TEST_ASSERT_TRUE(safehomeStateGet()->isApplied);

    safehomeCheckState(false, false);
    TEST_ASSERT_FALSE(safehomeStateGet()->isApplied);
}

static void test_min_rth_distance_gates_the_first_apply(void)
{
    setPosition(100, 0);
    setSafehome(0, 1, 5000, 0);
    TEST_ASSERT_TRUE(safehomeFindNearest());

    safehomeCheckState(true, false);
    TEST_ASSERT_FALSE(safehomeStateGet()->isApplied);

    TEST_ASSERT_TRUE(paramSet("nav_min_rth_distance", 0, NULL));
    safehomeCheckState(true, false);
    TEST_ASSERT_TRUE(safehomeStateGet()->isApplied);
}

static void test_blob_round_trip(void)
{
    uint8_t blob[SAFEHOME_BLOB_SIZE];

    for (uint8_t i = 0; i < MAX_SAFE_HOMES; i++) {
        setSafehome(i, (uint8_t)(i % 3U == 0U),
                    (int32_t)(-1000 + (int32_t)i * 500),
                    (int32_t)(2000 - (int32_t)i * 250));
    }

    TEST_ASSERT_EQUAL_size_t(SAFEHOME_BLOB_SIZE,
                             safehomeStorageBlob(blob, sizeof(blob)));
    TEST_ASSERT_EQUAL_size_t(0U, safehomeStorageBlob(blob, sizeof(blob) - 1U));
    TEST_ASSERT_EQUAL_size_t(0U, safehomeStorageBlob(NULL, sizeof(blob)));

    safehomeReset();
    TEST_ASSERT_EQUAL_UINT8(0, safeHomeConfig[3].enabled);

    TEST_ASSERT_TRUE(safehomeStorageLoad(blob, sizeof(blob)));
    for (uint8_t i = 0; i < MAX_SAFE_HOMES; i++) {
        TEST_ASSERT_EQUAL_UINT8((uint8_t)(i % 3U == 0U),
                                safeHomeConfig[i].enabled);
        TEST_ASSERT_EQUAL_INT32(cmToE7(-1000 + (int32_t)i * 500),
                                safeHomeConfig[i].lat);
        TEST_ASSERT_EQUAL_INT32(cmToE7(2000 - (int32_t)i * 250),
                                safeHomeConfig[i].lon);
    }
}

static void test_bad_length_blob_resets_the_store(void)
{
    uint8_t blob[SAFEHOME_BLOB_SIZE];

    setSafehome(0, 1, 1234, 5678);
    TEST_ASSERT_EQUAL_size_t(SAFEHOME_BLOB_SIZE,
                             safehomeStorageBlob(blob, sizeof(blob)));

    TEST_ASSERT_FALSE(safehomeStorageLoad(blob, sizeof(blob) - 1U));
    TEST_ASSERT_EQUAL_UINT8(0, safeHomeConfig[0].enabled);
    TEST_ASSERT_EQUAL_INT32(0, safeHomeConfig[0].lat);
    TEST_ASSERT_EQUAL_INT32(0, safeHomeConfig[0].lon);

    TEST_ASSERT_FALSE(safehomeStorageLoad(NULL, sizeof(blob)));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_store_readback_and_reset);
    RUN_TEST(test_nearest_picks_closest_enabled_slot);
    RUN_TEST(test_no_safehome_is_a_noop);
    RUN_TEST(test_nearest_respects_max_distance);
    RUN_TEST(test_usage_mode_rth_applies_and_releases);
    RUN_TEST(test_usage_mode_off_disables_an_applied_home);
    RUN_TEST(test_usage_mode_rth_fs_needs_forced_rth);
    RUN_TEST(test_min_rth_distance_gates_the_first_apply);
    RUN_TEST(test_blob_round_trip);
    RUN_TEST(test_bad_length_blob_resets_the_store);
    return UNITY_END();
}
