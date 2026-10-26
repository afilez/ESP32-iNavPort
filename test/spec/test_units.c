#include "unity.h"
#include "units.h"
#include "fixed.h"

#include <math.h>

static void test_scale_constants(void)
{
    TEST_ASSERT_EQUAL_INT32(32768, Q15_ONE);
    TEST_ASSERT_EQUAL_INT32(65536, Q16_ONE);
    TEST_ASSERT_EQUAL_INT32(1073741824, Q30_ONE);
    TEST_ASSERT_EQUAL_INT32(205887, RAD_PI);
    TEST_ASSERT_EQUAL_INT32(411775, RAD_2PI);
    TEST_ASSERT_EQUAL_INT32(1144, DEG_TO_RAD_Q16);
    TEST_ASSERT_EQUAL_INT32(3754936, RAD_TO_DEG_Q16);
    TEST_ASSERT_EQUAL_INT32(100, CDEG_PER_DEG);
}

static void test_radian_constants(void)
{
    TEST_ASSERT_EQUAL_INT32(205887, (int32_t)lround(M_PI * 65536.0));
    TEST_ASSERT_EQUAL_INT32(411775, (int32_t)lround(2.0 * M_PI * 65536.0));
    TEST_ASSERT_EQUAL_INT32(1144, (int32_t)lround(M_PI / 180.0 * 65536.0));
    TEST_ASSERT_EQUAL_INT32(3754936, (int32_t)lround(180.0 / M_PI * 65536.0));
}

static void test_full_scale(void)
{
    TEST_ASSERT_EQUAL_INT32(2000, GYRO_FS_DPS);
    TEST_ASSERT_EQUAL_INT32(16, ACCEL_FS_G);
}

void setUp(void)
{
}

void tearDown(void)
{
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_scale_constants);
    RUN_TEST(test_radian_constants);
    RUN_TEST(test_full_scale);
    return UNITY_END();
}
