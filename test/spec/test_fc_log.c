#include "unity.h"
#include "fc_assert.h"

#include <string.h>

extern char g_fcLogLast[256];

void setUp(void)
{
    memset(g_fcLogLast, 0, sizeof(g_fcLogLast));
}

void tearDown(void)
{
}

static void test_error_line_is_formatted(void)
{
    FC_LOG_ERROR("error %d\n", 42);
    TEST_ASSERT_EQUAL_STRING("error 42\n", g_fcLogLast);
}

static void test_info_line_is_formatted(void)
{
    FC_LOG_INFO("info %s\n", "ok");
    TEST_ASSERT_EQUAL_STRING("info ok\n", g_fcLogLast);
}

static void test_assert_passes_silently(void)
{
    FC_ASSERT(1 == 1);
    TEST_ASSERT_EQUAL_STRING("", g_fcLogLast);
}

static void test_long_line_is_truncated(void)
{
    char big[300];
    memset(big, 'x', sizeof(big) - 1);
    big[sizeof(big) - 1] = '\0';
    FC_LOG_ERROR("%s", big);
    TEST_ASSERT_EQUAL_UINT(127, strlen(g_fcLogLast));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_error_line_is_formatted);
    RUN_TEST(test_info_line_is_formatted);
    RUN_TEST(test_assert_passes_silently);
    RUN_TEST(test_long_line_is_truncated);
    return UNITY_END();
}
