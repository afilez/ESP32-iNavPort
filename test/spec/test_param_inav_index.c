/*
 * The iNav setting index is the firmware's own key: it is reported in
 * MSP2_COMMON_SETTING_INFO and echoed back verbatim by the Configurator.
 * It must be unique, stable and round-trip through both lookups.  It does
 * NOT have to equal iNav's target-specific settingsTable position.
 */
#include "unity.h"

#include "config/param_inav_index.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* Changing the table requires updating this pin. */
#define EXPECTED_ROW_COUNT 212u

void setUp(void)
{
}

void tearDown(void)
{
}

static void test_row_count_is_pinned(void)
{
    TEST_ASSERT_EQUAL_UINT32(EXPECTED_ROW_COUNT,
                             (uint32_t)paramInavIndexCount());
}

static void test_every_row_round_trips(void)
{
    const size_t count = paramInavIndexCount();

    TEST_ASSERT_EQUAL_UINT32(EXPECTED_ROW_COUNT, (uint32_t)count);
    for (size_t row = 0; row < count; row++) {
        uint16_t index = 0;
        const char *name = NULL;
        const char *resolvedName;

        TEST_ASSERT_TRUE(paramInavIndexAt(row, &index, &name));
        TEST_ASSERT_NOT_NULL(name);
        TEST_ASSERT_TRUE(name[0] != '\0');

        resolvedName = paramNameFromInavIndex(index);
        TEST_ASSERT_NOT_NULL(resolvedName);
        TEST_ASSERT_EQUAL_STRING(name, resolvedName);
        TEST_ASSERT_EQUAL_INT((int)index, paramInavIndexForName(resolvedName));

        TEST_ASSERT_EQUAL_UINT16(index, (uint16_t)paramInavIndexForName(name));
        TEST_ASSERT_EQUAL_STRING(name, paramNameFromInavIndex(index));
    }
}

static void test_indices_and_names_are_unique(void)
{
    const size_t count = paramInavIndexCount();

    for (size_t row = 0; row < count; row++) {
        uint16_t index = 0;
        const char *name = NULL;

        TEST_ASSERT_TRUE(paramInavIndexAt(row, &index, &name));
        for (size_t other = row + 1; other < count; other++) {
            uint16_t otherIndex = 0;
            const char *otherName = NULL;

            TEST_ASSERT_TRUE(paramInavIndexAt(other, &otherIndex, &otherName));
            TEST_ASSERT_TRUE(index != otherIndex);
            TEST_ASSERT_TRUE(strcmp(name, otherName) != 0);
        }
    }
}

static void test_unknown_keys_are_not_found(void)
{
    uint16_t index = 0;
    const char *name = NULL;

    TEST_ASSERT_NULL(paramNameFromInavIndex(0u));
    TEST_ASSERT_NULL(paramNameFromInavIndex(65535u));
    TEST_ASSERT_EQUAL_INT(-1, paramInavIndexForName("no_such_setting"));
    TEST_ASSERT_EQUAL_INT(-1, paramInavIndexForName(NULL));
    TEST_ASSERT_FALSE(paramInavIndexAt(paramInavIndexCount(), &index, &name));
    TEST_ASSERT_FALSE(paramInavIndexAt(paramInavIndexCount(), NULL, NULL));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_row_count_is_pinned);
    RUN_TEST(test_every_row_round_trips);
    RUN_TEST(test_indices_and_names_are_unique);
    RUN_TEST(test_unknown_keys_are_not_found);
    return UNITY_END();
}
