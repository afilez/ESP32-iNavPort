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
/* 275 iNav rows plus nav_fw_pos_z_ff (1112), the arming block
 * fixed_wing_auto_arm/disarm_always/switch_disarm_delay (1113-1115),
 * rangefinder_median_filter (1116), min_check/max_check (1117-1118),
 * rx_max_usec (1119), ibus_telemetry_type (1125), the four 3D rows
 * (1128-1131), motor_poles (1132), servo_protocol (1133) and
 * report_cell_voltage (1134). */
#define EXPECTED_ROW_COUNT 298u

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

    /* New arming rows must round-trip at their pinned indexes. */
    TEST_ASSERT_EQUAL_UINT16(1113u,
                             (uint16_t)paramInavIndexForName(
                                 "fixed_wing_auto_arm"));
    TEST_ASSERT_EQUAL_STRING("fixed_wing_auto_arm",
                             paramNameFromInavIndex(1113u));
    TEST_ASSERT_EQUAL_UINT16(1114u,
                             (uint16_t)paramInavIndexForName("disarm_always"));
    TEST_ASSERT_EQUAL_STRING("disarm_always",
                             paramNameFromInavIndex(1114u));
    TEST_ASSERT_EQUAL_UINT16(1115u,
                             (uint16_t)paramInavIndexForName(
                                 "switch_disarm_delay"));
    TEST_ASSERT_EQUAL_STRING("switch_disarm_delay",
                             paramNameFromInavIndex(1115u));
    TEST_ASSERT_EQUAL_UINT16(1117u,
                             (uint16_t)paramInavIndexForName("min_check"));
    TEST_ASSERT_EQUAL_STRING("min_check", paramNameFromInavIndex(1117u));
    TEST_ASSERT_EQUAL_UINT16(1118u,
                             (uint16_t)paramInavIndexForName("max_check"));
    TEST_ASSERT_EQUAL_STRING("max_check", paramNameFromInavIndex(1118u));
    TEST_ASSERT_EQUAL_UINT16(1119u,
                             (uint16_t)paramInavIndexForName("rx_max_usec"));
    TEST_ASSERT_EQUAL_STRING("rx_max_usec", paramNameFromInavIndex(1119u));
    TEST_ASSERT_EQUAL_UINT16(1125u, (uint16_t)paramInavIndexForName(
                                        "ibus_telemetry_type"));
    TEST_ASSERT_EQUAL_STRING("ibus_telemetry_type",
                             paramNameFromInavIndex(1125u));
    TEST_ASSERT_EQUAL_UINT16(1128u,
                             (uint16_t)paramInavIndexForName("3d_deadband_low"));
    TEST_ASSERT_EQUAL_STRING("3d_deadband_low",
                             paramNameFromInavIndex(1128u));
    TEST_ASSERT_EQUAL_UINT16(1129u,
                             (uint16_t)paramInavIndexForName("3d_deadband_high"));
    TEST_ASSERT_EQUAL_STRING("3d_deadband_high",
                             paramNameFromInavIndex(1129u));
    TEST_ASSERT_EQUAL_UINT16(1130u,
                             (uint16_t)paramInavIndexForName("3d_neutral"));
    TEST_ASSERT_EQUAL_STRING("3d_neutral", paramNameFromInavIndex(1130u));
    TEST_ASSERT_EQUAL_UINT16(1131u, (uint16_t)paramInavIndexForName(
                                        "3d_deadband_throttle"));
    TEST_ASSERT_EQUAL_STRING("3d_deadband_throttle",
                             paramNameFromInavIndex(1131u));
    TEST_ASSERT_EQUAL_UINT16(1132u, (uint16_t)paramInavIndexForName(
                                        "motor_poles"));
    TEST_ASSERT_EQUAL_STRING("motor_poles", paramNameFromInavIndex(1132u));
    TEST_ASSERT_EQUAL_UINT16(1133u, (uint16_t)paramInavIndexForName(
                                        "servo_protocol"));
    TEST_ASSERT_EQUAL_STRING("servo_protocol", paramNameFromInavIndex(1133u));
    TEST_ASSERT_EQUAL_UINT16(1134u, (uint16_t)paramInavIndexForName(
                                        "report_cell_voltage"));
    TEST_ASSERT_EQUAL_STRING("report_cell_voltage",
                             paramNameFromInavIndex(1134u));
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
