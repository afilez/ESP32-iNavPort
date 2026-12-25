/*
 * Legacy output-model adapter test: candidate model stays disabled and the
 * outputSlot table result is unchanged.
 */
#include "unity.h"

#if defined(CONFIG_TARGET_FC_C6_NOGYRO)
#error "legacy output-model test must not inherit FC_C6_NOGYRO"
#endif

#include "pwm/output_model.h"
#include "pwm/output_slot.h"
#include "target_config.h"

#include <stdint.h>

#if defined(CONFIG_TARGET_FC_C6_GY87) && CONFIG_TARGET_FC_C6_GY87
#define EXPECTED_TARGET_NAME "FC_C6_GY87"
#define EXPECTED_OUTPUT_COUNT 9u
static const int8_t s_expectedPins[] = {20, 19, 18, 14, 9, 0, 1, 6, 7};
#elif defined(CONFIG_TARGET_FC_S3_GY87) && CONFIG_TARGET_FC_S3_GY87
#define EXPECTED_TARGET_NAME "FC_S3_GY87"
#define EXPECTED_OUTPUT_COUNT 7u
static const int8_t s_expectedPins[] = {9, 10, 11, 12, 13, 8, 7};
#else
#error "legacy output-model test needs one legacy TARGET"
#endif

void setUp(void)
{
}

void tearDown(void)
{
}

static void test_legacy_adapter_matches_output_slot_table(void)
{
    TEST_ASSERT_EQUAL_INT(0, TARGET_OUTPUT_MODEL_CANDIDATE_S);
    TEST_ASSERT_EQUAL_STRING(EXPECTED_TARGET_NAME, TARGET_NAME);
    TEST_ASSERT_TRUE(outputModelRefresh());
    TEST_ASSERT_EQUAL_UINT8(EXPECTED_OUTPUT_COUNT, outputSlotCount());
    TEST_ASSERT_EQUAL_UINT8(EXPECTED_OUTPUT_COUNT, outputModelActiveCount());
    for (uint8_t slot = 0; slot < EXPECTED_OUTPUT_COUNT; ++slot) {
        TEST_ASSERT_EQUAL_INT8(s_expectedPins[slot], outputSlotPin(slot));
        TEST_ASSERT_EQUAL_INT8(outputSlotPin(slot), outputModelActivePin(slot));
        TEST_ASSERT_EQUAL_UINT8(outputSlotDomain(slot),
                                outputModelActiveDomain(slot));
    }
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_DOMAIN_MOTOR, outputSlotDomain(0));
    TEST_ASSERT_EQUAL_INT8(-1, outputModelActivePin(EXPECTED_OUTPUT_COUNT));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_legacy_adapter_matches_output_slot_table);
    return UNITY_END();
}
