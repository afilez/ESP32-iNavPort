/*
 * Candidate output-model enablement test for GY87 targets.
 *
 * The candidate model is enabled and exposes each target's static candidate
 * table while the legacy outputSlot macros/data stay frozen for compatibility.
 */
#include "unity.h"

#if defined(CONFIG_TARGET_FC_C6_NOGYRO)
#error "GY87 output-model test must not inherit FC_C6_NOGYRO"
#endif

#include "config/param.h"
#include "config/pg.h"
#include "config/port_config.h"
#include "pwm/output_candidate.h"
#include "pwm/output_model.h"
#include "pwm/servo_protocol.h"
#include "pwm/output_slot.h"
#include "target_config.h"

#include <stdint.h>

#if defined(CONFIG_TARGET_FC_C6_GY87) && CONFIG_TARGET_FC_C6_GY87
#define EXPECTED_TARGET_NAME "FC_C6_GY87"
#define EXPECTED_LEGACY_COUNT 9u
static const int8_t s_expectedLegacyPins[] = {20, 19, 18, 14, 9, 0, 1, 6, 7};
static const uint8_t s_expectedLegacyMap[] = {1, 2, 3, 4, 6, 7, 8, 9, 10};
#define EXPECTED_CANDIDATE_COUNT 12u
static const int8_t s_expectedCandidatePins[] = {
    20, 19, 18, 14, 9, 0, 1, 8, 4, 5, 6, 7,
};
static const uint16_t s_expectedCandidateCaps[] = {
    OUTPUT_CANDIDATE_CAP_PWM,
    OUTPUT_CANDIDATE_CAP_PWM,
    OUTPUT_CANDIDATE_CAP_PWM,
    OUTPUT_CANDIDATE_CAP_PWM,
    OUTPUT_CANDIDATE_CAP_PWM,
    OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_ADC,
    OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_ADC,
    OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_LED_STRIP,
    OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_UART_RX,
    OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_UART_TX,
    OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_UART_TX,
    OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_UART_RX,
};
static const uint8_t s_expectedCandidateTimers[] = {
    0, 1, 1, 1, 1, 2, 2, 3, 4, 4, 5, 5,
};
static const uint16_t s_expectedCandidateUsage[] = {
    OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
    OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
    OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
    OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
    OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
    OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
    OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
    OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO |
        OUTPUT_CANDIDATE_USE_LED,
    OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
    OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
    OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
    OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
};
#elif defined(CONFIG_TARGET_FC_S3_GY87) && CONFIG_TARGET_FC_S3_GY87
#define EXPECTED_TARGET_NAME "FC_S3_GY87"
#define EXPECTED_LEGACY_COUNT 7u
static const int8_t s_expectedLegacyPins[] = {9, 10, 11, 12, 13, 8, 7};
static const uint8_t s_expectedLegacyMap[] = {1, 2, 3, 4, 6, 7, 8};
#define EXPECTED_CANDIDATE_COUNT 7u
static const int8_t s_expectedCandidatePins[] = {9, 10, 11, 12, 13, 8, 7};
static const uint16_t s_expectedCandidateCaps[] = {
    OUTPUT_CANDIDATE_CAP_PWM, OUTPUT_CANDIDATE_CAP_PWM,
    OUTPUT_CANDIDATE_CAP_PWM, OUTPUT_CANDIDATE_CAP_PWM,
    OUTPUT_CANDIDATE_CAP_PWM, OUTPUT_CANDIDATE_CAP_PWM,
    OUTPUT_CANDIDATE_CAP_PWM,
};
static const uint8_t s_expectedCandidateTimers[] = {
    0, 1, 1, 1, 1, 2, 2,
};
static const uint16_t s_expectedCandidateUsage[] = {
    OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
    OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
    OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
    OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
    OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
    OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
    OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO,
};
#else
#error "candidate output-model test needs one GY87 TARGET"
#endif

void setUp(void)
{
}

void tearDown(void)
{
}

static void test_candidate_model_enabled_and_legacy_data_frozen(void)
{
    const uint8_t map[] = TARGET_PWM_CHANNEL_MAP;

    TEST_ASSERT_EQUAL_INT(1, TARGET_OUTPUT_MODEL_CANDIDATE_S);
    TEST_ASSERT_EQUAL_INT(400, TARGET_MOTOR_PWM_HZ);
    TEST_ASSERT_EQUAL_STRING(EXPECTED_TARGET_NAME, TARGET_NAME);
    TEST_ASSERT_EQUAL_UINT8(EXPECTED_LEGACY_COUNT, TARGET_OUTPUT_SLOT_COUNT);
    TEST_ASSERT_EQUAL_UINT8(EXPECTED_LEGACY_COUNT, TARGET_PWM_CHANNELS);
    TEST_ASSERT_EQUAL_UINT8(EXPECTED_LEGACY_COUNT, outputSlotCount());
    for (uint8_t slot = 0; slot < EXPECTED_LEGACY_COUNT; ++slot) {
        TEST_ASSERT_EQUAL_INT8(s_expectedLegacyPins[slot], outputSlotPin(slot));
        TEST_ASSERT_EQUAL_UINT8(s_expectedLegacyMap[slot], map[slot]);
    }
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_DOMAIN_MOTOR, outputSlotDomain(0));
    TEST_ASSERT_EQUAL_UINT8(TARGET_OUTPUT_CANDIDATE_COUNT,
                            EXPECTED_CANDIDATE_COUNT);
    TEST_ASSERT_EQUAL_UINT8(TARGET_OUTPUT_CANDIDATE_COUNT,
                            outputCandidateTableCount(outputModelCandidateTable()));
    TEST_ASSERT_TRUE(TARGET_OUTPUT_CANDIDATE_COUNT <= OUTPUT_CANDIDATE_CAPACITY);
}

static void test_candidate_table_exact_order_caps_and_membership(void)
{
    const outputCandidateTable_t *table = outputModelCandidateTable();

    TEST_ASSERT_NOT_NULL(table);
    TEST_ASSERT_NOT_NULL(table->descriptors);
    TEST_ASSERT_EQUAL_UINT8(EXPECTED_CANDIDATE_COUNT, table->count);
    for (uint8_t i = 0; i < EXPECTED_CANDIDATE_COUNT; ++i) {
        TEST_ASSERT_EQUAL_INT8(s_expectedCandidatePins[i],
                               table->descriptors[i].pin);
        TEST_ASSERT_EQUAL_HEX16(s_expectedCandidateCaps[i],
                                table->descriptors[i].capabilities);
        TEST_ASSERT_EQUAL_UINT8(s_expectedCandidateTimers[i],
                                table->descriptors[i].virtualTimer);
        TEST_ASSERT_TRUE(table->descriptors[i].virtualTimer <= 5u);
        TEST_ASSERT_EQUAL_HEX16(s_expectedCandidateUsage[i],
                                table->descriptors[i].allowedUsage);
        TEST_ASSERT_TRUE(outputModelCandidatePinInTable(
            s_expectedCandidatePins[i]));
        TEST_ASSERT_NOT_EQUAL_INT8(15, table->descriptors[i].pin);
        TEST_ASSERT_NOT_EQUAL_INT8(16, table->descriptors[i].pin);
        TEST_ASSERT_NOT_EQUAL_INT8(17, table->descriptors[i].pin);
    }
    TEST_ASSERT_TRUE(outputModelCandidatePinInTable(
        s_expectedCandidatePins[0]));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(2));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(3));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(16));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(17));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(48));
    TEST_ASSERT_FALSE(outputModelCandidatePinInTable(-1));
}

static void test_boot_snapshot_deterministic_on_both_targets(void)
{
    outputCandidatePlan_t firstPlan;
    outputBootSnapshot_t firstSnapshot;

    TEST_ASSERT_TRUE(paramInit());
    pgResetAll();
    portConfigInit();
    TEST_ASSERT_TRUE(outputModelBootResolve());
    firstPlan = *outputModelPlan();
    firstSnapshot = *outputModelBootSnapshot();
    TEST_ASSERT_EQUAL_UINT32(50u, firstSnapshot.bootServoPwmRateHz);
    TEST_ASSERT_EQUAL_UINT8(0u, firstSnapshot.bootServoProtocol);
    TEST_ASSERT_EQUAL_UINT8(0u, firstSnapshot.bootMotorPwmProtocol);
    TEST_ASSERT_EQUAL_UINT8(0u, firstSnapshot.bootMotorCount);
    TEST_ASSERT_EQUAL_UINT8(0u, firstSnapshot.bootServoSpan);
    TEST_ASSERT_EQUAL_MEMORY(&serialConfig, &firstSnapshot.bootSerialConfig,
                             sizeof(serialConfig));

    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_MEMORY(&firstPlan, outputModelPlan(), sizeof(firstPlan));
    TEST_ASSERT_EQUAL_MEMORY(&firstSnapshot, outputModelBootSnapshot(),
                             sizeof(firstSnapshot));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_candidate_model_enabled_and_legacy_data_frozen);
    RUN_TEST(test_candidate_table_exact_order_caps_and_membership);
    RUN_TEST(test_boot_snapshot_deterministic_on_both_targets);
    return UNITY_END();
}
