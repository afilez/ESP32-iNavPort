/*
 * Pure candidate S output resolver/allocator host tests.
 *
 * These tests exercise only main/pwm/output_candidate.c: no ESP-IDF, no HAL
 * calls and no TARGET macros.  The S1..S15 fixture mirrors the FC_C6_NOGYRO
 * candidate table (GPIO20..GPIO3, no GPIO16/17) and injected runtime claims
 * model the declarations that the output-model adapter will derive later.
 */
#include "unity.h"

#include "pwm/output_candidate.h"

#include <string.h>

#define TEST_CANDIDATE_COUNT 15u

void setUp(void)
{
}

void tearDown(void)
{
}

static const outputCandidateDescriptor_t s_fixtureCandidates[] = {
    { 20, OUTPUT_CANDIDATE_CAP_PWM },
    { 19, OUTPUT_CANDIDATE_CAP_PWM },
    { 18, OUTPUT_CANDIDATE_CAP_PWM },
    { 14, OUTPUT_CANDIDATE_CAP_PWM },
    { 9,  OUTPUT_CANDIDATE_CAP_PWM },
    { 8,  OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_LED_STRIP },
    { 15, OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_STATUS_LED },
    { 6,  OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_UART_TX },
    { 7,  OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_UART_RX },
    { 4,  OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_UART_RX },
    { 5,  OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_UART_TX },
    { 0,  OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_ADC },
    { 1,  OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_ADC },
    { 2,  OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_I2C },
    { 3,  OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_I2C },
};

static const outputCandidateTable_t s_fixtureTable = {
    s_fixtureCandidates,
    TEST_CANDIDATE_COUNT,
};

static outputCandidateInput_t makeInput(void)
{
    outputCandidateInput_t input;

    memset(&input, 0, sizeof(input));
    input.table = &s_fixtureTable;
    input.motorFrequencyHz = 333u;
    input.servoFrequencyHz = 50u;
    return input;
}

static void setSequentialServoRules(outputCandidateInput_t *input,
                                    uint8_t firstTarget, uint8_t count)
{
    input->servoRuleCount = count;
    for (uint8_t i = 0; i < count; ++i) {
        input->servoRuleTargets[i] = (uint8_t)(firstTarget + i);
    }
}

static void assertSourceSequence(const outputCandidatePlan_t *plan,
                                 const uint8_t *expected, uint8_t count)
{
    TEST_ASSERT_EQUAL_UINT8(count, plan->activeCount);
    for (uint8_t i = 0; i < count; ++i) {
        TEST_ASSERT_EQUAL_UINT8(expected[i], plan->outputs[i].sourceS);
        TEST_ASSERT_EQUAL_UINT8(i, plan->outputs[i].hardwareChannel);
    }
}

static void fillOutputs(outputCandidateOutput_t *outputs, uint8_t count,
                        const uint32_t *frequencies)
{
    memset(outputs, 0, sizeof(*outputs) * count);
    for (uint8_t i = 0; i < count; ++i) {
        outputs[i].pin = (int8_t)i;
        outputs[i].sourceS = i;
        outputs[i].hardwareChannel = i;
        outputs[i].frequencyHz = frequencies[i];
    }
}

static void test_candidate_table_fixture_s1_to_s15(void)
{
    static const int8_t expectedPins[TEST_CANDIDATE_COUNT] = {
        20, 19, 18, 14, 9, 8, 15, 6, 7, 4, 5, 0, 1, 2, 3,
    };

    TEST_ASSERT_EQUAL_UINT8(16u, OUTPUT_CANDIDATE_CAPACITY);
    TEST_ASSERT_EQUAL_UINT8(15u, OUTPUT_CANDIDATE_BASELINE_CANDIDATES);
    TEST_ASSERT_EQUAL_UINT8(HAL_PWM_MAX_CHANNELS,
                            OUTPUT_CANDIDATE_MAX_ACTIVE);
    TEST_ASSERT_EQUAL_UINT8(12u, OUTPUT_CANDIDATE_MAX_ACTIVE);
    TEST_ASSERT_EQUAL_UINT8(TEST_CANDIDATE_COUNT,
                            outputCandidateTableCount(&s_fixtureTable));

    for (uint8_t i = 0; i < TEST_CANDIDATE_COUNT; ++i) {
        const outputCandidateDescriptor_t *descriptor =
            outputCandidateTableAt(&s_fixtureTable, i);

        TEST_ASSERT_NOT_NULL(descriptor);
        TEST_ASSERT_EQUAL_INT8(expectedPins[i], descriptor->pin);
        TEST_ASSERT_NOT_EQUAL_INT8(16, descriptor->pin);
        TEST_ASSERT_NOT_EQUAL_INT8(17, descriptor->pin);
        TEST_ASSERT_TRUE((descriptor->capabilities &
                          OUTPUT_CANDIDATE_CAP_PWM) != 0u);
    }

    TEST_ASSERT_TRUE((s_fixtureCandidates[5].capabilities &
                      OUTPUT_CANDIDATE_CAP_LED_STRIP) != 0u);
    TEST_ASSERT_TRUE((s_fixtureCandidates[6].capabilities &
                      OUTPUT_CANDIDATE_CAP_STATUS_LED) != 0u);
    TEST_ASSERT_TRUE((s_fixtureCandidates[7].capabilities &
                      OUTPUT_CANDIDATE_CAP_UART_TX) != 0u);
    TEST_ASSERT_TRUE((s_fixtureCandidates[8].capabilities &
                      OUTPUT_CANDIDATE_CAP_UART_RX) != 0u);
    TEST_ASSERT_TRUE((s_fixtureCandidates[9].capabilities &
                      OUTPUT_CANDIDATE_CAP_UART_RX) != 0u);
    TEST_ASSERT_TRUE((s_fixtureCandidates[10].capabilities &
                      OUTPUT_CANDIDATE_CAP_UART_TX) != 0u);
    TEST_ASSERT_TRUE((s_fixtureCandidates[11].capabilities &
                      OUTPUT_CANDIDATE_CAP_ADC) != 0u);
    TEST_ASSERT_TRUE((s_fixtureCandidates[12].capabilities &
                      OUTPUT_CANDIDATE_CAP_ADC) != 0u);
    TEST_ASSERT_TRUE((s_fixtureCandidates[13].capabilities &
                      OUTPUT_CANDIDATE_CAP_I2C) != 0u);
    TEST_ASSERT_TRUE((s_fixtureCandidates[14].capabilities &
                      OUTPUT_CANDIDATE_CAP_I2C) != 0u);

    TEST_ASSERT_NULL(outputCandidateTableAt(&s_fixtureTable,
                                           TEST_CANDIDATE_COUNT));
    TEST_ASSERT_EQUAL_UINT8(0u, outputCandidateTableCount(NULL));
    TEST_ASSERT_NULL(outputCandidateTableAt(NULL, 0u));
}

static void test_candidate_table_capacity_sixteen_and_overflow(void)
{
    outputCandidateDescriptor_t candidates[17];
    outputCandidateTable_t table16 = { candidates, 16u };
    outputCandidateTable_t table17 = { candidates, 17u };
    outputCandidateInput_t input = makeInput();
    outputCandidatePlan_t plan;

    memset(candidates, 0, sizeof(candidates));
    memcpy(candidates, s_fixtureCandidates, sizeof(s_fixtureCandidates));
    candidates[15].pin = 16;
    candidates[15].capabilities = OUTPUT_CANDIDATE_CAP_PWM;
    candidates[16].pin = 17;
    candidates[16].capabilities = OUTPUT_CANDIDATE_CAP_PWM;

    TEST_ASSERT_EQUAL_UINT8(16u, outputCandidateTableCount(&table16));
    TEST_ASSERT_NOT_NULL(outputCandidateTableAt(&table16, 15u));

    input.table = &table16;
    for (uint8_t i = 0; i < 15u; ++i) {
        input.claims[i] = OUTPUT_CANDIDATE_CLAIM_ADC;
    }
    input.motorRequested = 1u;
    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    TEST_ASSERT_EQUAL_UINT8(1u, plan.motorAssigned);
    TEST_ASSERT_EQUAL_UINT8(15u, plan.outputs[0].sourceS);
    TEST_ASSERT_EQUAL_INT8(16, plan.outputs[0].pin);

    input = makeInput();
    input.table = &table17;
    TEST_ASSERT_EQUAL_UINT8(0u, outputCandidateTableCount(&table17));
    TEST_ASSERT_NULL(outputCandidateTableAt(&table17, 0u));
    TEST_ASSERT_FALSE(outputCandidateResolve(&input, &plan));
    TEST_ASSERT_NOT_NULL(strstr(plan.error, "capacity"));
}

static void test_uart_duplex_claims_both_directions(void)
{
    outputCandidateInput_t input = makeInput();
    outputCandidatePlan_t plan;
    static const uint8_t expected[] = { 0, 1, 2, 3, 4, 5, 6, 11 };

    input.claims[7] = OUTPUT_CANDIDATE_CLAIM_UART_TX;  /* S8 UART1 TX */
    input.claims[8] = OUTPUT_CANDIDATE_CLAIM_UART_RX;  /* S9 UART1 RX */
    input.claims[9] = OUTPUT_CANDIDATE_CLAIM_UART_RX;  /* S10 LP UART RX */
    input.claims[10] = OUTPUT_CANDIDATE_CLAIM_UART_TX; /* S11 LP UART TX */
    setSequentialServoRules(&input, 0u, 8u);

    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    assertSourceSequence(&plan, expected, 8u);
    for (uint8_t i = 0; i < plan.activeCount; ++i) {
        TEST_ASSERT_NOT_EQUAL_UINT8(7u, plan.outputs[i].sourceS);
        TEST_ASSERT_NOT_EQUAL_UINT8(8u, plan.outputs[i].sourceS);
        TEST_ASSERT_NOT_EQUAL_UINT8(9u, plan.outputs[i].sourceS);
        TEST_ASSERT_NOT_EQUAL_UINT8(10u, plan.outputs[i].sourceS);
    }
}

static void test_uart_half_duplex_claims_both_directions(void)
{
    outputCandidateInput_t input = makeInput();
    outputCandidatePlan_t plan;
    static const uint8_t expected[] = { 0, 1, 2, 3, 4, 5, 6, 9 };

    input.claims[7] = OUTPUT_CANDIDATE_CLAIM_UART_TX; /* S8 UART1 TX */
    input.claims[8] = OUTPUT_CANDIDATE_CLAIM_UART_RX; /* S9 UART1 RX */
    setSequentialServoRules(&input, 0u, 8u);

    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    assertSourceSequence(&plan, expected, 8u);
}

static void test_uart_simplex_rx_claims_only_rx(void)
{
    outputCandidateInput_t input = makeInput();
    outputCandidatePlan_t plan;
    static const uint8_t expected[] = { 0, 1, 2, 3, 4, 5, 6, 7 };

    input.claims[8] = OUTPUT_CANDIDATE_CLAIM_UART_RX; /* S9 UART1 RX */
    input.claims[9] = OUTPUT_CANDIDATE_CLAIM_UART_RX; /* S10 LP UART RX */
    setSequentialServoRules(&input, 0u, 8u);

    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    assertSourceSequence(&plan, expected, 8u);
    TEST_ASSERT_EQUAL_INT8(7, plan.servoSourceS[7]);
}

static void test_uart_simplex_tx_claims_only_tx(void)
{
    outputCandidateInput_t input = makeInput();
    outputCandidatePlan_t plan;
    static const uint8_t expected[] = { 0, 1, 2, 3, 4, 5, 6, 8 };

    input.claims[7] = OUTPUT_CANDIDATE_CLAIM_UART_TX;  /* S8 UART1 TX */
    input.claims[10] = OUTPUT_CANDIDATE_CLAIM_UART_TX; /* S11 LP UART TX */
    setSequentialServoRules(&input, 0u, 8u);

    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    assertSourceSequence(&plan, expected, 8u);
    TEST_ASSERT_EQUAL_INT8(8, plan.servoSourceS[7]);
}

static void test_unconfigured_port_releases_candidates(void)
{
    outputCandidateInput_t input = makeInput();
    outputCandidatePlan_t plan;
    static const uint8_t expected[] = { 0, 1, 2, 3, 4, 5, 6, 7 };

    input.claims[7] = OUTPUT_CANDIDATE_CLAIM_UART_TX;
    input.claims[8] = OUTPUT_CANDIDATE_CLAIM_UART_RX;
    setSequentialServoRules(&input, 0u, 8u);
    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    TEST_ASSERT_EQUAL_UINT8(9u, plan.outputs[7].sourceS);

    input.claims[7] = OUTPUT_CANDIDATE_CLAIM_FREE;
    input.claims[8] = OUTPUT_CANDIDATE_CLAIM_FREE;
    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    assertSourceSequence(&plan, expected, 8u);
}

static void test_led_claims_control_s6_and_s7(void)
{
    outputCandidateInput_t input = makeInput();
    outputCandidatePlan_t plan;
    static const uint8_t bothExpected[] = { 0, 1, 2, 3, 4, 7, 8, 9 };
    static const uint8_t stripOnlyExpected[] = { 0, 1, 2, 3, 4, 6 };
    static const uint8_t statusOnlyExpected[] = { 0, 1, 2, 3, 4, 5, 7, 8 };

    input.claims[5] = OUTPUT_CANDIDATE_CLAIM_LED_STRIP; /* S6 GPIO8 */
    input.claims[6] = OUTPUT_CANDIDATE_CLAIM_STATUS_LED; /* S7 GPIO15 */
    setSequentialServoRules(&input, 0u, 8u);
    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    assertSourceSequence(&plan, bothExpected, 8u);

    input = makeInput();
    input.claims[5] = OUTPUT_CANDIDATE_CLAIM_LED_STRIP;
    setSequentialServoRules(&input, 0u, 6u);
    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    assertSourceSequence(&plan, stripOnlyExpected, 6u);

    input.claims[5] = OUTPUT_CANDIDATE_CLAIM_FREE;
    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    assertSourceSequence(&plan, (const uint8_t[]){ 0, 1, 2, 3, 4, 5 }, 6u);

    input = makeInput();
    input.claims[6] = OUTPUT_CANDIDATE_CLAIM_STATUS_LED;
    setSequentialServoRules(&input, 0u, 8u);
    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    assertSourceSequence(&plan, statusOnlyExpected, 8u);
}

static void test_adc_claims_only_enabled_channels(void)
{
    outputCandidateInput_t input = makeInput();
    outputCandidatePlan_t plan;
    static const uint8_t vbatOnlyExpected[] = {
        0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 12,
    };
    static const uint8_t bothExpected[] = {
        0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 13,
    };

    input.claims[11] = OUTPUT_CANDIDATE_CLAIM_ADC; /* S12 VBAT */
    setSequentialServoRules(&input, 0u, 12u);
    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    assertSourceSequence(&plan, vbatOnlyExpected, 12u);

    input.claims[12] = OUTPUT_CANDIDATE_CLAIM_ADC; /* S13 CURRENT */
    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    assertSourceSequence(&plan, bothExpected, 12u);

    input.claims[11] = OUTPUT_CANDIDATE_CLAIM_FREE;
    input.claims[12] = OUTPUT_CANDIDATE_CLAIM_FREE;
    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    TEST_ASSERT_EQUAL_UINT8(11u, plan.outputs[11].sourceS);
}

static void test_non_i2c_claims_keep_s14_and_s15_free(void)
{
    outputCandidateInput_t input = makeInput();
    outputCandidatePlan_t plan;
    static const uint8_t expected[] = { 0, 1, 2, 3, 4, 13, 14 };

    input.claims[5] = OUTPUT_CANDIDATE_CLAIM_LED_STRIP;  /* S6 */
    input.claims[6] = OUTPUT_CANDIDATE_CLAIM_STATUS_LED; /* S7 */
    input.claims[7] = OUTPUT_CANDIDATE_CLAIM_UART_TX;    /* S8 */
    input.claims[8] = OUTPUT_CANDIDATE_CLAIM_UART_RX;    /* S9 */
    input.claims[9] = OUTPUT_CANDIDATE_CLAIM_UART_RX;    /* S10 */
    input.claims[10] = OUTPUT_CANDIDATE_CLAIM_UART_TX;   /* S11 */
    input.claims[11] = OUTPUT_CANDIDATE_CLAIM_ADC;       /* S12 */
    input.claims[12] = OUTPUT_CANDIDATE_CLAIM_ADC;       /* S13 */
    setSequentialServoRules(&input, 0u, 7u);

    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    assertSourceSequence(&plan, expected, 7u);
    TEST_ASSERT_EQUAL_UINT8(13u, plan.outputs[5].sourceS);
    TEST_ASSERT_EQUAL_UINT8(14u, plan.outputs[6].sourceS);
    TEST_ASSERT_EQUAL_INT8(2, plan.outputs[5].pin);
    TEST_ASSERT_EQUAL_INT8(3, plan.outputs[6].pin);
    TEST_ASSERT_TRUE((s_fixtureCandidates[13].capabilities &
                      OUTPUT_CANDIDATE_CAP_I2C) != 0u);
    TEST_ASSERT_TRUE((s_fixtureCandidates[14].capabilities &
                      OUTPUT_CANDIDATE_CAP_I2C) != 0u);
}

static void test_n5_working_example(void)
{
    outputCandidateInput_t input = makeInput();
    outputCandidatePlan_t plan;
    static const uint8_t expectedServoSourceS[] = {
        1, 2, 3, 4, 6, 9, 10, 12, 13, 14,
    };
    static const int8_t expectedServoPins[] = {
        19, 18, 14, 9, 15, 4, 5, 1, 2, 3,
    };

    input.claims[5] = OUTPUT_CANDIDATE_CLAIM_LED_STRIP; /* S6 */
    input.claims[7] = OUTPUT_CANDIDATE_CLAIM_UART_TX;   /* S8 */
    input.claims[8] = OUTPUT_CANDIDATE_CLAIM_UART_RX;   /* S9 */
    input.claims[11] = OUTPUT_CANDIDATE_CLAIM_ADC;      /* S12 VBAT */
    input.motorRequested = 1u;
    setSequentialServoRules(&input, 0u, 11u);

    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    TEST_ASSERT_TRUE(plan.frequencyValid);
    TEST_ASSERT_FALSE(plan.motorMissing);
    TEST_ASSERT_EQUAL_STRING("", plan.error);
    TEST_ASSERT_EQUAL_UINT8(11u, plan.activeCount);
    TEST_ASSERT_EQUAL_UINT8(1u, plan.motorRequested);
    TEST_ASSERT_EQUAL_UINT8(1u, plan.motorAssigned);
    TEST_ASSERT_EQUAL_UINT8(11u, plan.servoRequested);
    TEST_ASSERT_EQUAL_UINT8(10u, plan.servoAssigned);
    TEST_ASSERT_EQUAL_UINT8(1u, plan.unassignedServoCount);

    TEST_ASSERT_EQUAL_UINT8(0u, plan.outputs[0].sourceS);
    TEST_ASSERT_EQUAL_INT8(20, plan.outputs[0].pin);
    TEST_ASSERT_EQUAL_UINT8(0u, plan.outputs[0].hardwareChannel);
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_DOMAIN_MOTOR,
                            plan.outputs[0].domain);
    TEST_ASSERT_EQUAL_UINT32(333u, plan.outputs[0].frequencyHz);
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_NO_TARGET_CHANNEL,
                            plan.outputs[0].targetChannel);

    for (uint8_t i = 0; i < 10u; ++i) {
        const outputCandidateOutput_t *output = &plan.outputs[i + 1u];

        TEST_ASSERT_EQUAL_UINT8(expectedServoSourceS[i], output->sourceS);
        TEST_ASSERT_EQUAL_INT8(expectedServoPins[i], output->pin);
        TEST_ASSERT_EQUAL_UINT8((uint8_t)(i + 1u), output->hardwareChannel);
        TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_DOMAIN_SERVO,
                                output->domain);
        TEST_ASSERT_EQUAL_UINT32(50u, output->frequencyHz);
        TEST_ASSERT_EQUAL_UINT8(i, output->targetChannel);
        TEST_ASSERT_EQUAL_INT8((int8_t)expectedServoSourceS[i],
                               plan.servoSourceS[i]);
    }
    TEST_ASSERT_EQUAL_INT8(OUTPUT_CANDIDATE_SOURCE_NONE,
                           plan.servoSourceS[10]);
}

static void test_twelve_channel_cap_and_unassigned_servos(void)
{
    outputCandidateInput_t input = makeInput();
    outputCandidatePlan_t plan;
    static const uint8_t expected[] = {
        0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11,
    };

    input.motorRequested = 1u;
    setSequentialServoRules(&input, 0u, 11u);
    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    assertSourceSequence(&plan, expected, 12u);
    TEST_ASSERT_EQUAL_UINT8(11u, plan.servoRequested);
    TEST_ASSERT_EQUAL_UINT8(11u, plan.servoAssigned);
    TEST_ASSERT_EQUAL_UINT8(0u, plan.unassignedServoCount);
    TEST_ASSERT_FALSE(plan.motorMissing);
    TEST_ASSERT_EQUAL_STRING("", plan.error);

    input = makeInput();
    input.motorRequested = 1u;
    setSequentialServoRules(&input, 0u, 14u);
    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    assertSourceSequence(&plan, expected, 12u);
    TEST_ASSERT_EQUAL_UINT8(14u, plan.servoRequested);
    TEST_ASSERT_EQUAL_UINT8(11u, plan.servoAssigned);
    TEST_ASSERT_EQUAL_UINT8(3u, plan.unassignedServoCount);
    TEST_ASSERT_FALSE(plan.motorMissing);
    TEST_ASSERT_TRUE(plan.frequencyValid);
    TEST_ASSERT_EQUAL_STRING("", plan.error);
    TEST_ASSERT_EQUAL_INT8(1, plan.servoSourceS[0]);
    TEST_ASSERT_EQUAL_INT8(11, plan.servoSourceS[10]);
    TEST_ASSERT_EQUAL_INT8(OUTPUT_CANDIDATE_SOURCE_NONE,
                           plan.servoSourceS[11]);
    TEST_ASSERT_EQUAL_INT8(OUTPUT_CANDIDATE_SOURCE_NONE,
                           plan.servoSourceS[12]);
    TEST_ASSERT_EQUAL_INT8(OUTPUT_CANDIDATE_SOURCE_NONE,
                           plan.servoSourceS[13]);
}

static void test_motor_missing_reports_error_without_reuse(void)
{
    outputCandidateInput_t input = makeInput();
    outputCandidatePlan_t plan;

    for (uint8_t i = 0; i < TEST_CANDIDATE_COUNT; ++i) {
        input.claims[i] = OUTPUT_CANDIDATE_CLAIM_LED_STRIP;
    }
    input.motorRequested = 1u;
    TEST_ASSERT_FALSE(outputCandidateResolve(&input, &plan));
    TEST_ASSERT_TRUE(plan.motorMissing);
    TEST_ASSERT_EQUAL_UINT8(1u, plan.motorRequested);
    TEST_ASSERT_EQUAL_UINT8(0u, plan.motorAssigned);
    TEST_ASSERT_EQUAL_UINT8(0u, plan.activeCount);
    TEST_ASSERT_NOT_NULL(strstr(plan.error, "motor"));

    input = makeInput();
    input.motorRequested = 13u;
    TEST_ASSERT_FALSE(outputCandidateResolve(&input, &plan));
    TEST_ASSERT_TRUE(plan.motorMissing);
    TEST_ASSERT_EQUAL_UINT8(13u, plan.motorRequested);
    TEST_ASSERT_EQUAL_UINT8(12u, plan.motorAssigned);
    TEST_ASSERT_EQUAL_UINT8(12u, plan.activeCount);
    TEST_ASSERT_NOT_NULL(strstr(plan.error, "motor"));
    for (uint8_t i = 0; i < plan.activeCount; ++i) {
        TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_DOMAIN_MOTOR,
                                plan.outputs[i].domain);
        TEST_ASSERT_EQUAL_UINT8(i, plan.outputs[i].sourceS);
    }

    input = makeInput();
    for (uint8_t i = 0; i < 14u; ++i) {
        input.claims[i] = OUTPUT_CANDIDATE_CLAIM_ADC;
    }
    input.motorRequested = 2u;
    TEST_ASSERT_FALSE(outputCandidateResolve(&input, &plan));
    TEST_ASSERT_TRUE(plan.motorMissing);
    TEST_ASSERT_EQUAL_UINT8(2u, plan.motorRequested);
    TEST_ASSERT_EQUAL_UINT8(1u, plan.motorAssigned);
    TEST_ASSERT_EQUAL_UINT8(1u, plan.activeCount);
    TEST_ASSERT_EQUAL_UINT8(14u, plan.outputs[0].sourceS);
    TEST_ASSERT_EQUAL_INT8(3, plan.outputs[0].pin);
}

static void test_servo_target_channels_deduped_and_sorted(void)
{
    outputCandidateInput_t input = makeInput();
    outputCandidatePlan_t plan;
    static const uint8_t rules[] = { 5, 0, 3, 5, 0, 15, 3 };
    static const uint8_t expectedTargets[] = { 0, 3, 5, 15 };

    input.servoRuleCount = (uint8_t)sizeof(rules);
    memcpy(input.servoRuleTargets, rules, sizeof(rules));
    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    TEST_ASSERT_EQUAL_UINT8(4u, plan.servoRequested);
    TEST_ASSERT_EQUAL_UINT8(4u, plan.servoAssigned);
    TEST_ASSERT_EQUAL_UINT8(0u, plan.unassignedServoCount);
    TEST_ASSERT_EQUAL_UINT8(4u, plan.activeCount);
    TEST_ASSERT_EQUAL_UINT8(0u, plan.outputs[0].sourceS);
    TEST_ASSERT_EQUAL_INT8(20, plan.outputs[0].pin);
    for (uint8_t i = 0; i < plan.activeCount; ++i) {
        TEST_ASSERT_EQUAL_UINT8(expectedTargets[i],
                                plan.outputs[i].targetChannel);
        TEST_ASSERT_EQUAL_UINT8(i, plan.outputs[i].sourceS);
        TEST_ASSERT_EQUAL_INT8((int8_t)i, plan.servoSourceS[expectedTargets[i]]);
    }
    TEST_ASSERT_EQUAL_INT8(OUTPUT_CANDIDATE_SOURCE_NONE,
                           plan.servoSourceS[1]);
    TEST_ASSERT_EQUAL_INT8(OUTPUT_CANDIDATE_SOURCE_NONE,
                           plan.servoSourceS[4]);
    TEST_ASSERT_EQUAL_INT8(OUTPUT_CANDIDATE_SOURCE_NONE,
                           plan.servoSourceS[14]);
}

static void test_zero_and_multiple_motors_ordering(void)
{
    outputCandidateInput_t input = makeInput();
    outputCandidatePlan_t plan;
    static const uint8_t sparseRules[] = { 4, 2 };

    input.servoRuleCount = (uint8_t)sizeof(sparseRules);
    memcpy(input.servoRuleTargets, sparseRules, sizeof(sparseRules));
    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    TEST_ASSERT_EQUAL_UINT8(0u, plan.motorRequested);
    TEST_ASSERT_EQUAL_UINT8(0u, plan.motorAssigned);
    TEST_ASSERT_EQUAL_UINT8(2u, plan.servoRequested);
    TEST_ASSERT_EQUAL_UINT8(2u, plan.activeCount);
    TEST_ASSERT_EQUAL_UINT8(2u, plan.outputs[0].targetChannel);
    TEST_ASSERT_EQUAL_UINT8(0u, plan.outputs[0].sourceS);
    TEST_ASSERT_EQUAL_UINT8(4u, plan.outputs[1].targetChannel);
    TEST_ASSERT_EQUAL_UINT8(1u, plan.outputs[1].sourceS);

    input = makeInput();
    input.motorRequested = 2u;
    setSequentialServoRules(&input, 0u, 1u);
    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    TEST_ASSERT_EQUAL_UINT8(2u, plan.motorAssigned);
    TEST_ASSERT_EQUAL_UINT8(1u, plan.servoAssigned);
    TEST_ASSERT_EQUAL_UINT8(3u, plan.activeCount);
    TEST_ASSERT_EQUAL_UINT8(0u, plan.outputs[0].sourceS);
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_DOMAIN_MOTOR,
                            plan.outputs[0].domain);
    TEST_ASSERT_EQUAL_UINT8(1u, plan.outputs[1].sourceS);
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_DOMAIN_MOTOR,
                            plan.outputs[1].domain);
    TEST_ASSERT_EQUAL_UINT8(2u, plan.outputs[2].sourceS);
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_DOMAIN_SERVO,
                            plan.outputs[2].domain);
    TEST_ASSERT_EQUAL_UINT8(0u, plan.outputs[2].targetChannel);
}

static void test_frequency_grouping_333hz_and_50hz_valid(void)
{
    outputCandidateInput_t input = makeInput();
    outputCandidatePlan_t plan;
    char error[OUTPUT_CANDIDATE_ERROR_LEN] = "not empty";

    input.motorRequested = 1u;
    setSequentialServoRules(&input, 0u, 11u);
    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    TEST_ASSERT_TRUE(plan.frequencyValid);
    TEST_ASSERT_EQUAL_UINT8(12u, plan.activeCount);
    TEST_ASSERT_EQUAL_UINT32(333u, plan.outputs[0].frequencyHz);
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_DOMAIN_MOTOR,
                            plan.outputs[0].domain);
    for (uint8_t i = 1u; i < plan.activeCount; ++i) {
        TEST_ASSERT_EQUAL_UINT32(50u, plan.outputs[i].frequencyHz);
        TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_DOMAIN_SERVO,
                                plan.outputs[i].domain);
    }
    TEST_ASSERT_TRUE(outputCandidateValidateFrequency(plan.outputs,
                                                      plan.activeCount,
                                                      error, sizeof(error)));
    TEST_ASSERT_EQUAL_STRING("", error);

    {
        static const uint32_t fourGroups[] = { 50, 60, 70, 80, 50, 60 };
        outputCandidateOutput_t outputs[6];

        fillOutputs(outputs, 6u, fourGroups);
        TEST_ASSERT_TRUE(outputCandidateValidateFrequency(outputs, 6u,
                                                          error,
                                                          sizeof(error)));
    }
    {
        static const uint32_t pairedMcpwm[] = {
            50, 50, 50, 50, 50, 50, 50, 100, 200, 50, 100, 200,
        };
        outputCandidateOutput_t outputs[12];

        fillOutputs(outputs, 12u, pairedMcpwm);
        TEST_ASSERT_TRUE(outputCandidateValidateFrequency(outputs, 12u,
                                                          error,
                                                          sizeof(error)));
    }
}

static void test_frequency_rejects_too_many_ledc_groups(void)
{
    static const uint32_t frequencies[] = { 50, 60, 70, 80, 90 };
    outputCandidateOutput_t outputs[5];
    char error[OUTPUT_CANDIDATE_ERROR_LEN] = "";

    fillOutputs(outputs, 5u, frequencies);
    TEST_ASSERT_FALSE(outputCandidateValidateFrequency(outputs, 5u,
                                                       error,
                                                       sizeof(error)));
    TEST_ASSERT_NOT_NULL(strstr(error, "too many LEDC frequency groups"));
}

static void test_frequency_rejects_shared_operator_mismatch(void)
{
    static const uint32_t frequencies[] = {
        50, 50, 50, 50, 50, 50, 50, 50, 50, 333,
    };
    outputCandidateOutput_t outputs[10];
    char error[OUTPUT_CANDIDATE_ERROR_LEN] = "";

    fillOutputs(outputs, 10u, frequencies);
    TEST_ASSERT_FALSE(outputCandidateValidateFrequency(outputs, 10u,
                                                       error,
                                                       sizeof(error)));
    TEST_ASSERT_NOT_NULL(strstr(error, "shared MCPWM operator"));
}

static void test_frequency_rejects_zero_and_illegal_frequency(void)
{
    static const uint32_t zeroFrequency[] = { 0 };
    static const uint32_t illegalFrequency[] = { 1000001 };
    outputCandidateOutput_t outputs[2];
    char error[OUTPUT_CANDIDATE_ERROR_LEN] = "";

    fillOutputs(outputs, 1u, zeroFrequency);
    TEST_ASSERT_FALSE(outputCandidateValidateFrequency(outputs, 1u,
                                                       error,
                                                       sizeof(error)));
    TEST_ASSERT_NOT_NULL(strstr(error, "frequency is zero"));

    fillOutputs(outputs, 1u, illegalFrequency);
    TEST_ASSERT_FALSE(outputCandidateValidateFrequency(outputs, 1u,
                                                       error,
                                                       sizeof(error)));
    TEST_ASSERT_NOT_NULL(strstr(error, "frequency has no period"));

    {
        outputCandidateInput_t input = makeInput();
        outputCandidatePlan_t plan;

        input.motorRequested = 1u;
        input.motorFrequencyHz = 0u;
        TEST_ASSERT_FALSE(outputCandidateResolve(&input, &plan));
        TEST_ASSERT_FALSE(plan.frequencyValid);
        TEST_ASSERT_NOT_NULL(strstr(plan.error, "frequency is zero"));
    }
}

static void test_frequency_rejects_active_count_over_twelve(void)
{
    outputCandidateOutput_t outputs[13];
    uint32_t frequencies[13];
    char error[OUTPUT_CANDIDATE_ERROR_LEN] = "";

    for (uint8_t i = 0; i < 13u; ++i) {
        frequencies[i] = 50u;
    }
    fillOutputs(outputs, 13u, frequencies);
    TEST_ASSERT_FALSE(outputCandidateValidateFrequency(outputs, 13u,
                                                       error,
                                                       sizeof(error)));
    TEST_ASSERT_NOT_NULL(strstr(error, "exceeds hardware limit"));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_candidate_table_fixture_s1_to_s15);
    RUN_TEST(test_candidate_table_capacity_sixteen_and_overflow);
    RUN_TEST(test_uart_duplex_claims_both_directions);
    RUN_TEST(test_uart_half_duplex_claims_both_directions);
    RUN_TEST(test_uart_simplex_rx_claims_only_rx);
    RUN_TEST(test_uart_simplex_tx_claims_only_tx);
    RUN_TEST(test_unconfigured_port_releases_candidates);
    RUN_TEST(test_led_claims_control_s6_and_s7);
    RUN_TEST(test_adc_claims_only_enabled_channels);
    RUN_TEST(test_non_i2c_claims_keep_s14_and_s15_free);
    RUN_TEST(test_n5_working_example);
    RUN_TEST(test_twelve_channel_cap_and_unassigned_servos);
    RUN_TEST(test_motor_missing_reports_error_without_reuse);
    RUN_TEST(test_servo_target_channels_deduped_and_sorted);
    RUN_TEST(test_zero_and_multiple_motors_ordering);
    RUN_TEST(test_frequency_grouping_333hz_and_50hz_valid);
    RUN_TEST(test_frequency_rejects_too_many_ledc_groups);
    RUN_TEST(test_frequency_rejects_shared_operator_mismatch);
    RUN_TEST(test_frequency_rejects_zero_and_illegal_frequency);
    RUN_TEST(test_frequency_rejects_active_count_over_twelve);
    return UNITY_END();
}
