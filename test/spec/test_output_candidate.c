/*
 * Pure candidate S output resolver/allocator host tests.
 *
 * These tests exercise only main/pwm/output_candidate.c: no ESP-IDF, no HAL
 * calls and no TARGET macros.  The S1..S14 fixture mirrors the FC_C6_NOGYRO
 * candidate table (GPIO20..GPIO3, no GPIO16/17), including the grouped
 * virtual timer compatibility mapping, allowed usage bits and injected boot
 * claims.
 */
#include "unity.h"

#include "pwm/output_candidate.h"
#include "pwm/servo_protocol.h"

#include <string.h>

#define TEST_CANDIDATE_COUNT 14u

void setUp(void)
{
}

void tearDown(void)
{
}

static const outputCandidateDescriptor_t s_fixtureCandidates[] = {
    { 20, OUTPUT_CANDIDATE_CAP_PWM, 0,
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO },
    { 19, OUTPUT_CANDIDATE_CAP_PWM, 1,
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO },
    { 18, OUTPUT_CANDIDATE_CAP_PWM, 1,
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO },
    { 14, OUTPUT_CANDIDATE_CAP_PWM, 1,
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO },
    { 9,  OUTPUT_CANDIDATE_CAP_PWM, 1,
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO },
    { 0,  OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_ADC, 2,
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO },
    { 1,  OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_ADC, 2,
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO },
    { 8,  OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_LED_STRIP, 3,
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO |
          OUTPUT_CANDIDATE_USE_LED },
    { 4,  OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_UART_RX, 4,
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO },
    { 5,  OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_UART_TX, 4,
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO },
    { 6,  OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_UART_TX, 5,
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO },
    { 7,  OUTPUT_CANDIDATE_CAP_PWM | OUTPUT_CANDIDATE_CAP_UART_RX, 5,
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO },
    { 2,  OUTPUT_CANDIDATE_CAP_PWM, 6,
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO },
    { 3,  OUTPUT_CANDIDATE_CAP_PWM, 6,
      OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO },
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

static void assertZeroPlan(const outputCandidatePlan_t *plan)
{
    TEST_ASSERT_EQUAL_UINT8(0u, plan->activeCount);
    TEST_ASSERT_EQUAL_UINT8(0u, plan->motorRequested);
    TEST_ASSERT_EQUAL_UINT8(0u, plan->motorAssigned);
    TEST_ASSERT_EQUAL_UINT8(0u, plan->servoRequested);
    TEST_ASSERT_EQUAL_UINT8(0u, plan->servoAssigned);
    TEST_ASSERT_EQUAL_UINT8(0u, plan->unassignedServoCount);
    TEST_ASSERT_EQUAL_UINT8(0u, plan->servoProtocol);
    TEST_ASSERT_EQUAL_UINT8(0u, plan->servoMinTarget);
    TEST_ASSERT_FALSE(plan->motorMissing);
    TEST_ASSERT_FALSE(plan->frequencyValid);
    for (uint8_t i = 0; i < OUTPUT_CANDIDATE_MAX_ACTIVE; ++i) {
        TEST_ASSERT_EQUAL_INT8(0, plan->outputs[i].pin);
        TEST_ASSERT_EQUAL_UINT8(0u, plan->outputs[i].sourceS);
        TEST_ASSERT_EQUAL_UINT8(0u, plan->outputs[i].hardwareChannel);
        TEST_ASSERT_EQUAL_UINT8(0u, plan->outputs[i].domain);
        TEST_ASSERT_EQUAL_UINT8(0u, plan->outputs[i].targetChannel);
        TEST_ASSERT_EQUAL_UINT32(0u, plan->outputs[i].frequencyHz);
        TEST_ASSERT_FALSE(plan->outputs[i].hasRule);
    }
    for (uint8_t i = 0; i < OUTPUT_CANDIDATE_MAX_SERVO_TARGETS; ++i) {
        TEST_ASSERT_EQUAL_INT8(OUTPUT_CANDIDATE_SOURCE_NONE,
                               plan->servoSourceS[i]);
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

static void test_candidate_table_fixture_s1_to_s14(void)
{
    static const int8_t expectedPins[TEST_CANDIDATE_COUNT] = {
        20, 19, 18, 14, 9, 0, 1, 8, 4, 5, 6, 7, 2, 3,
    };
    static const uint8_t expectedTimers[TEST_CANDIDATE_COUNT] = {
        0, 1, 1, 1, 1, 2, 2, 3, 4, 4, 5, 5, 6, 6,
    };

    TEST_ASSERT_EQUAL_UINT8(16u, OUTPUT_CANDIDATE_CAPACITY);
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
        TEST_ASSERT_EQUAL_UINT8(expectedTimers[i], descriptor->virtualTimer);
        TEST_ASSERT_TRUE(descriptor->virtualTimer <= 6u);
        TEST_ASSERT_EQUAL_HEX16(
            (uint16_t)(OUTPUT_CANDIDATE_USE_MOTOR |
                       OUTPUT_CANDIDATE_USE_SERVO |
                       (i == 7u ? OUTPUT_CANDIDATE_USE_LED : 0u)),
            descriptor->allowedUsage);
        TEST_ASSERT_NOT_EQUAL_INT8(15, descriptor->pin);
        TEST_ASSERT_NOT_EQUAL_INT8(16, descriptor->pin);
        TEST_ASSERT_NOT_EQUAL_INT8(17, descriptor->pin);
        TEST_ASSERT_TRUE((descriptor->capabilities &
                          OUTPUT_CANDIDATE_CAP_PWM) != 0u);
        TEST_ASSERT_EQUAL_HEX16(0u, descriptor->capabilities &
                                       (OUTPUT_CANDIDATE_CAP_STATUS_LED |
                                        OUTPUT_CANDIDATE_CAP_I2C));
    }

    TEST_ASSERT_TRUE((s_fixtureCandidates[5].capabilities &
                      OUTPUT_CANDIDATE_CAP_ADC) != 0u);
    TEST_ASSERT_TRUE((s_fixtureCandidates[6].capabilities &
                      OUTPUT_CANDIDATE_CAP_ADC) != 0u);
    TEST_ASSERT_TRUE((s_fixtureCandidates[7].capabilities &
                      OUTPUT_CANDIDATE_CAP_LED_STRIP) != 0u);
    TEST_ASSERT_TRUE((s_fixtureCandidates[8].capabilities &
                      OUTPUT_CANDIDATE_CAP_UART_RX) != 0u);
    TEST_ASSERT_TRUE((s_fixtureCandidates[9].capabilities &
                      OUTPUT_CANDIDATE_CAP_UART_TX) != 0u);
    TEST_ASSERT_TRUE((s_fixtureCandidates[10].capabilities &
                      OUTPUT_CANDIDATE_CAP_UART_TX) != 0u);
    TEST_ASSERT_TRUE((s_fixtureCandidates[11].capabilities &
                      OUTPUT_CANDIDATE_CAP_UART_RX) != 0u);
    TEST_ASSERT_EQUAL_HEX16(OUTPUT_CANDIDATE_CAP_PWM,
                            s_fixtureCandidates[12].capabilities);
    TEST_ASSERT_EQUAL_HEX16(OUTPUT_CANDIDATE_CAP_PWM,
                            s_fixtureCandidates[13].capabilities);

    TEST_ASSERT_EQUAL_UINT8(1u, s_fixtureCandidates[1].virtualTimer);
    TEST_ASSERT_EQUAL_UINT8(1u, s_fixtureCandidates[4].virtualTimer);
    TEST_ASSERT_EQUAL_UINT8(5u, s_fixtureCandidates[11].virtualTimer);
    TEST_ASSERT_EQUAL_UINT8(6u, s_fixtureCandidates[12].virtualTimer);
    TEST_ASSERT_EQUAL_UINT8(6u, s_fixtureCandidates[13].virtualTimer);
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
    candidates[14].pin = 16;
    candidates[14].capabilities = OUTPUT_CANDIDATE_CAP_PWM;
    candidates[14].virtualTimer = 14u;
    candidates[14].allowedUsage = OUTPUT_CANDIDATE_USE_MOTOR |
                                  OUTPUT_CANDIDATE_USE_SERVO;
    candidates[15].pin = 17;
    candidates[15].capabilities = OUTPUT_CANDIDATE_CAP_PWM;
    candidates[15].virtualTimer = 15u;
    candidates[15].allowedUsage = OUTPUT_CANDIDATE_USE_MOTOR |
                                  OUTPUT_CANDIDATE_USE_SERVO;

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
    TEST_ASSERT_EQUAL_INT8(17, plan.outputs[0].pin);
    TEST_ASSERT_EQUAL_UINT8(15u, plan.outputs[0].sourceS);

    input = makeInput();
    input.table = &table17;
    TEST_ASSERT_EQUAL_UINT8(0u, outputCandidateTableCount(&table17));
    TEST_ASSERT_NULL(outputCandidateTableAt(&table17, 0u));
    TEST_ASSERT_FALSE(outputCandidateResolve(&input, &plan));
    TEST_ASSERT_NOT_NULL(strstr(plan.error, "capacity"));
}

static void test_invalid_inputs_produce_zero_plan_and_exact_errors(void)
{
    outputCandidateInput_t input = makeInput();
    outputCandidatePlan_t plan;

    TEST_ASSERT_FALSE(outputCandidateResolve(NULL, &plan));
    assertZeroPlan(&plan);
    TEST_ASSERT_EQUAL_STRING("invalid input", plan.error);

    input.table = NULL;
    TEST_ASSERT_FALSE(outputCandidateResolve(&input, &plan));
    assertZeroPlan(&plan);
    TEST_ASSERT_EQUAL_STRING("invalid input", plan.error);

    input = makeInput();
    input.servoRuleCount = (uint8_t)(OUTPUT_CANDIDATE_MAX_SERVO_RULES + 1u);
    TEST_ASSERT_FALSE(outputCandidateResolve(&input, &plan));
    assertZeroPlan(&plan);
    TEST_ASSERT_EQUAL_STRING("servo rule count exceeds capacity", plan.error);

    input = makeInput();
    input.motorRequested = 1u;
    input.servoRuleCount = 2u;
    input.servoRuleTargets[0] = 1u;
    input.servoRuleTargets[1] = OUTPUT_CANDIDATE_MAX_SERVO_TARGETS;
    TEST_ASSERT_FALSE(outputCandidateResolve(&input, &plan));
    assertZeroPlan(&plan);
    TEST_ASSERT_EQUAL_STRING("servo targetChannel out of range", plan.error);
}

static void test_uart_duplex_claims_both_directions(void)
{
    outputCandidateInput_t input = makeInput();
    outputCandidatePlan_t plan;
    static const uint8_t expected[] = {
        0, 1, 2, 3, 4, 5, 6, 7, 12, 13,
    };

    input.claims[8] = OUTPUT_CANDIDATE_CLAIM_UART_TX;  /* S9 LP UART TX */
    input.claims[9] = OUTPUT_CANDIDATE_CLAIM_UART_RX;  /* S10 LP UART RX */
    input.claims[10] = OUTPUT_CANDIDATE_CLAIM_UART_TX; /* S11 UART1 TX */
    input.claims[11] = OUTPUT_CANDIDATE_CLAIM_UART_RX; /* S12 UART1 RX */
    setSequentialServoRules(&input, 0u, 10u);

    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    assertSourceSequence(&plan, expected, 10u);
    for (uint8_t i = 0; i < plan.activeCount; ++i) {
        TEST_ASSERT_NOT_EQUAL_UINT8(8u, plan.outputs[i].sourceS);
        TEST_ASSERT_NOT_EQUAL_UINT8(9u, plan.outputs[i].sourceS);
        TEST_ASSERT_NOT_EQUAL_UINT8(10u, plan.outputs[i].sourceS);
        TEST_ASSERT_NOT_EQUAL_UINT8(11u, plan.outputs[i].sourceS);
        TEST_ASSERT_TRUE(plan.outputs[i].hasRule);
    }
}

static void test_uart_half_duplex_claims_both_directions(void)
{
    outputCandidateInput_t input = makeInput();
    outputCandidatePlan_t plan;
    static const uint8_t expected[] = {
        0, 1, 2, 3, 4, 5, 6, 7, 8, 9,
    };

    input.claims[10] = OUTPUT_CANDIDATE_CLAIM_UART_TX; /* S11 UART1 TX */
    input.claims[11] = OUTPUT_CANDIDATE_CLAIM_UART_RX; /* S12 UART1 RX */
    setSequentialServoRules(&input, 0u, 10u);

    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    assertSourceSequence(&plan, expected, 10u);
}

static void test_uart_simplex_rx_claims_only_rx(void)
{
    outputCandidateInput_t input = makeInput();
    outputCandidatePlan_t plan;
    static const uint8_t expected[] = {
        0, 1, 2, 3, 4, 5, 6, 7, 8, 10,
    };

    input.claims[9] = OUTPUT_CANDIDATE_CLAIM_UART_RX;  /* S10 LP UART RX */
    input.claims[11] = OUTPUT_CANDIDATE_CLAIM_UART_RX; /* S12 UART1 RX */
    setSequentialServoRules(&input, 0u, 10u);

    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    assertSourceSequence(&plan, expected, 10u);
    TEST_ASSERT_EQUAL_INT8(8, plan.servoSourceS[8]);
    TEST_ASSERT_EQUAL_INT8(10, plan.servoSourceS[9]);
}

static void test_uart_simplex_tx_claims_only_tx(void)
{
    outputCandidateInput_t input = makeInput();
    outputCandidatePlan_t plan;
    static const uint8_t expected[] = {
        0, 1, 2, 3, 4, 5, 6, 7, 9,
    };

    input.claims[8] = OUTPUT_CANDIDATE_CLAIM_UART_TX;  /* S9 LP UART TX */
    input.claims[10] = OUTPUT_CANDIDATE_CLAIM_UART_TX; /* S11 UART1 TX */
    setSequentialServoRules(&input, 0u, 9u);

    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    assertSourceSequence(&plan, expected, 9u);
    TEST_ASSERT_EQUAL_INT8(9, plan.servoSourceS[8]);
}

static void test_unconfigured_port_releases_candidates(void)
{
    outputCandidateInput_t input = makeInput();
    outputCandidatePlan_t plan;
    static const uint8_t withClaimsExpected[] = {
        0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 12,
    };
    static const uint8_t releasedExpected[] = {
        0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10,
    };

    input.claims[10] = OUTPUT_CANDIDATE_CLAIM_UART_TX;
    input.claims[11] = OUTPUT_CANDIDATE_CLAIM_UART_RX;
    setSequentialServoRules(&input, 0u, 11u);
    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    assertSourceSequence(&plan, withClaimsExpected, 11u);

    input.claims[10] = OUTPUT_CANDIDATE_CLAIM_FREE;
    input.claims[11] = OUTPUT_CANDIDATE_CLAIM_FREE;
    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    assertSourceSequence(&plan, releasedExpected, 11u);
}

static void test_led_claim_controls_s8(void)
{
    outputCandidateInput_t input = makeInput();
    outputCandidatePlan_t plan;
    static const uint8_t claimedExpected[] = {
        0, 1, 2, 3, 4, 5, 6, 8, 9,
    };
    static const uint8_t releasedExpected[] = {
        0, 1, 2, 3, 4, 5, 6, 7,
    };

    input.claims[7] = OUTPUT_CANDIDATE_CLAIM_LED_STRIP; /* S8 GPIO8 */
    setSequentialServoRules(&input, 0u, 9u);
    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    assertSourceSequence(&plan, claimedExpected, 9u);

    input.claims[7] = OUTPUT_CANDIDATE_CLAIM_FREE;
    setSequentialServoRules(&input, 0u, 8u);
    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    assertSourceSequence(&plan, releasedExpected, 8u);
}

static void test_adc_claims_only_enabled_channels(void)
{
    outputCandidateInput_t input = makeInput();
    outputCandidatePlan_t plan;
    static const uint8_t vbatOnlyExpected[] = {
        0, 1, 2, 3, 4, 6, 7, 8, 9, 10, 11, 12,
    };
    static const uint8_t bothExpected[] = {
        0, 1, 2, 3, 4, 7, 8, 9, 10, 11, 12, 13,
    };

    input.claims[5] = OUTPUT_CANDIDATE_CLAIM_ADC; /* S6 VBAT GPIO0 */
    setSequentialServoRules(&input, 0u, 12u);
    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    assertSourceSequence(&plan, vbatOnlyExpected, 12u);

    input.claims[6] = OUTPUT_CANDIDATE_CLAIM_ADC; /* S7 CURRENT GPIO1 */
    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    assertSourceSequence(&plan, bothExpected, 12u);

    input.claims[5] = OUTPUT_CANDIDATE_CLAIM_FREE;
    input.claims[6] = OUTPUT_CANDIDATE_CLAIM_FREE;
    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    TEST_ASSERT_EQUAL_UINT8(11u, plan.outputs[11].sourceS);
}

static void test_plain_pwm_tail_remains_free_without_i2c_claims(void)
{
    outputCandidateInput_t input = makeInput();
    outputCandidatePlan_t plan;
    static const uint8_t expected[] = {
        0, 1, 2, 3, 4, 12, 13,
    };

    input.claims[5] = OUTPUT_CANDIDATE_CLAIM_ADC;        /* S6 */
    input.claims[6] = OUTPUT_CANDIDATE_CLAIM_ADC;        /* S7 */
    input.claims[7] = OUTPUT_CANDIDATE_CLAIM_LED_STRIP;  /* S8 */
    input.claims[8] = OUTPUT_CANDIDATE_CLAIM_UART_TX;    /* S9 */
    input.claims[9] = OUTPUT_CANDIDATE_CLAIM_UART_RX;    /* S10 */
    input.claims[10] = OUTPUT_CANDIDATE_CLAIM_UART_TX;   /* S11 */
    input.claims[11] = OUTPUT_CANDIDATE_CLAIM_UART_RX;   /* S12 */
    setSequentialServoRules(&input, 0u, 7u);

    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    assertSourceSequence(&plan, expected, 7u);
    TEST_ASSERT_EQUAL_UINT8(12u, plan.outputs[5].sourceS);
    TEST_ASSERT_EQUAL_UINT8(13u, plan.outputs[6].sourceS);
    TEST_ASSERT_EQUAL_INT8(2, plan.outputs[5].pin);
    TEST_ASSERT_EQUAL_INT8(3, plan.outputs[6].pin);
    TEST_ASSERT_EQUAL_UINT8(12u, plan.outputs[5].sourceS);
    TEST_ASSERT_EQUAL_UINT8(13u, plan.outputs[6].sourceS);
    TEST_ASSERT_EQUAL_HEX16(OUTPUT_CANDIDATE_CAP_PWM,
                            s_fixtureCandidates[12].capabilities);
    TEST_ASSERT_EQUAL_HEX16(OUTPUT_CANDIDATE_CAP_PWM,
                            s_fixtureCandidates[13].capabilities);
}

static void test_n5_working_example(void)
{
    outputCandidateInput_t input = makeInput();
    outputCandidatePlan_t plan;
    static const uint8_t expectedServoSourceS[] = {
        1, 2, 3, 4, 6, 8, 9, 12, 13,
    };
    static const int8_t expectedServoPins[] = {
        19, 18, 14, 9, 1, 4, 5, 2, 3,
    };

    input.claims[5] = OUTPUT_CANDIDATE_CLAIM_ADC;        /* S6 GPIO0 */
    input.claims[7] = OUTPUT_CANDIDATE_CLAIM_LED_STRIP;  /* S8 GPIO8 */
    input.claims[10] = OUTPUT_CANDIDATE_CLAIM_UART_TX;   /* S11 GPIO6 */
    input.claims[11] = OUTPUT_CANDIDATE_CLAIM_UART_RX;   /* S12 GPIO7 */
    input.motorRequested = 1u;
    setSequentialServoRules(&input, 0u, 11u);

    TEST_ASSERT_FALSE(outputCandidateResolve(&input, &plan));
    TEST_ASSERT_TRUE(plan.frequencyValid);
    TEST_ASSERT_FALSE(plan.motorMissing);
    TEST_ASSERT_NOT_NULL(strstr(plan.error, "servo"));
    TEST_ASSERT_EQUAL_UINT8(10u, plan.activeCount);
    TEST_ASSERT_EQUAL_UINT8(1u, plan.motorRequested);
    TEST_ASSERT_EQUAL_UINT8(1u, plan.motorAssigned);
    TEST_ASSERT_EQUAL_UINT8(11u, plan.servoRequested);
    TEST_ASSERT_EQUAL_UINT8(9u, plan.servoAssigned);
    TEST_ASSERT_EQUAL_UINT8(2u, plan.unassignedServoCount);

    TEST_ASSERT_EQUAL_UINT8(0u, plan.outputs[0].sourceS);
    TEST_ASSERT_EQUAL_INT8(20, plan.outputs[0].pin);
    TEST_ASSERT_EQUAL_UINT8(0u, plan.outputs[0].hardwareChannel);
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_DOMAIN_MOTOR,
                            plan.outputs[0].domain);
    TEST_ASSERT_EQUAL_UINT32(333u, plan.outputs[0].frequencyHz);
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_NO_TARGET_CHANNEL,
                            plan.outputs[0].targetChannel);

    for (uint8_t i = 0; i < 9u; ++i) {
        const outputCandidateOutput_t *output = &plan.outputs[i + 1u];

        TEST_ASSERT_EQUAL_UINT8(expectedServoSourceS[i], output->sourceS);
        TEST_ASSERT_EQUAL_INT8(expectedServoPins[i], output->pin);
        TEST_ASSERT_EQUAL_UINT8((uint8_t)(i + 1u), output->hardwareChannel);
        TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_DOMAIN_SERVO,
                                output->domain);
        TEST_ASSERT_EQUAL_UINT32(50u, output->frequencyHz);
        TEST_ASSERT_EQUAL_UINT8(i, output->targetChannel);
        TEST_ASSERT_TRUE(output->hasRule);
        TEST_ASSERT_EQUAL_INT8((int8_t)expectedServoSourceS[i],
                               plan.servoSourceS[i]);
    }
    TEST_ASSERT_EQUAL_INT8(OUTPUT_CANDIDATE_SOURCE_NONE,
                           plan.servoSourceS[9]);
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
    for (uint8_t i = 1u; i < 12u; ++i) {
        TEST_ASSERT_TRUE(plan.outputs[i].hasRule);
    }

    input = makeInput();
    input.motorRequested = 1u;
    setSequentialServoRules(&input, 0u, 14u);
    TEST_ASSERT_FALSE(outputCandidateResolve(&input, &plan));
    assertSourceSequence(&plan, expected, 12u);
    TEST_ASSERT_EQUAL_UINT8(14u, plan.servoRequested);
    TEST_ASSERT_EQUAL_UINT8(11u, plan.servoAssigned);
    TEST_ASSERT_EQUAL_UINT8(3u, plan.unassignedServoCount);
    TEST_ASSERT_FALSE(plan.motorMissing);
    TEST_ASSERT_TRUE(plan.frequencyValid);
    TEST_ASSERT_NOT_NULL(strstr(plan.error, "servo"));
    TEST_ASSERT_EQUAL_INT8(1, plan.servoSourceS[0]);
    TEST_ASSERT_EQUAL_INT8(11, plan.servoSourceS[10]);
    TEST_ASSERT_EQUAL_INT8(OUTPUT_CANDIDATE_SOURCE_NONE,
                           plan.servoSourceS[11]);
    TEST_ASSERT_EQUAL_INT8(OUTPUT_CANDIDATE_SOURCE_NONE,
                           plan.servoSourceS[12]);
    TEST_ASSERT_EQUAL_INT8(OUTPUT_CANDIDATE_SOURCE_NONE,
                           plan.servoSourceS[13]);
    for (uint8_t i = 0; i < 12u; ++i) {
        TEST_ASSERT_EQUAL_UINT8(i, plan.outputs[i].sourceS);
        TEST_ASSERT_EQUAL_UINT8(i, plan.outputs[i].hardwareChannel);
    }
    for (uint8_t i = 1u; i < 12u; ++i) {
        TEST_ASSERT_TRUE(plan.outputs[i].hasRule);
    }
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
    for (uint8_t i = 0; i < TEST_CANDIDATE_COUNT - 1u; ++i) {
        input.claims[i] = OUTPUT_CANDIDATE_CLAIM_ADC;
    }
    input.motorRequested = 2u;
    TEST_ASSERT_FALSE(outputCandidateResolve(&input, &plan));
    TEST_ASSERT_TRUE(plan.motorMissing);
    TEST_ASSERT_EQUAL_UINT8(2u, plan.motorRequested);
    TEST_ASSERT_EQUAL_UINT8(1u, plan.motorAssigned);
    TEST_ASSERT_EQUAL_UINT8(1u, plan.activeCount);
    TEST_ASSERT_EQUAL_UINT8(13u, plan.outputs[0].sourceS);
    TEST_ASSERT_EQUAL_INT8(3, plan.outputs[0].pin);
}

static void test_servo_span_gaps_and_shortage_no_dedupe(void)
{
    outputCandidateInput_t input = makeInput();
    outputCandidatePlan_t plan;
    static const uint8_t rules[] = { 5, 0, 3, 5, 0, 15, 3 };

    input.servoRuleCount = (uint8_t)sizeof(rules);
    memcpy(input.servoRuleTargets, rules, sizeof(rules));
    TEST_ASSERT_FALSE(outputCandidateResolve(&input, &plan));
    TEST_ASSERT_EQUAL_UINT8(16u, plan.servoRequested);
    TEST_ASSERT_EQUAL_UINT8(12u, plan.servoAssigned);
    TEST_ASSERT_EQUAL_UINT8(4u, plan.unassignedServoCount);
    TEST_ASSERT_EQUAL_UINT8(12u, plan.activeCount);
    TEST_ASSERT_NOT_NULL(strstr(plan.error, "servo"));
    for (uint8_t i = 0; i < 12u; ++i) {
        const outputCandidateOutput_t *output = &plan.outputs[i];

        TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_DOMAIN_SERVO,
                                output->domain);
        TEST_ASSERT_EQUAL_UINT8(i, output->sourceS);
        TEST_ASSERT_EQUAL_UINT8(i, output->hardwareChannel);
        TEST_ASSERT_EQUAL_UINT8(i, output->targetChannel);
        TEST_ASSERT_EQUAL_INT8((int8_t)i, plan.servoSourceS[i]);
        TEST_ASSERT_EQUAL_UINT8(i == 0u || i == 3u || i == 5u ? 1u : 0u,
                                output->hasRule ? 1u : 0u);
    }
    TEST_ASSERT_EQUAL_INT8(OUTPUT_CANDIDATE_SOURCE_NONE,
                           plan.servoSourceS[12]);
    TEST_ASSERT_EQUAL_INT8(OUTPUT_CANDIDATE_SOURCE_NONE,
                           plan.servoSourceS[13]);
    TEST_ASSERT_EQUAL_INT8(OUTPUT_CANDIDATE_SOURCE_NONE,
                           plan.servoSourceS[14]);
    TEST_ASSERT_EQUAL_INT8(OUTPUT_CANDIDATE_SOURCE_NONE,
                           plan.servoSourceS[15]);
}

static void test_servo_min_offset_and_multi_rule_same_target(void)
{
    outputCandidateInput_t input = makeInput();
    outputCandidatePlan_t plan;
    static const uint8_t duplicateRules[] = { 2, 2 };
    static const uint8_t spanRules[] = { 2, 4, 2 };

    input.servoRuleCount = (uint8_t)sizeof(duplicateRules);
    memcpy(input.servoRuleTargets, duplicateRules, sizeof(duplicateRules));
    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    TEST_ASSERT_EQUAL_UINT8(0u, plan.motorRequested);
    TEST_ASSERT_EQUAL_UINT8(1u, plan.servoRequested);
    TEST_ASSERT_EQUAL_UINT8(1u, plan.servoAssigned);
    TEST_ASSERT_EQUAL_UINT8(0u, plan.unassignedServoCount);
    TEST_ASSERT_EQUAL_UINT8(1u, plan.activeCount);
    TEST_ASSERT_EQUAL_UINT8(0u, plan.outputs[0].sourceS);
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_DOMAIN_SERVO,
                            plan.outputs[0].domain);
    TEST_ASSERT_EQUAL_UINT8(2u, plan.outputs[0].targetChannel);
    TEST_ASSERT_TRUE(plan.outputs[0].hasRule);
    TEST_ASSERT_EQUAL_INT8(0, plan.servoSourceS[2]);
    TEST_ASSERT_EQUAL_INT8(OUTPUT_CANDIDATE_SOURCE_NONE,
                           plan.servoSourceS[0]);
    TEST_ASSERT_EQUAL_INT8(OUTPUT_CANDIDATE_SOURCE_NONE,
                           plan.servoSourceS[1]);

    input = makeInput();
    input.servoRuleCount = (uint8_t)sizeof(spanRules);
    memcpy(input.servoRuleTargets, spanRules, sizeof(spanRules));
    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    TEST_ASSERT_EQUAL_UINT8(3u, plan.servoRequested);
    TEST_ASSERT_EQUAL_UINT8(3u, plan.servoAssigned);
    TEST_ASSERT_EQUAL_UINT8(3u, plan.activeCount);
    TEST_ASSERT_EQUAL_UINT8(2u, plan.outputs[0].targetChannel);
    TEST_ASSERT_EQUAL_UINT8(3u, plan.outputs[1].targetChannel);
    TEST_ASSERT_EQUAL_UINT8(4u, plan.outputs[2].targetChannel);
    TEST_ASSERT_TRUE(plan.outputs[0].hasRule);
    TEST_ASSERT_FALSE(plan.outputs[1].hasRule);
    TEST_ASSERT_TRUE(plan.outputs[2].hasRule);
    TEST_ASSERT_EQUAL_INT8(0, plan.servoSourceS[2]);
    TEST_ASSERT_EQUAL_INT8(1, plan.servoSourceS[3]);
    TEST_ASSERT_EQUAL_INT8(2, plan.servoSourceS[4]);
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
    TEST_ASSERT_EQUAL_UINT8(3u, plan.servoRequested);
    TEST_ASSERT_EQUAL_UINT8(3u, plan.servoAssigned);
    TEST_ASSERT_EQUAL_UINT8(3u, plan.activeCount);
    TEST_ASSERT_EQUAL_UINT8(2u, plan.outputs[0].targetChannel);
    TEST_ASSERT_EQUAL_UINT8(0u, plan.outputs[0].sourceS);
    TEST_ASSERT_TRUE(plan.outputs[0].hasRule);
    TEST_ASSERT_EQUAL_UINT8(3u, plan.outputs[1].targetChannel);
    TEST_ASSERT_EQUAL_UINT8(1u, plan.outputs[1].sourceS);
    TEST_ASSERT_FALSE(plan.outputs[1].hasRule);
    TEST_ASSERT_EQUAL_UINT8(4u, plan.outputs[2].targetChannel);
    TEST_ASSERT_EQUAL_UINT8(2u, plan.outputs[2].sourceS);
    TEST_ASSERT_TRUE(plan.outputs[2].hasRule);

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
    TEST_ASSERT_TRUE(plan.outputs[2].hasRule);
}

static void test_allowed_usage_and_single_scan_no_backtrack(void)
{
    static const outputCandidateDescriptor_t descriptors[] = {
        { 10, OUTPUT_CANDIDATE_CAP_PWM, 0, OUTPUT_CANDIDATE_USE_LED },
        { 11, OUTPUT_CANDIDATE_CAP_PWM, 1, OUTPUT_CANDIDATE_USE_SERVO },
        { 12, OUTPUT_CANDIDATE_CAP_PWM, 2,
          OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO },
        { 13, OUTPUT_CANDIDATE_CAP_PWM, 3,
          OUTPUT_CANDIDATE_USE_MOTOR | OUTPUT_CANDIDATE_USE_SERVO },
    };
    static const outputCandidateTable_t table = {
        descriptors,
        (uint8_t)(sizeof(descriptors) / sizeof(descriptors[0])),
    };
    outputCandidateInput_t input = makeInput();
    outputCandidatePlan_t plan;

    input.table = &table;
    input.motorRequested = 1u;
    setSequentialServoRules(&input, 0u, 1u);
    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    TEST_ASSERT_EQUAL_UINT8(1u, plan.motorAssigned);
    TEST_ASSERT_EQUAL_UINT8(1u, plan.servoAssigned);
    TEST_ASSERT_EQUAL_UINT8(2u, plan.activeCount);
    TEST_ASSERT_EQUAL_UINT8(2u, plan.outputs[0].sourceS);
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_DOMAIN_MOTOR,
                            plan.outputs[0].domain);
    TEST_ASSERT_EQUAL_UINT8(3u, plan.outputs[1].sourceS);
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_DOMAIN_SERVO,
                            plan.outputs[1].domain);
    TEST_ASSERT_EQUAL_UINT8(0u, plan.outputs[1].targetChannel);
    TEST_ASSERT_TRUE(plan.outputs[1].hasRule);
    TEST_ASSERT_EQUAL_INT8(3, plan.servoSourceS[0]);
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
        TEST_ASSERT_EQUAL_UINT8(1u, plan.activeCount);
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

static void test_repeated_solve_is_deterministic(void)
{
    outputCandidateInput_t input = makeInput();
    outputCandidatePlan_t first;
    outputCandidatePlan_t second;
    static const uint8_t rules[] = { 4, 2 };

    input.claims[0] = OUTPUT_CANDIDATE_CLAIM_ADC;
    input.motorRequested = 1u;
    input.servoRuleCount = (uint8_t)sizeof(rules);
    memcpy(input.servoRuleTargets, rules, sizeof(rules));

    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &first));
    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &second));
    TEST_ASSERT_EQUAL_MEMORY(&first, &second, sizeof(first));
}

static void test_pure_sbus_requires_no_servo_timer_slots(void)
{
    outputCandidateInput_t input = makeInput();
    outputCandidatePlan_t plan;

    input.motorRequested = 1u;
    setSequentialServoRules(&input, 0u, 16u);
    for (uint8_t i = 1u; i < TEST_CANDIDATE_COUNT; ++i) {
        input.claims[i] = OUTPUT_CANDIDATE_CLAIM_ADC;
    }
    input.servoProtocol = SERVO_PROTOCOL_SBUS;

    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    TEST_ASSERT_EQUAL_UINT8(1u, plan.activeCount);
    TEST_ASSERT_EQUAL_UINT8(1u, plan.motorAssigned);
    TEST_ASSERT_EQUAL_UINT8(16u, plan.servoRequested);
    TEST_ASSERT_EQUAL_UINT8(16u, plan.servoAssigned);
    TEST_ASSERT_EQUAL_UINT8(0u, plan.unassignedServoCount);
    TEST_ASSERT_EQUAL_UINT8(SERVO_PROTOCOL_SBUS, plan.servoProtocol);
    TEST_ASSERT_EQUAL_UINT8(0u, plan.servoMinTarget);
    TEST_ASSERT_FALSE(plan.motorMissing);
    TEST_ASSERT_TRUE(plan.frequencyValid);
    TEST_ASSERT_EQUAL_STRING("", plan.error);
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_CANDIDATE_DOMAIN_MOTOR,
                            plan.outputs[0].domain);
    for (uint8_t i = 0u; i < OUTPUT_CANDIDATE_MAX_SERVO_TARGETS; ++i) {
        TEST_ASSERT_EQUAL_INT8(OUTPUT_CANDIDATE_SOURCE_NONE,
                               plan.servoSourceS[i]);
    }
}

static void test_pure_sbus_without_mixer_demand_is_valid(void)
{
    outputCandidateInput_t input = makeInput();
    outputCandidatePlan_t plan;

    input.servoProtocol = SERVO_PROTOCOL_SBUS;
    TEST_ASSERT_TRUE(outputCandidateResolve(&input, &plan));
    TEST_ASSERT_EQUAL_UINT8(0u, plan.activeCount);
    TEST_ASSERT_EQUAL_UINT8(0u, plan.servoRequested);
    TEST_ASSERT_EQUAL_UINT8(0u, plan.servoAssigned);
    TEST_ASSERT_EQUAL_UINT8(0u, plan.unassignedServoCount);
    TEST_ASSERT_EQUAL_UINT8(SERVO_PROTOCOL_SBUS, plan.servoProtocol);
    TEST_ASSERT_TRUE(plan.frequencyValid);
    TEST_ASSERT_EQUAL_STRING("", plan.error);
}

static void test_sbus_pwm_still_needs_servo_pwm_slots(void)
{
    outputCandidateInput_t input = makeInput();
    outputCandidatePlan_t plan;

    input.motorRequested = 1u;
    setSequentialServoRules(&input, 0u, 16u);
    input.servoProtocol = SERVO_PROTOCOL_SBUS_PWM;

    TEST_ASSERT_FALSE(outputCandidateResolve(&input, &plan));
    TEST_ASSERT_EQUAL_UINT8(12u, plan.activeCount);
    TEST_ASSERT_EQUAL_UINT8(16u, plan.servoRequested);
    TEST_ASSERT_EQUAL_UINT8(11u, plan.servoAssigned);
    TEST_ASSERT_EQUAL_UINT8(5u, plan.unassignedServoCount);
    TEST_ASSERT_EQUAL_UINT8(SERVO_PROTOCOL_SBUS_PWM, plan.servoProtocol);
    TEST_ASSERT_EQUAL_UINT8(0u, plan.servoMinTarget);
    TEST_ASSERT_NOT_NULL(strstr(plan.error, "servo"));
}

static void test_invalid_servo_protocol_is_rejected(void)
{
    outputCandidateInput_t input = makeInput();
    outputCandidatePlan_t plan;

    input.servoProtocol = 3u;
    TEST_ASSERT_FALSE(outputCandidateResolve(&input, &plan));
    assertZeroPlan(&plan);
    TEST_ASSERT_EQUAL_STRING("servo protocol out of range", plan.error);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_candidate_table_fixture_s1_to_s14);
    RUN_TEST(test_candidate_table_capacity_sixteen_and_overflow);
    RUN_TEST(test_invalid_inputs_produce_zero_plan_and_exact_errors);
    RUN_TEST(test_uart_duplex_claims_both_directions);
    RUN_TEST(test_uart_half_duplex_claims_both_directions);
    RUN_TEST(test_uart_simplex_rx_claims_only_rx);
    RUN_TEST(test_uart_simplex_tx_claims_only_tx);
    RUN_TEST(test_unconfigured_port_releases_candidates);
    RUN_TEST(test_led_claim_controls_s8);
    RUN_TEST(test_adc_claims_only_enabled_channels);
    RUN_TEST(test_plain_pwm_tail_remains_free_without_i2c_claims);
    RUN_TEST(test_n5_working_example);
    RUN_TEST(test_twelve_channel_cap_and_unassigned_servos);
    RUN_TEST(test_motor_missing_reports_error_without_reuse);
    RUN_TEST(test_servo_span_gaps_and_shortage_no_dedupe);
    RUN_TEST(test_servo_min_offset_and_multi_rule_same_target);
    RUN_TEST(test_zero_and_multiple_motors_ordering);
    RUN_TEST(test_allowed_usage_and_single_scan_no_backtrack);
    RUN_TEST(test_frequency_grouping_333hz_and_50hz_valid);
    RUN_TEST(test_frequency_rejects_too_many_ledc_groups);
    RUN_TEST(test_frequency_rejects_shared_operator_mismatch);
    RUN_TEST(test_frequency_rejects_zero_and_illegal_frequency);
    RUN_TEST(test_frequency_rejects_active_count_over_twelve);
    RUN_TEST(test_repeated_solve_is_deterministic);
    RUN_TEST(test_pure_sbus_requires_no_servo_timer_slots);
    RUN_TEST(test_pure_sbus_without_mixer_demand_is_valid);
    RUN_TEST(test_sbus_pwm_still_needs_servo_pwm_slots);
    RUN_TEST(test_invalid_servo_protocol_is_rejected);
    return UNITY_END();
}
