/* SPDX-License-Identifier: GPL-3.0 */

/*
 * Rate dynamics tests (control P4).
 *
 * main/control/rate_dynamics.c is an integer port of iNav 8.0.0
 * src/main/flight/rate_dynamics.c (calculateK 29-47, applyRateDynamics 49-84).
 * The oracle below is the official float formula re-written in double,
 * independently of the fixed-point implementation: it keeps the official
 * variable names and expression order so it can be compared against the
 * source line by line.
 *
 * This target does not link main/fc/controlrate_profile.c, so the TU provides
 * controlRateProfileActive() backed by a test-owned profile.
 *
 * RATE_DYNAMICS_TOLERANCE_Q16 is the single acceptance bound for every
 * non-default comparison: one Q16.16 LSB of the returned command.
 */
#include "unity.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "control/rate_dynamics.h"
#include "fc/controlrate_profile.h"

static const double RATE_DYNAMICS_TOLERANCE_Q16 = 1.0;

static controlRateConfig_t s_testProfile;

const controlRateConfig_t *controlRateProfileActive(void)
{
    return &s_testProfile;
}

typedef struct {
    double iterm[3];
    double lastRcCommandData[3];
} oracleState_t;

static void profileSetDefault(controlRateConfig_t *profile)
{
    memset(profile, 0, sizeof(*profile));
    profile->rateDynamics.sensitivityCenter = 100;
    profile->rateDynamics.sensitivityEnd = 100;
    profile->rateDynamics.correctionCenter = 10;
    profile->rateDynamics.correctionEnd = 10;
    profile->rateDynamics.weightCenter = 0;
    profile->rateDynamics.weightEnd = 0;
}

static void profileSet(controlRateConfig_t *profile, uint8_t sensCenter,
                       uint8_t sensEnd, uint8_t corrCenter, uint8_t corrEnd,
                       uint8_t weightCenter, uint8_t weightEnd)
{
    profileSetDefault(profile);
    profile->rateDynamics.sensitivityCenter = sensCenter;
    profile->rateDynamics.sensitivityEnd = sensEnd;
    profile->rateDynamics.correctionCenter = corrCenter;
    profile->rateDynamics.correctionEnd = corrEnd;
    profile->rateDynamics.weightCenter = weightCenter;
    profile->rateDynamics.weightEnd = weightEnd;
}

/* iNav flight/rate_dynamics.c:29-47. */
static double oracleCalculateK(double k, double dT)
{
    if (k == 0.0) {
        return 0.0;
    }
    return k / (62.5 * dT * (1.0 - k) + k);
}

/* iNav flight/rate_dynamics.c:49-84, one call. */
static double oracleApply(double rcCommandIn, int axis, double dT,
                          const controlRateConfig_t *profile,
                          oracleState_t *state)
{
    double rcCommand = rcCommandIn;

    if (profile->rateDynamics.sensitivityCenter != 100 ||
        profile->rateDynamics.sensitivityEnd != 100 ||
        profile->rateDynamics.weightCenter > 0 ||
        profile->rateDynamics.weightEnd > 0) {
        double pterm_centerStick;
        double pterm_endStick;
        double pterm;
        double iterm_centerStick;
        double iterm_endStick;
        double dterm_centerStick;
        double dterm_endStick;
        double dterm;
        double rcCommandPercent;
        double rcCommandError;
        double inverseRcCommandPercent;

        rcCommandPercent = fabs(rcCommand) / 500.0;
        inverseRcCommandPercent = 1.0 - rcCommandPercent;

        pterm_centerStick =
            inverseRcCommandPercent * rcCommand *
            (profile->rateDynamics.sensitivityCenter / 100.0);
        pterm_endStick = rcCommandPercent * rcCommand *
                         (profile->rateDynamics.sensitivityEnd / 100.0);
        pterm = pterm_centerStick + pterm_endStick;
        rcCommandError = rcCommand - (pterm + state->iterm[axis]);
        rcCommand = pterm;

        iterm_centerStick = inverseRcCommandPercent * rcCommandError *
                            oracleCalculateK(
                                profile->rateDynamics.correctionCenter / 100.0,
                                dT);
        iterm_endStick = rcCommandPercent * rcCommandError *
                         oracleCalculateK(
                             profile->rateDynamics.correctionEnd / 100.0, dT);
        state->iterm[axis] += iterm_centerStick + iterm_endStick;
        rcCommand = rcCommand + state->iterm[axis];

        dterm_centerStick =
            inverseRcCommandPercent *
            (state->lastRcCommandData[axis] - rcCommand) *
            oracleCalculateK(profile->rateDynamics.weightCenter / 100.0, dT);
        dterm_endStick = rcCommandPercent *
                         (state->lastRcCommandData[axis] - rcCommand) *
                         oracleCalculateK(profile->rateDynamics.weightEnd / 100.0,
                                          dT);
        dterm = dterm_centerStick + dterm_endStick;
        rcCommand = rcCommand + dterm;

        state->lastRcCommandData[axis] = rcCommand;
    }
    return rcCommand;
}

static double q16ToUnits(q16_t value)
{
    return (double)value / 65536.0;
}

static double errorToQ16(double actualUnits, double expectedUnits)
{
    return fabs(actualUnits - expectedUnits) * 65536.0;
}

static void runOracleSequence(const controlRateConfig_t *profile, int axis,
                              const int32_t *commands, size_t count,
                              uint32_t dtUs, const char *label)
{
    oracleState_t oracle;
    double maxErrorQ16 = 0.0;

    memset(&oracle, 0, sizeof(oracle));
    rateDynamicsReset();

    for (size_t i = 0; i < count; ++i) {
        double dT = (double)dtUs / 1000000.0;
        double expected = oracleApply(commands[i], axis, dT, profile, &oracle);
        q16_t actual = rateDynamicsApply(commands[i], axis, dtUs);
        double errorQ16 = errorToQ16(q16ToUnits(actual), expected);

        if (errorQ16 > maxErrorQ16) {
            maxErrorQ16 = errorQ16;
        }
        TEST_ASSERT_TRUE_MESSAGE(
            errorQ16 <= RATE_DYNAMICS_TOLERANCE_Q16,
            "rate dynamics output differs from the official float oracle");
        TEST_ASSERT_TRUE_MESSAGE(
            errorToQ16(q16ToUnits(rateDynamicsGetLastCommand((uint8_t)axis)),
                       oracle.lastRcCommandData[axis]) <=
                RATE_DYNAMICS_TOLERANCE_Q16,
            "rate dynamics lastRcCommandData differs from the oracle");
    }
    printf("%s: max error %.4f Q16 LSB\n", label, maxErrorQ16);
}

static const int32_t s_sweep[] = {
    0,   50,  100, 150, 200, 250, 300, 350, 400, 450, 500,
    -50, -100, -150, -200, -250, -300, -350, -400, -450, -500,
    125, -375, 275, -225, 500, 500, 0,   0,   -500, -500};

void setUp(void)
{
    profileSetDefault(&s_testProfile);
    rateDynamicsReset();
}

void tearDown(void)
{
}

static void test_defaults_are_bit_exact_identity_and_mutate_no_state(void)
{
    uint32_t seed = 12345U;
    int32_t maxOutput = 0;

    profileSetDefault(&s_testProfile);
    rateDynamicsReset();

    for (int tick = 0; tick < 600; ++tick) {
        int32_t rc;
        uint8_t axis = (uint8_t)(tick % RATE_DYNAMICS_AXIS_COUNT);
        q16_t out;

        seed = seed * 1103515245U + 12345U;
        rc = (int32_t)((seed >> 8) % 1001U) - 500;
        if (rc > maxOutput) {
            maxOutput = rc;
        }
        out = rateDynamicsApply(rc, axis, 2500U);
        TEST_ASSERT_EQUAL_INT32((int32_t)rc * Q16_ONE, out);
    }
    TEST_ASSERT_TRUE(maxOutput > 0);
    for (uint8_t axis = 0; axis < RATE_DYNAMICS_AXIS_COUNT; ++axis) {
        TEST_ASSERT_EQUAL_INT32(0, rateDynamicsGetIterm(axis));
        TEST_ASSERT_EQUAL_INT32(0, rateDynamicsGetLastCommand(axis));
    }
}

static void test_defaults_after_active_curve_keep_the_live_state(void)
{
    q16_t itermBefore;
    q16_t lastBefore;

    profileSet(&s_testProfile, 120, 80, 60, 40, 50, 50);
    rateDynamicsApply(400, 0, 2500U);
    rateDynamicsApply(400, 0, 2500U);

    itermBefore = rateDynamicsGetIterm(0);
    lastBefore = rateDynamicsGetLastCommand(0);
    TEST_ASSERT_TRUE(itermBefore != 0 || lastBefore != 0);

    profileSetDefault(&s_testProfile);
    TEST_ASSERT_EQUAL_INT32((int32_t)321 * Q16_ONE,
                            rateDynamicsApply(321, 0, 2500U));
    TEST_ASSERT_EQUAL_INT32(itermBefore, rateDynamicsGetIterm(0));
    TEST_ASSERT_EQUAL_INT32(lastBefore, rateDynamicsGetLastCommand(0));
}

static void test_out_of_range_axis_is_identity_and_mutates_no_state(void)
{
    profileSet(&s_testProfile, 150, 50, 80, 20, 70, 30);
    TEST_ASSERT_EQUAL_INT32(123 * Q16_ONE,
                            rateDynamicsApply(123, 7, 2500U));
    for (uint8_t axis = 0; axis < RATE_DYNAMICS_AXIS_COUNT; ++axis) {
        TEST_ASSERT_EQUAL_INT32(0, rateDynamicsGetIterm(axis));
        TEST_ASSERT_EQUAL_INT32(0, rateDynamicsGetLastCommand(axis));
    }
}

static void test_sensitivity_curve_matches_oracle(void)
{
    profileSet(&s_testProfile, 150, 50, 10, 10, 0, 0);
    runOracleSequence(&s_testProfile, 0, s_sweep,
                      sizeof(s_sweep) / sizeof(s_sweep[0]), 2500U,
                      "sensitivity 150/50");
}

static void test_correction_curve_matches_oracle(void)
{
    profileSet(&s_testProfile, 100, 100, 80, 20, 0, 0);
    runOracleSequence(&s_testProfile, 1, s_sweep,
                      sizeof(s_sweep) / sizeof(s_sweep[0]), 2500U,
                      "correction 80/20");
}

static void test_weight_curve_matches_oracle(void)
{
    profileSet(&s_testProfile, 120, 80, 50, 50, 70, 30);
    runOracleSequence(&s_testProfile, 2, s_sweep,
                      sizeof(s_sweep) / sizeof(s_sweep[0]), 2500U,
                      "weight 70/30");
}

static void test_full_curve_extremes_match_oracle(void)
{
    profileSet(&s_testProfile, 25, 175, 10, 95, 95, 95);
    runOracleSequence(&s_testProfile, 0, s_sweep,
                      sizeof(s_sweep) / sizeof(s_sweep[0]), 2500U,
                      "extremes 25/175 10/95 95/95");
}

static void test_variable_tick_interval_matches_oracle(void)
{
    const uint32_t periods[] = {1000U, 2000U, 4000U, 2500U, 5000U, 10000U};
    oracleState_t oracle;
    double maxErrorQ16 = 0.0;

    profileSet(&s_testProfile, 140, 60, 70, 30, 40, 60);
    memset(&oracle, 0, sizeof(oracle));
    rateDynamicsReset();

    for (size_t i = 0; i < sizeof(s_sweep) / sizeof(s_sweep[0]); ++i) {
        uint32_t dtUs = periods[i % (sizeof(periods) / sizeof(periods[0]))];
        double expected =
            oracleApply(s_sweep[i], 0, (double)dtUs / 1000000.0, &s_testProfile,
                        &oracle);
        double errorQ16 = errorToQ16(
            q16ToUnits(rateDynamicsApply(s_sweep[i], 0, dtUs)), expected);

        if (errorQ16 > maxErrorQ16) {
            maxErrorQ16 = errorQ16;
        }
        TEST_ASSERT_TRUE(errorQ16 <= RATE_DYNAMICS_TOLERANCE_Q16);
    }
    printf("variable dt: max error %.4f Q16 LSB\n", maxErrorQ16);
}

static void test_axes_keep_independent_state(void)
{
    profileSet(&s_testProfile, 150, 50, 80, 20, 70, 30);

    rateDynamicsApply(500, 0, 2500U);
    TEST_ASSERT_TRUE(rateDynamicsGetIterm(0) != 0);
    TEST_ASSERT_EQUAL_INT32(0, rateDynamicsGetIterm(1));
    TEST_ASSERT_EQUAL_INT32(0, rateDynamicsGetIterm(2));

    rateDynamicsApply(-500, 1, 2500U);
    TEST_ASSERT_TRUE(rateDynamicsGetIterm(1) != 0);
    TEST_ASSERT_EQUAL_INT32(0, rateDynamicsGetIterm(2));

    rateDynamicsApply(0, 2, 2500U);
    TEST_ASSERT_EQUAL_INT32(0, rateDynamicsGetIterm(2));
    TEST_ASSERT_EQUAL_INT32(0, rateDynamicsGetLastCommand(2));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_defaults_are_bit_exact_identity_and_mutate_no_state);
    RUN_TEST(test_defaults_after_active_curve_keep_the_live_state);
    RUN_TEST(test_out_of_range_axis_is_identity_and_mutates_no_state);
    RUN_TEST(test_sensitivity_curve_matches_oracle);
    RUN_TEST(test_correction_curve_matches_oracle);
    RUN_TEST(test_weight_curve_matches_oracle);
    RUN_TEST(test_full_curve_extremes_match_oracle);
    RUN_TEST(test_variable_tick_interval_matches_oracle);
    RUN_TEST(test_axes_keep_independent_state);
    return UNITY_END();
}
