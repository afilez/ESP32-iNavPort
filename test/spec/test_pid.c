/*
 * O1 - PID tests.
 *
 * Covers P/I/D/FF individually, the module term clamp, anti-windup, dt
 * handling, reset, the per-item pidBank_t, the MSP2_PID u8 round-trip and the
 * double-precision reference step response.
 *
 * Floats are allowed here only.
 */
#include "unity.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "pid.h"
#include "float_ref.h"

#define Q16(x) ((q16_t)floatRefQ16FromDouble((double)(x)))
#define LIMIT Q16(100.0)

void setUp(void)
{
}

void tearDown(void)
{
}

static double toD(q16_t v)
{
    return floatRefQ16(v);
}

static void assertNear(double got, double want, double tol, const char *what)
{
    char msg[160];

    if (floatRefDiff(got, want) > tol) {
        snprintf(msg, sizeof(msg), "%s got %.6f want %.6f", what, got, want);
        TEST_FAIL_MESSAGE(msg);
    }
}

static void pidTerms(pidTerms_t *terms, double p, double i, double d,
                     double ff)
{
    terms->P = Q16(p);
    terms->I = Q16(i);
    terms->D = Q16(d);
    terms->FF = Q16(ff);
}

static void test_p_only_proportionality(void)
{
    pidState_t state;
    pidTerms_t terms;

    memset(&state, 0, sizeof(state));
    pidTerms(&terms, 2.0, 0.0, 0.0, 0.0);
    pidStateReset(&state);
    TEST_ASSERT_TRUE(state.initialised);

    TEST_ASSERT_EQUAL_INT32(Q16(0.5), pidUpdate(&state, &terms, Q16(0.25), 0, 10000));
    TEST_ASSERT_EQUAL_INT32(Q16(-0.25), pidUpdate(&state, &terms, Q16(-0.125), 0, 10000));
    TEST_ASSERT_EQUAL_INT32(0, pidUpdate(&state, &terms, 0, 0, 10000));
}

static void test_output_saturation_both_rails(void)
{
    pidState_t state;
    pidTerms_t terms;

    memset(&state, 0, sizeof(state));
    pidTerms(&terms, 8.0, 0.0, 0.0, 0.0);
    pidStateReset(&state);

    TEST_ASSERT_EQUAL_INT32(LIMIT, pidUpdate(&state, &terms, Q16(100.0), 0, 10000));
    TEST_ASSERT_EQUAL_INT32(-LIMIT, pidUpdate(&state, &terms, Q16(-100.0), 0, 10000));
}

static void test_i_term_windup_clamp(void)
{
    pidState_t state;
    pidTerms_t terms;

    memset(&state, 0, sizeof(state));
    pidTerms(&terms, 0.0, 1.0, 0.0, 0.0);
    pidStateReset(&state);

    for (int i = 0; i < 2000; i++) {
        q16_t out = pidUpdate(&state, &terms, Q16(1.0), 0, 100000);

        TEST_ASSERT_TRUE(out <= LIMIT);
        TEST_ASSERT_TRUE(state.integ <= LIMIT);
    }
    assertNear(toD(state.integ), 100.0, 1e-3, "integ stuck at the term clamp");
    TEST_ASSERT_EQUAL_INT32(LIMIT, pidUpdate(&state, &terms, Q16(1.0), 0, 100000));

    pidUpdate(&state, &terms, Q16(-1.0), 0, 100000);
    TEST_ASSERT_TRUE(state.integ < LIMIT);
}

static void test_antiwindup_recovery(void)
{
    pidState_t state;
    pidTerms_t terms;
    q16_t out = 0;

    memset(&state, 0, sizeof(state));
    pidTerms(&terms, 0.5, 200.0, 0.0, 0.0);
    pidStateReset(&state);

    for (int i = 0; i < 500; i++) {
        out = pidUpdate(&state, &terms, Q16(1.0), 0, 10000);
    }
    TEST_ASSERT_EQUAL_INT32(LIMIT, out);
    TEST_ASSERT_TRUE(state.integ <= LIMIT);
    TEST_ASSERT_TRUE(state.integ >= 0);

    out = pidUpdate(&state, &terms, Q16(-1.0), 0, 10000);
    TEST_ASSERT_TRUE(state.integ < LIMIT);
    TEST_ASSERT_TRUE(out < LIMIT);
}

static void test_derivative_on_measurement_ramp(void)
{
    pidState_t state;
    pidTerms_t terms;

    memset(&state, 0, sizeof(state));
    pidTerms(&terms, 0.0, 0.0, 1.0, 0.0);
    pidStateReset(&state);

    /* A ramp of measured rate: D = -Dgain * rate, independent of the error. */
    assertNear(toD(pidUpdate(&state, &terms, Q16(1.0), Q16(0.25), 10000)),
               -0.25, 1e-4, "ramp step 1");
    assertNear(toD(pidUpdate(&state, &terms, 0, Q16(0.50), 10000)),
               -0.50, 1e-4, "ramp step 2");
    assertNear(toD(pidUpdate(&state, &terms, Q16(-2.0), Q16(0.75), 10000)),
               -0.75, 1e-4, "ramp step 3");
    TEST_ASSERT_EQUAL_INT32(Q16(0.75), state.prevMeasurement);
    TEST_ASSERT_EQUAL_INT32(Q16(-0.75), state.prevDterm);

    assertNear(toD(pidUpdate(&state, &terms, 0, Q16(-0.5), 10000)),
               0.5, 1e-4, "ramp reversed");
}

static void test_ff_feed_forward_on_setpoint(void)
{
    pidState_t state;
    pidTerms_t terms;

    memset(&state, 0, sizeof(state));
    pidTerms(&terms, 0.0, 0.0, 0.0, 2.0);
    pidStateReset(&state);

    /* FF * (error + rate) = FF * rate setpoint. */
    assertNear(toD(pidUpdate(&state, &terms, 0, Q16(0.5), 10000)),
               1.0, 1e-4, "ff with zero error");
    assertNear(toD(pidUpdate(&state, &terms, Q16(0.25), Q16(0.5), 10000)),
               1.5, 1e-4, "ff with error");
    assertNear(toD(state.prevDterm), 0.0, 1e-9, "d unchanged by ff");
}

static void test_pid_state_reset(void)
{
    pidState_t state;
    pidTerms_t terms;

    memset(&state, 0, sizeof(state));
    pidTerms(&terms, 1.0, 1.0, 0.0, 0.0);
    pidStateReset(&state);

    for (int i = 0; i < 20; i++) {
        pidUpdate(&state, &terms, Q16(1.0), Q16(0.5), 10000);
    }
    TEST_ASSERT_TRUE(state.integ != 0);
    TEST_ASSERT_EQUAL_INT32(Q16(1.0), state.prevError);

    pidStateReset(&state);
    TEST_ASSERT_EQUAL_INT32(0, state.integ);
    TEST_ASSERT_EQUAL_INT32(0, state.prevError);
    TEST_ASSERT_EQUAL_INT32(0, state.prevMeasurement);
    TEST_ASSERT_EQUAL_INT32(0, state.prevDterm);
    TEST_ASSERT_TRUE(state.initialised);

    terms.I = 0;
    TEST_ASSERT_EQUAL_INT32(Q16(0.5), pidUpdate(&state, &terms, Q16(0.5), 0, 10000));
}

static void test_pid_bank_per_item_independence(void)
{
    pidBank_t bank;
    pidState_t state;
    pidTerms_t untouched;

    memset(&bank, 0, sizeof(bank));
    for (int i = 0; i < PID_ITEM_COUNT; i++) {
        bank.pid[i].P = (q16_t)(i + 1);
        bank.pid[i].I = (q16_t)(100 + i);
        bank.pid[i].D = (q16_t)(200 + i);
        bank.pid[i].FF = (q16_t)(300 + i);
    }

    for (int i = 0; i < PID_ITEM_COUNT; i++) {
        TEST_ASSERT_EQUAL_INT32(i + 1, bank.pid[i].P);
        TEST_ASSERT_EQUAL_INT32(100 + i, bank.pid[i].I);
        TEST_ASSERT_EQUAL_INT32(200 + i, bank.pid[i].D);
        TEST_ASSERT_EQUAL_INT32(300 + i, bank.pid[i].FF);
    }

    untouched = bank.pid[PID_POS_HEADING];
    memset(&state, 0, sizeof(state));
    pidStateReset(&state);
    (void)pidUpdate(&state, &bank.pid[PID_ROLL], Q16(1.0), Q16(1.0), 10000);
    TEST_ASSERT_EQUAL_INT32(untouched.P, bank.pid[PID_POS_HEADING].P);
    TEST_ASSERT_EQUAL_INT32(untouched.I, bank.pid[PID_POS_HEADING].I);
    TEST_ASSERT_EQUAL_INT32(untouched.D, bank.pid[PID_POS_HEADING].D);
    TEST_ASSERT_EQUAL_INT32(untouched.FF, bank.pid[PID_POS_HEADING].FF);

    TEST_ASSERT_EQUAL_INT(PID_POS_HEADING, PID_ITEM_COUNT - 1);
    TEST_ASSERT_EQUAL_INT(11, PID_ITEM_COUNT);
}

static void test_wire_roundtrip(void)
{
    static const uint8_t wires[] = {0, 1, 50, 255};

    for (size_t i = 0; i < sizeof(wires) / sizeof(wires[0]); i++) {
        q16_t gain = pidGainFromWire(wires[i]);

        TEST_ASSERT_EQUAL_UINT8(wires[i], pidGainToWire(gain));
    }
    for (int wire = 0; wire <= 255; wire++) {
        TEST_ASSERT_EQUAL_UINT8((uint8_t)wire,
                                pidGainToWire(pidGainFromWire((uint8_t)wire)));
    }

    TEST_ASSERT_EQUAL_INT32(3277, pidGainFromWire(50));
    TEST_ASSERT_EQUAL_UINT8(50, pidGainToWire(3277));
    TEST_ASSERT_EQUAL_UINT8(0, pidGainToWire(0));
    TEST_ASSERT_EQUAL_UINT8(0, pidGainToWire(-Q16_ONE));
    TEST_ASSERT_EQUAL_UINT8(255, pidGainToWire(Q16(0.255)));
    TEST_ASSERT_EQUAL_UINT8(255, pidGainToWire(Q16(1.0)));
}

static void test_zero_dt_holds_state(void)
{
    pidState_t state;
    pidTerms_t terms;
    q16_t first;
    q16_t second;
    q16_t integBefore;

    memset(&state, 0, sizeof(state));
    pidTerms(&terms, 1.0, 1.0, 0.5, 0.5);
    pidStateReset(&state);

    first = pidUpdate(&state, &terms, Q16(1.0), Q16(0.5), 10000);
    integBefore = state.integ;

    second = pidUpdate(&state, &terms, Q16(1.0), Q16(0.5), 0);
    TEST_ASSERT_EQUAL_INT32(integBefore, state.integ);
    TEST_ASSERT_EQUAL_INT32(Q16(1.0), state.prevError);

    /* Zero dt returns P + I and leaves D and FF out of the sum. */
    assertNear(toD(second), 1.0 + toD(integBefore), 1e-4, "zero dt output");
    TEST_ASSERT_TRUE(first != second);
}

static void test_step_response_matches_double_reference(void)
{
    pidState_t state;
    pidTerms_t terms;
    double refInteg = 0.0;
    const double kp = 0.8, ki = 2.0, kd = 0.02;
    const double dtRef = (double)((10000 * 65536) / 1000000) / 65536.0;
    const double err = 1.0;

    memset(&state, 0, sizeof(state));
    pidTerms(&terms, kp, ki, kd, 0.0);
    pidStateReset(&state);

    for (int i = 0; i < 50; i++) {
        double ref;
        double got;

        refInteg += ki * err * dtRef;
        ref = kp * err + refInteg;

        got = toD(pidUpdate(&state, &terms, Q16(err), 0, 10000));
        assertNear(got, ref, 2e-3, "step response vs reference");
    }
    assertNear(toD(state.integ), refInteg, 2e-3, "integrator vs reference");
}

static void test_closed_loop_step_and_overshoot(void)
{
    pidState_t state;
    pidTerms_t terms;
    double rate = 0.0;
    double peak = 0.0;
    double dt = 0.01;
    const double tau = 0.05;
    const double sp = 1.0;

    memset(&state, 0, sizeof(state));
    pidTerms(&terms, 2.0, 2.0, 0.02, 0.0);
    pidStateReset(&state);

    for (int i = 0; i < 600; i++) {
        q16_t out = pidUpdate(&state, &terms, Q16(sp - rate), Q16(rate), 10000);

        rate += dt * (toD(out) - rate) / tau;
        if (rate > peak) {
            peak = rate;
        }
    }
    assertNear(rate, sp, 0.02, "closed loop settle");
    TEST_ASSERT_TRUE(peak < sp * 1.10);
}

static void test_dt_jitter_steady_state_gain(void)
{
    pidState_t state;
    pidTerms_t terms;
    double totalDt = 0.0;
    double reference;

    memset(&state, 0, sizeof(state));
    pidTerms(&terms, 0.0, 2.0, 0.0, 0.0);
    pidStateReset(&state);

    for (int i = 0; i < 100; i++) {
        uint32_t dtUs = (uint32_t)(1000 + ((i * 7) % 19) * 1000);

        totalDt += (double)((uint64_t)dtUs * 65536 / 1000000) / 65536.0;
        pidUpdate(&state, &terms, Q16(1.0), 0, dtUs);
    }
    reference = 2.0 * 1.0 * totalDt;
    assertNear(toD(state.integ), reference, reference * 0.005, "jittered gain");
    TEST_ASSERT_TRUE(totalDt > 0.9);
    TEST_ASSERT_TRUE(totalDt < 1.1);
}

static void test_large_dt_no_overflow(void)
{
    pidState_t state;
    pidTerms_t terms;

    memset(&state, 0, sizeof(state));
    pidTerms(&terms, 0.0, 1.0, 1.0, 0.0);
    pidStateReset(&state);

    assertNear(toD(pidUpdate(&state, &terms, Q16(1.0), Q16(1.0), 100000)),
               0.1 - 1.0, 5e-3, "100 ms dt");
    assertNear(toD(state.integ), 0.1, 5e-3, "100 ms integrator");

    /* Above the clamp the period still behaves as 100000 us. */
    assertNear(toD(pidUpdate(&state, &terms, Q16(1.0), 0, 400000)),
               0.2, 5e-3, "clamped dt");

    pidTerms(&terms, 32767.0, 32767.0, 32767.0, 32767.0);
    pidStateReset(&state);
    TEST_ASSERT_EQUAL_INT32(LIMIT,
                            pidUpdate(&state, &terms, Q16(32767.0), Q16(32767.0), 100000));
    TEST_ASSERT_EQUAL_INT32(-LIMIT,
                            pidUpdate(&state, &terms, Q16(-32767.0), Q16(-32767.0), 100000));
}

static void test_per_axis_limit_bounds_output_and_integrator(void)
{
    pidState_t state;
    pidTerms_t terms;
    const q16_t limit = Q16(30.0);

    memset(&state, 0, sizeof(state));
    pidTerms(&terms, 0.0, 1.0, 0.0, 0.0);
    pidStateReset(&state);
    pidStateSetLimit(&state, limit);

    for (int i = 0; i < 2000; i++) {
        q16_t out = pidUpdate(&state, &terms, Q16(1.0), 0, 100000);

        TEST_ASSERT_TRUE(out <= limit);
        TEST_ASSERT_TRUE(state.integ <= limit);
    }
    assertNear(toD(state.integ), 30.0, 1e-3, "per-axis integrator clamp");
}

static void test_per_axis_limit_clamps_both_rails(void)
{
    pidState_t state;
    pidTerms_t terms;

    memset(&state, 0, sizeof(state));
    pidTerms(&terms, 8.0, 0.0, 0.0, 0.0);
    pidStateReset(&state);
    pidStateSetLimit(&state, Q16(30.0));

    TEST_ASSERT_EQUAL_INT32(Q16(30.0),
                            pidUpdate(&state, &terms, Q16(100.0), 0, 10000));
    TEST_ASSERT_EQUAL_INT32(-Q16(30.0),
                            pidUpdate(&state, &terms, Q16(-100.0), 0, 10000));
}

static void test_reset_preserves_per_axis_limit(void)
{
    pidState_t state;
    pidTerms_t terms;

    memset(&state, 0, sizeof(state));
    pidTerms(&terms, 8.0, 0.0, 0.0, 0.0);
    pidStateReset(&state);
    pidStateSetLimit(&state, Q16(30.0));
    pidStateReset(&state);

    TEST_ASSERT_EQUAL_INT32(Q16(30.0), state.limit);
    TEST_ASSERT_EQUAL_INT32(Q16(30.0),
                            pidUpdate(&state, &terms, Q16(100.0), 0, 10000));
}

static void test_out_of_range_limit_uses_module_default(void)
{
    pidState_t state;

    memset(&state, 0, sizeof(state));
    pidStateSetLimit(&state, Q16(200.0));
    TEST_ASSERT_EQUAL_INT32(0, state.limit);
    pidStateSetLimit(&state, -Q16_ONE);
    TEST_ASSERT_EQUAL_INT32(0, state.limit);
}

static void test_per_axis_limit_applies_to_zero_dt_output(void)
{
    pidState_t state;
    pidTerms_t terms;

    memset(&state, 0, sizeof(state));
    pidTerms(&terms, 8.0, 0.0, 0.0, 0.0);
    pidStateReset(&state);
    pidStateSetLimit(&state, Q16(5.0));

    TEST_ASSERT_EQUAL_INT32(Q16(5.0),
                            pidUpdate(&state, &terms, Q16(100.0), 0, 0));
}

/*
 * iNav flight/pid.c:738-745 applyItermLimiting(): while the limit is active
 * the accumulator is clamped to the magnitude captured on the last unfrozen
 * update; while it is inactive that magnitude follows |integ|.
 */
static void test_iterm_limit_freezes_at_the_captured_magnitude(void)
{
    pidState_t state;
    pidTerms_t terms;
    q16_t frozen;

    memset(&state, 0, sizeof(state));
    pidTerms(&terms, 0.0, 1.0, 0.0, 0.0);
    pidStateReset(&state);

    for (int i = 0; i < 2; i++) {
        pidUpdate(&state, &terms, Q16(1.0), 0, 100000);
    }
    frozen = state.integ;
    TEST_ASSERT_TRUE(frozen > 0);
    TEST_ASSERT_EQUAL_INT32(frozen, state.integLimit);

    pidStateSetItermLimitActive(&state, true);
    for (int i = 0; i < 5; i++) {
        pidUpdate(&state, &terms, Q16(4.0), 0, 100000);
    }
    TEST_ASSERT_EQUAL_INT32(frozen, state.integ);
    TEST_ASSERT_EQUAL_INT32(frozen, state.integLimit);

    for (int i = 0; i < 5; i++) {
        pidUpdate(&state, &terms, Q16(-4.0), 0, 100000);
    }
    TEST_ASSERT_EQUAL_INT32(-frozen, state.integ);

    pidStateSetItermLimitActive(&state, false);
    pidUpdate(&state, &terms, Q16(1.0), 0, 100000);
    TEST_ASSERT_EQUAL_INT32(state.integ >= 0 ? state.integ : -state.integ,
                            state.integLimit);
}

/* Activated before the first step: the frozen magnitude is zero. */
static void test_iterm_limit_active_before_any_windup_holds_zero(void)
{
    pidState_t state;
    pidTerms_t terms;

    memset(&state, 0, sizeof(state));
    pidTerms(&terms, 0.0, 1.0, 0.0, 0.0);
    pidStateReset(&state);

    pidStateSetItermLimitActive(&state, true);
    for (int i = 0; i < 5; i++) {
        pidUpdate(&state, &terms, Q16(4.0), 0, 100000);
    }
    TEST_ASSERT_EQUAL_INT32(0, state.integ);

    pidStateSetItermLimitActive(&state, false);
    pidUpdate(&state, &terms, Q16(1.0), 0, 100000);
    TEST_ASSERT_TRUE(state.integ > 0);
}

static void test_iterm_mixer_unit_conversion_is_the_full_scale(void)
{
    /*
     * P4 equivalence: iNav's errorGyroIf is already in the +-500 mixer domain,
     * this project's integ is in the loop domain whose full authority is
     * pidState_t.limit.  The same physical output (limit) must therefore read
     * 500 in the iNav domain, and a 5-unit autotrim step must be 1 % of it.
     */
    const q16_t limit = Q16(45.0);
    const q16_t step = Q16(5.0);
    pidState_t state;

    TEST_ASSERT_EQUAL_INT32(Q16(500.0), pidItermToMixerUnits(limit, limit));
    TEST_ASSERT_EQUAL_INT32(Q16(50.0),
                            pidItermToMixerUnits(limit / 10, limit));
    /* 5 / 500 of 45 deg = 0.45 deg, Q16.16 truncated like the float cast. */
    TEST_ASSERT_EQUAL_INT32(29491, pidMixerUnitsToIterm(step, limit));

    pidStateReset(&state);
    pidStateSetLimit(&state, limit);
    state.integ = limit;
    state.integLimit = limit;
    pidReduceErrorAccumulator(&state, 5);
    TEST_ASSERT_EQUAL_INT32(limit - 29491, state.integ);
    TEST_ASSERT_EQUAL_INT32(limit - 29491, state.integLimit);

    /* Zero/negative authority cannot be scaled and must not divide. */
    TEST_ASSERT_EQUAL_INT32(0, pidItermToMixerUnits(limit, 0));
    TEST_ASSERT_EQUAL_INT32(0, pidMixerUnitsToIterm(step, 0));
}

/*
 * iNav flight/pid.c:1338-1348: AUTO resolves from the active mixer platform,
 * an explicit value is used unchanged.
 */
static void test_controller_type_auto_selects_by_platform(void)
{
    TEST_ASSERT_EQUAL(PID_TYPE_PIFF,
                      pidControllerTypeSelect(PID_TYPE_AUTO, PLATFORM_AIRPLANE));
    TEST_ASSERT_EQUAL(PID_TYPE_PID,
                      pidControllerTypeSelect(PID_TYPE_AUTO,
                                              PLATFORM_MULTIROTOR));
    TEST_ASSERT_EQUAL(PID_TYPE_PIFF,
                      pidControllerTypeSelect(PID_TYPE_AUTO, PLATFORM_BOAT));
    TEST_ASSERT_EQUAL(PID_TYPE_PIFF,
                      pidControllerTypeSelect(PID_TYPE_AUTO, PLATFORM_ROVER));
    TEST_ASSERT_EQUAL(PID_TYPE_PID,
                      pidControllerTypeSelect(PID_TYPE_AUTO,
                                              PLATFORM_HELICOPTER));
    TEST_ASSERT_EQUAL(PID_TYPE_PID,
                      pidControllerTypeSelect(PID_TYPE_AUTO,
                                              PLATFORM_TRICOPTER));
    TEST_ASSERT_EQUAL(PID_TYPE_PID,
                      pidControllerTypeSelect(PID_TYPE_AUTO, PLATFORM_OTHER));
}

static void test_controller_type_explicit_value_is_used_as_is(void)
{
    TEST_ASSERT_EQUAL(PID_TYPE_PID,
                      pidControllerTypeSelect(PID_TYPE_PID,
                                              PLATFORM_AIRPLANE));
    TEST_ASSERT_EQUAL(PID_TYPE_PIFF,
                      pidControllerTypeSelect(PID_TYPE_PIFF,
                                              PLATFORM_MULTIROTOR));
    TEST_ASSERT_EQUAL(PID_TYPE_NONE,
                      pidControllerTypeSelect(PID_TYPE_NONE,
                                              PLATFORM_AIRPLANE));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_p_only_proportionality);
    RUN_TEST(test_output_saturation_both_rails);
    RUN_TEST(test_i_term_windup_clamp);
    RUN_TEST(test_antiwindup_recovery);
    RUN_TEST(test_derivative_on_measurement_ramp);
    RUN_TEST(test_ff_feed_forward_on_setpoint);
    RUN_TEST(test_pid_state_reset);
    RUN_TEST(test_pid_bank_per_item_independence);
    RUN_TEST(test_wire_roundtrip);
    RUN_TEST(test_zero_dt_holds_state);
    RUN_TEST(test_step_response_matches_double_reference);
    RUN_TEST(test_closed_loop_step_and_overshoot);
    RUN_TEST(test_dt_jitter_steady_state_gain);
    RUN_TEST(test_large_dt_no_overflow);
    RUN_TEST(test_per_axis_limit_bounds_output_and_integrator);
    RUN_TEST(test_per_axis_limit_clamps_both_rails);
    RUN_TEST(test_reset_preserves_per_axis_limit);
    RUN_TEST(test_out_of_range_limit_uses_module_default);
    RUN_TEST(test_per_axis_limit_applies_to_zero_dt_output);
    RUN_TEST(test_iterm_limit_freezes_at_the_captured_magnitude);
    RUN_TEST(test_iterm_limit_active_before_any_windup_holds_zero);
    RUN_TEST(test_iterm_mixer_unit_conversion_is_the_full_scale);
    RUN_TEST(test_controller_type_auto_selects_by_platform);
    RUN_TEST(test_controller_type_explicit_value_is_used_as_is);
    return UNITY_END();
}
