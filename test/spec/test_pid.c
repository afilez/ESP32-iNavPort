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
#define LIMIT Q16(500.0)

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

    for (int i = 0; i < 6000; i++) {
        q16_t out = pidUpdate(&state, &terms, Q16(1.0), 0, 100000);

        TEST_ASSERT_TRUE(out <= LIMIT);
        TEST_ASSERT_TRUE(state.integ <= LIMIT);
    }
    assertNear(toD(state.integ), 500.0, 1e-3, "integ stuck at the term clamp");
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
    pidStateSetLimit(&state, Q16(600.0));
    TEST_ASSERT_EQUAL_INT32(0, state.limit);
    pidStateSetLimit(&state, -Q16_ONE);
    TEST_ASSERT_EQUAL_INT32(0, state.limit);
}

/* The module default and the accepted maximum are the 500-unit mixer domain. */
static void test_module_limit_is_the_mixer_full_authority(void)
{
    pidState_t state;
    pidTerms_t terms;

    memset(&state, 0, sizeof(state));
    pidStateSetLimit(&state, PID_MIXER_FULL_AUTHORITY_Q16);
    TEST_ASSERT_EQUAL_INT32(500L << 16, state.limit);
    TEST_ASSERT_TRUE(state.limit != 0);

    pidTerms(&terms, 1.0, 0.0, 0.0, 0.0);
    pidStateReset(&state);
    TEST_ASSERT_EQUAL_INT32(500L << 16,
                            pidUpdate(&state, &terms, Q16(1000.0), 0, 10000));
    TEST_ASSERT_EQUAL_INT32(-(500L << 16),
                            pidUpdate(&state, &terms, Q16(-1000.0), 0, 10000));
}

/* A default-limit axis saturates at +500/-500, not at the old 100. */
static void test_default_limit_clamps_at_pm_500(void)
{
    pidState_t state;
    pidTerms_t terms;

    memset(&state, 0, sizeof(state));
    pidTerms(&terms, 1.0, 0.0, 0.0, 0.0);
    pidStateReset(&state);

    TEST_ASSERT_EQUAL_INT32(PID_MIXER_FULL_AUTHORITY_Q16,
                            pidUpdate(&state, &terms, Q16(700.0), 0, 10000));
    TEST_ASSERT_EQUAL_INT32(-PID_MIXER_FULL_AUTHORITY_Q16,
                            pidUpdate(&state, &terms, Q16(-700.0), 0, 10000));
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

/*
 * P5 floating-point reference of iNav flight/pid.c:444-470,531-541,753-790,
 * 791-819.  The gains are iNav's wire gains divided by their fixed-point
 * multipliers and then mapped from the +-500 mixer domain into this project's
 * loop domain (full authority = limit), exactly like the production code.
 */
typedef struct {
    double kP, kI, kD, kFF;
} refGains_t;

static double refGaussian(double x, double width)
{
    const double sigma = width / 2.35482;

    return exp(-(x * x) / (2.0 * sigma * sigma));
}

static void refGains(refGains_t *out, double wireP, double wireI, double wireD,
                     double wireFF, double limit, double tpa)
{
    out->kP = wireP / 31.0 * tpa * limit / 500.0;
    out->kI = wireI / 4.0 * tpa * limit / 500.0;
    out->kD = wireD / 1905.0 * tpa * limit / 500.0;
    out->kFF = wireFF / 31.0 * tpa * limit / 500.0;
}

typedef struct {
    double integ;
} refState_t;

static void test_piff_matches_the_float_reference(void)
{
    pidState_t state;
    pidTerms_t terms;
    pidFixedWingGains_t gains;
    pidFixedWingRateConfig_t config;
    refState_t refState = { 0.0 };
    refGains_t ref;

    memset(&state, 0, sizeof(state));
    terms.P = pidGainFromWire(50);
    terms.I = pidGainFromWire(10);
    terms.D = pidGainFromWire(5);
    terms.FF = pidGainFromWire(20);
    pidStateReset(&state);
    pidStateSetLimit(&state, Q16(45.0));

    pidFixedWingGainsUpdate(&gains, &terms, Q16(45.0), Q16(1.0));
    memset(&config, 0, sizeof(config));
    config.maxRate = Q16(200.0);
    config.itermLockTimeMaxMs = 500;
    config.itermLockRateLimit = 40;
    config.itermLockEngageThreshold = 10;
    config.itermLimitPercent = 33;
    refGains(&ref, 50.0, 10.0, 5.0, 20.0, 45.0, 1.0);

    /*
     * Pinned iNav values (float, loop domain): first step with
     * rateTarget 20 deg/s, rate 5 deg/s, dt 10 ms, attenuation 0.8408964.
     *   P 1.830984  I 0.028380  D -0.099318  FF 1.161290 -> 2.921336
     */
    {
        double got = toD(pidApplyFixedWingRateController(
            &state, &gains, Q16(20.0), Q16(5.0), 10000, 1000, &config));

        assertNear(got, 2.921336, 0.01, "first PIFF step vs pinned iNav value");
    }

    /* Five steps against the double reference (rate ramps 5..13 deg/s). */
    {
        double prevRate = 0.0;

        pidStateReset(&state);
        refState.integ = 0.0;
        for (int i = 0; i < 5; i++) {
            double rate = 5.0 + 2.0 * i;
            double got;
            double want = 0.0;
            double error = 20.0 - rate;
            double a = refGaussian(20.0, 80.0);
            double p;
            double d;
            double ff;
            double r;

            refState.integ += error * ref.kI * 0.01 * a;
            p = error * ref.kP * a;
            d = (prevRate - rate) * ref.kD / 0.01 * a;
            ff = 20.0 * ref.kFF;
            r = p + ff + refState.integ + d;
            want = r > 45.0 ? 45.0 : (r < -45.0 ? -45.0 : r);
            got = toD(pidApplyFixedWingRateController(
                &state, &gains, Q16(20.0), Q16(rate), 10000, 1000, &config));
            assertNear(got, want, 0.02, "PIFF step vs float reference");
            prevRate = rate;
        }
    }
}

static void test_tpa_follows_the_breakpoint_curve(void)
{
    pidFixedWingTpaConfig_t config;

    memset(&config, 0, sizeof(config));
    config.tpaRate = 100;
    config.tpaBreakpoint = 1500;
    config.throttleIdle = 1100;
    config.armed = true;

    /* iNav pid.c:453-458: 0.5 + (bp - idle) / (throttle - idle) / 2. */
    assertNear(toD(pidFixedWingTPAFactor(&config, 1500)), 1.0, 1e-4,
               "TPA at the breakpoint");
    assertNear(toD(pidFixedWingTPAFactor(&config, 1700)), 0.8333333, 1e-4,
               "TPA above the breakpoint");
    assertNear(toD(pidFixedWingTPAFactor(&config, 1300)), 1.5, 1e-4,
               "TPA below the breakpoint");
    assertNear(toD(pidFixedWingTPAFactor(&config, 1100)), 2.0, 1e-4,
               "TPA at idle is the 2.0 clamp");
    assertNear(toD(pidFixedWingTPAFactor(&config, 900)), 2.0, 1e-4,
               "TPA below idle is the 2.0 clamp");

    /* The configured percentage attenuates the curve around 1.0. */
    config.tpaRate = 50;
    assertNear(toD(pidFixedWingTPAFactor(&config, 1700)), 0.9166667, 1e-4,
               "half TPA above the breakpoint");
    assertNear(toD(pidFixedWingTPAFactor(&config, 1300)), 1.25, 1e-4,
               "half TPA below the breakpoint");
}

static void test_tpa_is_one_when_disabled_disarmed_or_autotune(void)
{
    pidFixedWingTpaConfig_t config;

    memset(&config, 0, sizeof(config));
    config.tpaRate = 100;
    config.tpaBreakpoint = 1500;
    config.throttleIdle = 1100;
    config.armed = true;

    config.tpaRate = 0;
    assertNear(toD(pidFixedWingTPAFactor(&config, 1700)), 1.0, 1e-6,
               "tpa_rate 0 disables TPA");
    config.tpaRate = 100;

    config.armed = false;
    assertNear(toD(pidFixedWingTPAFactor(&config, 1700)), 1.0, 1e-6,
               "disarmed disables TPA");
    config.armed = true;

    config.autoTune = true;
    assertNear(toD(pidFixedWingTPAFactor(&config, 1700)), 1.0, 1e-6,
               "AUTO TUNE disables TPA");
    config.autoTune = false;

    config.tpaBreakpoint = 1100;
    assertNear(toD(pidFixedWingTPAFactor(&config, 1700)), 1.0, 1e-6,
               "breakpoint at idle disables TPA");
}

static void test_gain_update_scales_by_the_multipliers_and_tpa(void)
{
    pidTerms_t terms;
    pidFixedWingGains_t gains;

    terms.P = pidGainFromWire(50);
    terms.I = pidGainFromWire(10);
    terms.D = pidGainFromWire(5);
    terms.FF = pidGainFromWire(20);

    pidFixedWingGainsUpdate(&gains, &terms, Q16(45.0), Q16(0.5));
    assertNear(toD(gains.kP), 50.0 / 31.0 * 0.5 * 45.0 / 500.0, 2e-4,
               "kP wire/multiplier*tpa*limit/500");
    assertNear(toD(gains.kI), 10.0 / 4.0 * 0.5 * 45.0 / 500.0, 2e-4, "kI");
    assertNear(toD(gains.kD), 5.0 / 1905.0 * 0.5 * 45.0 / 500.0, 2e-5, "kD");
    assertNear(toD(gains.kFF), 20.0 / 31.0 * 0.5 * 45.0 / 500.0, 2e-4, "kFF");
}

static void test_ff_term_moves_the_output(void)
{
    pidState_t state;
    pidTerms_t terms;
    pidFixedWingGains_t gains;
    pidFixedWingRateConfig_t config;
    q16_t first;
    q16_t second;

    memset(&state, 0, sizeof(state));
    memset(&config, 0, sizeof(config));
    terms.P = 0;
    terms.I = 0;
    terms.D = 0;
    terms.FF = pidGainFromWire(100);
    pidStateReset(&state);
    pidStateSetLimit(&state, Q16(45.0));
    config.maxRate = Q16(200.0);
    config.itermLockRateLimit = 100;

    pidFixedWingGainsUpdate(&gains, &terms, Q16(45.0), Q16(1.0));
    first = pidApplyFixedWingRateController(&state, &gains, Q16(20.0), 0,
                                            10000, 1000, &config);
    second = pidApplyFixedWingRateController(&state, &gains, Q16(40.0), 0,
                                             10000, 1000, &config);
    assertNear(toD(first), 100.0 / 31.0 * 45.0 / 500.0 * 20.0, 0.01,
               "FF at 20 deg/s");
    assertNear(toD(second), 100.0 / 31.0 * 45.0 / 500.0 * 40.0, 0.01,
               "FF at 40 deg/s");
    TEST_ASSERT_TRUE(second != first);
}

static void test_d_acts_on_the_measurement_only(void)
{
    pidState_t state;
    pidTerms_t terms;
    pidFixedWingGains_t gains;
    pidFixedWingRateConfig_t config;
    q16_t first;
    q16_t second;

    memset(&state, 0, sizeof(state));
    memset(&config, 0, sizeof(config));
    terms.P = 0;
    terms.I = 0;
    terms.D = pidGainFromWire(100);
    terms.FF = 0;
    pidStateReset(&state);
    pidStateSetLimit(&state, Q16(45.0));
    config.maxRate = Q16(200.0);
    config.itermLockRateLimit = 100;

    pidFixedWingGainsUpdate(&gains, &terms, Q16(45.0), Q16(1.0));
    first = pidApplyFixedWingRateController(&state, &gains, 0, Q16(5.0),
                                            10000, 1000, &config);
    /* Same measured rate, a 100 deg/s setpoint step: no D kick. */
    second = pidApplyFixedWingRateController(&state, &gains, Q16(100.0),
                                             Q16(5.0), 10000, 1000, &config);
    TEST_ASSERT_TRUE(first < 0);
    TEST_ASSERT_EQUAL_INT32(0, second);
}

static void test_piff_iterm_freezes_while_the_antiwindup_flag_is_active(void)
{
    pidState_t state;
    pidTerms_t terms;
    pidFixedWingGains_t gains;
    pidFixedWingRateConfig_t config;
    q16_t frozen;

    memset(&state, 0, sizeof(state));
    memset(&config, 0, sizeof(config));
    terms.P = 0;
    terms.I = pidGainFromWire(100);
    terms.D = 0;
    terms.FF = 0;
    pidStateReset(&state);
    pidStateSetLimit(&state, Q16(45.0));
    config.maxRate = Q16(200.0);
    config.itermLockRateLimit = 100;
    config.itermLimitPercent = 0;
    pidFixedWingGainsUpdate(&gains, &terms, Q16(45.0), Q16(1.0));

    pidApplyFixedWingRateController(&state, &gains, 0, Q16(-10.0), 10000,
                                    1000, &config);
    pidApplyFixedWingRateController(&state, &gains, 0, Q16(-10.0), 10000,
                                    1000, &config);
    TEST_ASSERT_TRUE(state.integ > 0);
    frozen = state.integ;
    TEST_ASSERT_EQUAL_INT32(frozen, state.integLimit);

    pidStateSetItermLimitActive(&state, true);
    for (int i = 0; i < 5; i++) {
        pidApplyFixedWingRateController(&state, &gains, 0, Q16(-10.0), 10000,
                                        1000, &config);
    }
    TEST_ASSERT_EQUAL_INT32(frozen, state.integ);

    pidStateSetItermLimitActive(&state, false);
    pidApplyFixedWingRateController(&state, &gains, 0, Q16(-10.0), 10000,
                                    1000, &config);
    TEST_ASSERT_TRUE(state.integ > frozen);
}

static void test_iterm_limit_percent_clamps_at_33_percent(void)
{
    pidState_t state;
    pidTerms_t terms;
    pidFixedWingGains_t gains;
    pidFixedWingRateConfig_t config;
    const q16_t itermLimit = Q16(14.85);

    memset(&state, 0, sizeof(state));
    memset(&config, 0, sizeof(config));
    terms.P = 0;
    terms.I = pidGainFromWire(255);
    terms.D = 0;
    terms.FF = 0;
    pidStateReset(&state);
    pidStateSetLimit(&state, Q16(45.0));
    config.maxRate = Q16(200.0);
    config.itermLockRateLimit = 100;
    config.itermLimitPercent = 33;
    pidFixedWingGainsUpdate(&gains, &terms, Q16(45.0), Q16(1.0));

    for (int i = 0; i < 100; i++) {
        pidApplyFixedWingRateController(&state, &gains, 0, Q16(-10.0),
                                        10000, 1000, &config);
    }
    TEST_ASSERT_INT32_WITHIN(1, itermLimit, state.integ);
    assertNear(toD(pidApplyFixedWingRateController(&state, &gains, 0,
                                                   Q16(-10.0), 10000, 1000,
                                                   &config)),
               14.85, 1e-3, "I term clamped at 33 percent of the sum limit");

    /* 0 disables the clamp; the output still saturates at the axis limit. */
    config.itermLimitPercent = 0;
    for (int i = 0; i < 200; i++) {
        (void)pidApplyFixedWingRateController(&state, &gains, 0, Q16(-10.0),
                                              10000, 1000, &config);
    }
    TEST_ASSERT_TRUE(state.integ > itermLimit);
    TEST_ASSERT_EQUAL_INT32(Q16(45.0),
                            pidApplyFixedWingRateController(&state, &gains, 0,
                                                            Q16(-10.0), 10000,
                                                            1000, &config));
}

/* The percentage clamp is a fraction of the 500-unit limit, not of 45. */
static void test_iterm_limit_uses_the_mixer_authority_base(void)
{
    pidState_t state;
    pidTerms_t terms;
    pidFixedWingGains_t gains;
    pidFixedWingRateConfig_t config;
    q16_t expected =
        (q16_t)(((int64_t)PID_MIXER_FULL_AUTHORITY_Q16 * 33) / 100);

    memset(&state, 0, sizeof(state));
    memset(&config, 0, sizeof(config));
    terms.P = 0;
    terms.I = pidGainFromWire(255);
    terms.D = 0;
    terms.FF = 0;
    pidStateReset(&state);
    pidStateSetLimit(&state, PID_MIXER_FULL_AUTHORITY_Q16);
    config.maxRate = Q16(200.0);
    config.itermLockRateLimit = 100;
    config.itermLimitPercent = 33;
    pidFixedWingGainsUpdate(&gains, &terms, PID_MIXER_FULL_AUTHORITY_Q16,
                            Q16(1.0));

    for (int i = 0; i < 100; i++) {
        pidApplyFixedWingRateController(&state, &gains, 0, Q16(-10.0), 10000,
                                        1000, &config);
    }
    TEST_ASSERT_INT32_WITHIN(1, expected, state.integ);
    TEST_ASSERT_TRUE(state.integ > Q16(45.0));
    TEST_ASSERT_TRUE(state.integ <= PID_MIXER_FULL_AUTHORITY_Q16);
}

static void test_fw_rate_attenuation_follows_the_gaussian(void)
{
    pidState_t state;
    pidTerms_t terms;
    pidFixedWingGains_t gains;
    pidFixedWingRateConfig_t config;

    memset(&state, 0, sizeof(state));
    memset(&config, 0, sizeof(config));
    terms.P = pidGainFromWire(100);
    terms.I = 0;
    terms.D = 0;
    terms.FF = 0;
    pidStateReset(&state);
    pidStateSetLimit(&state, Q16(45.0));
    config.maxRate = Q16(200.0);
    config.itermLockTimeMaxMs = 500;
    config.itermLockRateLimit = 40;
    config.itermLockEngageThreshold = 10;
    pidFixedWingGainsUpdate(&gains, &terms, Q16(45.0), Q16(1.0));

    /* At zero rate target the Gaussian is 1.0: no attenuation. */
    (void)pidApplyFixedWingRateController(&state, &gains, 0, 0, 10000, 1000,
                                          &config);
    assertNear(toD(state.attenuation.aP), 1.0, 1e-3, "aP at centre");
    assertNear(toD(state.attenuation.aD), 1.0, 1e-3, "aD at centre");

    /* At max rate the width is 40 % of it: the Gaussian is essentially 0. */
    (void)pidApplyFixedWingRateController(&state, &gains, Q16(200.0), 0,
                                          10000, 1000, &config);
    TEST_ASSERT_TRUE(state.attenuation.aP < 0.01);
    TEST_ASSERT_TRUE(state.attenuation.aD < 0.01);
}

static void test_fw_iterm_lock_needs_error_and_a_recent_stick_move(void)
{
    pidState_t state;
    pidTerms_t terms;
    pidFixedWingGains_t gains;
    pidFixedWingRateConfig_t config;

    memset(&state, 0, sizeof(state));
    memset(&config, 0, sizeof(config));
    terms.P = 0;
    terms.I = pidGainFromWire(100);
    terms.D = 0;
    terms.FF = 0;
    pidStateReset(&state);
    pidStateSetLimit(&state, Q16(45.0));
    config.maxRate = Q16(200.0);
    config.itermLockTimeMaxMs = 500;
    config.itermLockRateLimit = 40;
    config.itermLockEngageThreshold = 10;
    config.itermLimitPercent = 0;
    pidFixedWingGainsUpdate(&gains, &terms, Q16(45.0), Q16(1.0));

    /* Large target and large error in the same tick: lock engages (aI = 0). */
    (void)pidApplyFixedWingRateController(&state, &gains, Q16(100.0), 0,
                                          10000, 1000, &config);
    TEST_ASSERT_EQUAL_INT32(0, state.attenuation.aI);
    TEST_ASSERT_TRUE(state.integ == 0);

    /* Error above threshold but the target never crossed 20 % of max rate. */
    pidStateReset(&state);
    (void)pidApplyFixedWingRateController(&state, &gains, Q16(10.0),
                                          Q16(-20.0), 10000, 1000, &config);
    TEST_ASSERT_TRUE(state.attenuation.aI > 0);

    /* Error below threshold clears the lock timer. */
    pidStateReset(&state);
    (void)pidApplyFixedWingRateController(&state, &gains, Q16(100.0), 0,
                                          10000, 1000, &config);
    TEST_ASSERT_EQUAL_INT32(0, state.attenuation.aI);
    (void)pidApplyFixedWingRateController(&state, &gains, Q16(10.0), 0,
                                          10000, 2000, &config);
    TEST_ASSERT_TRUE(state.attenuation.aI > 0);
}


/*
 * iNav computePidLevelTarget(): full stick is exactly the axis inclination in
 * decidegrees.  The target is iNav nose-down positive, while
 * fixedWingLevelTrim is positive nose-up, so iNav subtracts the trim from the
 * pitch target (pid.c:619-635).  The roll axis ignores the trim.
 */
static void test_level_target_maps_full_stick_to_the_inclination(void)
{
    TEST_ASSERT_EQUAL_INT16(450, pidRcCommandToAngle(500, 450));
    TEST_ASSERT_EQUAL_INT16(-450, pidRcCommandToAngle(-500, 450));

    TEST_ASSERT_EQUAL_INT16(450, pidLevelComputeTarget(500, 450, false, 0));
    TEST_ASSERT_EQUAL_INT16(-450, pidLevelComputeTarget(-500, 450, false, 0));
    TEST_ASSERT_EQUAL_INT16(600, pidLevelComputeTarget(500, 600, false, 0));
    TEST_ASSERT_EQUAL_INT16(0, pidLevelComputeTarget(0, 450, false, 0));
    TEST_ASSERT_EQUAL_INT16(225, pidLevelComputeTarget(250, 450, false, 0));

    /* A positive (nose-up) trim lowers the nose-down target. */
    TEST_ASSERT_EQUAL_INT16(-50, pidLevelComputeTarget(0, 450, true, 50));
    TEST_ASSERT_EQUAL_INT16(50, pidLevelComputeTarget(0, 450, true, -50));
    TEST_ASSERT_EQUAL_INT16(400, pidLevelComputeTarget(500, 450, true, 50));
    TEST_ASSERT_EQUAL_INT16(490, pidLevelComputeTarget(500, 450, true, -40));
    TEST_ASSERT_EQUAL_INT16(450, pidLevelComputeTarget(500, 450, false, 50));
}

/* iNav pidRcCommandToRate(): full stick is rate * 10 deg/s. */
static void test_rate_command_maps_full_stick_to_ten_times_the_rate(void)
{
    TEST_ASSERT_EQUAL_INT32(Q16(200.0), pidRcCommandToRate(500, 20));
    TEST_ASSERT_EQUAL_INT32(Q16(-200.0), pidRcCommandToRate(-500, 20));
    TEST_ASSERT_EQUAL_INT32(Q16(100.0), pidRcCommandToRate(250, 20));
    TEST_ASSERT_EQUAL_INT32(Q16(300.0), pidRcCommandToRate(500, 30));
    TEST_ASSERT_EQUAL_INT32(Q16(1800.0), pidRcCommandToRate(500, 180));
    TEST_ASSERT_EQUAL_INT32(Q16(1800.0), pidRcCommandToRate(700, 180));
    TEST_ASSERT_EQUAL_INT32(0, pidRcCommandToRate(0, 20));
}

/* angleError * P / 6.56 against the double reference, within one Q16 LSB. */
static void test_level_rate_target_matches_the_float_reference(void)
{
    static const double errors[] = { 45.0, 15.0, 3.0, 0.5, -7.25, -60.0 };
    static const uint8_t gains[] = { 5, 20, 255 };
    pidLevelFilter_t filter;

    for (size_t e = 0; e < sizeof(errors) / sizeof(errors[0]); ++e) {
        for (size_t g = 0; g < sizeof(gains) / sizeof(gains[0]); ++g) {
            q16_t got;
            double want;

            pidLevelFilterReset(&filter);
            got = pidLevelRateTarget(&filter, Q16(errors[e]), gains[g], 0,
                                     Q16(10000.0), 10000);
            want = errors[e] * (double)gains[g] / 6.56;
            assertNear(toD(got), want, 1.0 / 65536.0, "level rate target");
        }
    }
}

/* The level rate target saturates at the per-axis authority, not earlier. */
static void test_level_rate_target_clamps_at_the_rate_profile_authority(void)
{
    pidLevelFilter_t filter;

    pidLevelFilterReset(&filter);
    TEST_ASSERT_EQUAL_INT32(
        Q16(200.0),
        pidLevelRateTarget(&filter, Q16(70.0), 20, 0, Q16(200.0), 10000));
    TEST_ASSERT_EQUAL_INT32(
        Q16(-200.0),
        pidLevelRateTarget(&filter, Q16(-70.0), 20, 0, Q16(200.0), 10000));
    TEST_ASSERT_TRUE(pidLevelRateTarget(&filter, Q16(20.0), 20, 0, Q16(200.0),
                                        10000) < Q16(200.0));
}

/* fw_i_level PT1: alpha = 2*pi*f*dt / (1 + 2*pi*f*dt), 0 disables the filter. */
static void test_level_pt1_matches_the_alpha_and_converges(void)
{
    pidLevelFilter_t filter;
    double alpha;
    double target;
    double state;
    double want;

    pidLevelFilterReset(&filter);
    target = toD(pidLevelRateTarget(&filter, Q16(45.0), 20, 0, Q16(200.0),
                                    10000));
    assertNear(target, 45.0 * 20.0 / 6.56, 1.0 / 65536.0,
               "i_level 0 disables");

    pidLevelFilterReset(&filter);
    alpha = (2.0 * 3.141592653589793 * 5.0 * 0.01) /
            (1.0 + 2.0 * 3.141592653589793 * 5.0 * 0.01);
    state = toD(pidLevelRateTarget(&filter, Q16(45.0), 20, 5, Q16(200.0),
                                   10000));
    assertNear(state, target * alpha, 0.001, "pt1 first step");

    for (int i = 0; i < 9; ++i) {
        state = toD(pidLevelRateTarget(&filter, Q16(45.0), 20, 5, Q16(200.0),
                                       10000));
    }
    want = target * (1.0 - pow(1.0 - alpha, 10.0));
    assertNear(state, want, 0.01, "pt1 ten steps");

    for (int i = 0; i < 200; ++i) {
        state = toD(pidLevelRateTarget(&filter, Q16(45.0), 20, 5, Q16(200.0),
                                       10000));
    }
    assertNear(state, target, 0.01, "pt1 convergence");
}

/* iNav calcHorizonRateMagnitude(): blend 0 at centre, 1 at fw_d_level. */
static void test_horizon_magnitude_follows_the_transition_point(void)
{
    TEST_ASSERT_EQUAL_INT32(0, pidHorizonRateMagnitude(0, 0, 75));
    TEST_ASSERT_EQUAL_INT32(Q16_ONE, pidHorizonRateMagnitude(375, 0, 75));
    TEST_ASSERT_EQUAL_INT32(Q16_ONE, pidHorizonRateMagnitude(-375, 0, 75));
    TEST_ASSERT_EQUAL_INT32(Q16_ONE, pidHorizonRateMagnitude(0, 500, 75));
    assertNear(toD(pidHorizonRateMagnitude(250, -100, 75)), 0.5 / 0.75,
               2.0 / 65536.0, "horizon 250/500 at 75%");

    TEST_ASSERT_EQUAL_INT32(Q16_ONE, pidHorizonRateMagnitude(500, 0, 100));
    TEST_ASSERT_EQUAL_INT32(Q16_ONE, pidHorizonRateMagnitude(500, 500, 0));
    TEST_ASSERT_EQUAL_INT32(0, pidHorizonRateMagnitude(0, 0, 0));
}

/* HORIZON blend endpoints: h = 0 is pure angle, h = 1 is pure rate. */
static void test_horizon_blend_endpoints_and_midpoint(void)
{
    TEST_ASSERT_EQUAL_INT32(Q16(10.0), pidLevelHorizonBlend(Q16(10.0),
                                                            Q16(30.0), 0));
    TEST_ASSERT_EQUAL_INT32(Q16(30.0),
                            pidLevelHorizonBlend(Q16(10.0), Q16(30.0),
                                                 Q16_ONE));
    TEST_ASSERT_EQUAL_INT32(Q16(20.0),
                            pidLevelHorizonBlend(Q16(10.0), Q16(30.0),
                                                 Q16_ONE / 2));
    TEST_ASSERT_EQUAL_INT32(Q16(30.0),
                            pidLevelHorizonBlend(Q16(10.0), Q16(30.0),
                                                 Q16(2.0)));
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
    RUN_TEST(test_module_limit_is_the_mixer_full_authority);
    RUN_TEST(test_default_limit_clamps_at_pm_500);
    RUN_TEST(test_per_axis_limit_applies_to_zero_dt_output);
    RUN_TEST(test_iterm_limit_freezes_at_the_captured_magnitude);
    RUN_TEST(test_iterm_limit_active_before_any_windup_holds_zero);
    RUN_TEST(test_iterm_mixer_unit_conversion_is_the_full_scale);
    RUN_TEST(test_controller_type_auto_selects_by_platform);
    RUN_TEST(test_controller_type_explicit_value_is_used_as_is);
    RUN_TEST(test_piff_matches_the_float_reference);
    RUN_TEST(test_tpa_follows_the_breakpoint_curve);
    RUN_TEST(test_tpa_is_one_when_disabled_disarmed_or_autotune);
    RUN_TEST(test_gain_update_scales_by_the_multipliers_and_tpa);
    RUN_TEST(test_ff_term_moves_the_output);
    RUN_TEST(test_d_acts_on_the_measurement_only);
    RUN_TEST(test_piff_iterm_freezes_while_the_antiwindup_flag_is_active);
    RUN_TEST(test_iterm_limit_percent_clamps_at_33_percent);
    RUN_TEST(test_iterm_limit_uses_the_mixer_authority_base);
    RUN_TEST(test_fw_rate_attenuation_follows_the_gaussian);
    RUN_TEST(test_fw_iterm_lock_needs_error_and_a_recent_stick_move);
    RUN_TEST(test_level_target_maps_full_stick_to_the_inclination);
    RUN_TEST(test_rate_command_maps_full_stick_to_ten_times_the_rate);
    RUN_TEST(test_level_rate_target_matches_the_float_reference);
    RUN_TEST(test_level_rate_target_clamps_at_the_rate_profile_authority);
    RUN_TEST(test_level_pt1_matches_the_alpha_and_converges);
    RUN_TEST(test_horizon_magnitude_follows_the_transition_point);
    RUN_TEST(test_horizon_blend_endpoints_and_midpoint);
    return UNITY_END();
}
