/*
 * N6 altitude hold host tests.
 *
 * Contract: docs/fc/components/n6-altitude-hold.md section 7.
 * Altitude is centimetres above home, climb is Q16.16 cm/s.
 */
#include "unity.h"

#include "nav/alt_hold.h"

#include <string.h>

#define TEST_SEA_LEVEL_PA   101325L
#define TEST_CM_PER_PA_NUM  8324L
#define TEST_CM_PER_PA_DEN  1000L
#define TEST_BASE_THROTTLE  ALT_HOLD_BASE_THROTTLE_Q16

static uint32_t s_nowMs;

uint32_t platformMillis(void)
{
    return s_nowMs;
}

static int32_t altToPressurePa(int32_t altCm)
{
    int64_t deltaPa = ((int64_t)altCm * TEST_CM_PER_PA_DEN) /
                      TEST_CM_PER_PA_NUM;

    return (int32_t)(TEST_SEA_LEVEL_PA - deltaPa);
}

static void makeBaro(baroSample_t *baro, int32_t altCm, uint32_t timestampMs)
{
    baro->pressurePa = altToPressurePa(altCm);
    baro->temperatureCentiC = 2000;
    baro->timestampMs = timestampMs;
}

static q16_t feed(altitudeHold_t *a, int32_t altCm, uint32_t timestampMs)
{
    baroSample_t baro;
    q16_t throttle = 0;

    s_nowMs = timestampMs;
    makeBaro(&baro, altCm, timestampMs);
    altitudeUpdate(a, &baro, &throttle);
    return throttle;
}

static q16_t feedAtNow(altitudeHold_t *a, int32_t altCm, uint32_t timestampMs)
{
    baroSample_t baro;
    q16_t throttle = 0;

    makeBaro(&baro, altCm, timestampMs);
    altitudeUpdate(a, &baro, &throttle);
    return throttle;
}

static void initHold(altitudeHold_t *a, int32_t targetCm)
{
    memset(a, 0, sizeof(*a));
    altitudeInit(a, targetCm);
    altitudeSetHome(a, 0);
}

void setUp(void)
{
    s_nowMs = 0U;
}

void tearDown(void)
{
}

static void test_init_captures_target(void)
{
    altitudeHold_t a;

    memset(&a, 0, sizeof(a));
    altitudeInit(&a, 1200);

    TEST_ASSERT_EQUAL_INT32(1200, a.targetAltCm);
    TEST_ASSERT_EQUAL_INT32(0, a.homeAltCm);
    TEST_ASSERT_EQUAL_INT32(0, a.climbCmd);
    TEST_ASSERT_TRUE(a.targetSet);
}

static void test_target_captured_when_unset(void)
{
    altitudeHold_t a;

    initHold(&a, ALT_HOLD_TARGET_UNSET);
    TEST_ASSERT_FALSE(a.targetSet);

    (void)feed(&a, 500, 1000U);

    TEST_ASSERT_TRUE(a.targetSet);
    TEST_ASSERT_INT_WITHIN(2, 500, a.targetAltCm);
    TEST_ASSERT_INT_WITHIN(2, 500, a.filteredAltCm);
}

static void test_climb_and_descend_signs(void)
{
    altitudeHold_t up;
    altitudeHold_t down;
    q16_t throttle;

    initHold(&up, 1000);
    throttle = feed(&up, 0, 1000U);
    TEST_ASSERT_TRUE(up.climbCmd > 0);
    TEST_ASSERT_TRUE(throttle > TEST_BASE_THROTTLE);
    altitudeUpdate(&up, NULL, &throttle);
    TEST_ASSERT_EQUAL_INT32(0, up.climbCmd);
    TEST_ASSERT_EQUAL_INT32(TEST_BASE_THROTTLE, throttle);

    initHold(&down, -1000);
    (void)feed(&down, 0, 1000U);
    TEST_ASSERT_TRUE(down.climbCmd < 0);
}

static void test_deadband_holds_altitude(void)
{
    altitudeHold_t a;
    q16_t throttle;

    initHold(&a, ALT_HOLD_DEADBAND_CM - 1);
    throttle = feed(&a, 0, 1000U);

    TEST_ASSERT_EQUAL_INT32(0, a.climbCmd);
    TEST_ASSERT_EQUAL_INT32(TEST_BASE_THROTTLE, throttle);
}

static void test_climb_clamped(void)
{
    altitudeHold_t a;

    initHold(&a, ALT_HOLD_MAX_ERROR_CM * 2);
    (void)feed(&a, 0, 1000U);
    TEST_ASSERT_EQUAL_INT32(ALT_HOLD_MAX_CLIMB_CMS << 16, a.climbCmd);

    initHold(&a, -(ALT_HOLD_MAX_ERROR_CM * 2));
    (void)feed(&a, 0, 1000U);
    TEST_ASSERT_EQUAL_INT32(-(ALT_HOLD_MAX_CLIMB_CMS << 16), a.climbCmd);
}

static void test_throttle_clamped(void)
{
    altitudeHold_t a;
    q16_t throttle;

    initHold(&a, 1000);
    a.baseThrottle = (q16_t)Q16_ONE;

    throttle = feed(&a, 0, 1000U);

    TEST_ASSERT_EQUAL_INT32(Q16_ONE, throttle);
}

static void test_baro_invalid_disables(void)
{
    altitudeHold_t a;
    baroSample_t baro;
    q16_t throttle;

    initHold(&a, 1000);
    (void)feed(&a, 0, 1000U);
    TEST_ASSERT_TRUE(a.climbCmd > 0);

    memset(&baro, 0, sizeof(baro));
    baro.pressurePa = 0;
    baro.timestampMs = 1000U;
    throttle = 0;
    altitudeUpdate(&a, &baro, &throttle);
    TEST_ASSERT_EQUAL_INT32(0, a.climbCmd);
    TEST_ASSERT_EQUAL_INT32(TEST_BASE_THROTTLE, throttle);
    TEST_ASSERT_FALSE(a.haveAltitude);
}

static void test_baro_timeout_disables(void)
{
    altitudeHold_t a;
    q16_t throttle;

    initHold(&a, 1000);
    (void)feed(&a, 0, 1000U);
    TEST_ASSERT_TRUE(a.climbCmd > 0);

    s_nowMs = 1000U + ALT_HOLD_TIMEOUT_MS + 1U;
    throttle = feedAtNow(&a, 0, 1000U);

    TEST_ASSERT_EQUAL_INT32(0, a.climbCmd);
    TEST_ASSERT_EQUAL_INT32(TEST_BASE_THROTTLE, throttle);
}

static void test_target_change_resets_integrator(void)
{
    altitudeHold_t a;

    initHold(&a, 1000);
    (void)feed(&a, 0, 1000U);
    (void)feed(&a, 0, 1100U);
    TEST_ASSERT_TRUE(a.integralCmMs != 0);

    a.targetAltCm = 500;
    (void)feed(&a, 0, 1200U);

    TEST_ASSERT_EQUAL_INT64(0, a.integralCmMs);
    TEST_ASSERT_EQUAL_INT32(500, a.lastTargetCm);
    TEST_ASSERT_TRUE(a.climbCmd > 0);
}

static void test_steady_state_altitude_error(void)
{
    altitudeHold_t a;
    int32_t altitudeCm = 0;
    uint32_t timestampMs = 1000U;
    unsigned int i;

    initHold(&a, 1000);

    for (i = 0U; i < 500U; i++) {
        int32_t climbCms;

        (void)feed(&a, altitudeCm, timestampMs);
        climbCms = a.climbCmd / Q16_ONE;
        altitudeCm += (climbCms * 100) / 1000;
        timestampMs += 100U;
    }

    TEST_ASSERT_INT_WITHIN(100, 1000, a.filteredAltCm);
    TEST_ASSERT_INT_WITHIN(100, 1000, altitudeCm);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_init_captures_target);
    RUN_TEST(test_target_captured_when_unset);
    RUN_TEST(test_climb_and_descend_signs);
    RUN_TEST(test_deadband_holds_altitude);
    RUN_TEST(test_climb_clamped);
    RUN_TEST(test_throttle_clamped);
    RUN_TEST(test_baro_invalid_disables);
    RUN_TEST(test_baro_timeout_disables);
    RUN_TEST(test_target_change_resets_integrator);
    RUN_TEST(test_steady_state_altitude_error);
    return UNITY_END();
}
