/*
 * P8 - fixed-wing throttle controller tests.
 *
 * Pins the pitch -> throttle law, the LAND/position clamps and the minimum
 * ground-speed boost.  The pitch stage from 8.1 is an input here.
 */
#include "unity.h"

#include "math/fixed.h"
#include "nav/fw_throttle.h"
#include "nav/position.h"
#include "rx/rx.h"

#include <string.h>

extern void paramBindStubSet(const char *name, int32_t value);

static position_t s_pos;
static rcChannels_t s_rx;
static uint32_t s_nowUs;
static int32_t s_p2tMod;

const position_t *positionGet(void)
{
    return &s_pos;
}

const rcChannels_t *rxGetChannels(void)
{
    return &s_rx;
}

uint32_t paramChangeCount(void)
{
    /* Test double: s_p2tMod is the only mutable parameter value. */
    return (uint32_t)s_p2tMod;
}

bool paramGet(const char *name, int32_t *out)
{
    int32_t value;

    if (strcmp(name, "nav_fw_cruise_thr") == 0) {
        value = 1400;
    } else if (strcmp(name, "nav_fw_min_thr") == 0) {
        value = 1200;
    } else if (strcmp(name, "nav_fw_max_thr") == 0) {
        value = 1700;
    } else if (strcmp(name, "nav_fw_pitch2thr") == 0) {
        value = 10;
    } else if (strcmp(name, "nav_fw_pitch2thr_smoothing") == 0) {
        value = 6;
    } else if (strcmp(name, "nav_fw_pitch2thr_threshold") == 0) {
        value = 50;
    } else if (strcmp(name, "nav_fw_allow_manual_thr_increase") == 0) {
        value = 0;
    } else if (strcmp(name, "nav_min_ground_speed") == 0) {
        value = 7;
    } else if (strcmp(name, "max_throttle") == 0) {
        value = 1850;
    } else if (strcmp(name,
                      "nav_fw_land_final_approach_pitch2throttle_mod") == 0) {
        value = s_p2tMod;
    } else {
        return false;
    }
    if (out != NULL) {
        *out = value;
    }
    return true;
}

void setUp(void)
{
    memset(&s_pos, 0, sizeof(s_pos));
    memset(&s_rx, 0, sizeof(s_rx));
    s_pos.valid = true;
    s_pos.groundSpeedCms = 700;
    s_rx.count = 3;
    s_rx.valid = true;
    s_rx.channel[2].data = 1500;
    s_nowUs = 1000000U;
    s_p2tMod = 100;

    paramBindStubSet("nav_fw_land_final_approach_pitch2throttle_mod", s_p2tMod);
    fwThrottleReset();
}

void tearDown(void)
{
}

static void tick(int16_t pitchDdeg, uint16_t flags)
{
    s_nowUs += 100000U;
    fwApplyThrottle(pitchDdeg, flags, FW_AUTOLAND_STATE_IDLE, s_nowUs);
}

static void test_pitch_outside_the_deadband_uses_the_raw_pitch(void)
{
    fwApplyThrottle(100, FW_NAV_CTL_ALT, FW_AUTOLAND_STATE_IDLE, s_nowUs);

    TEST_ASSERT_EQUAL_UINT16(1500, fwThrottleUs());
}

static void test_pitch_inside_the_deadband_uses_the_filtered_pitch(void)
{
    unsigned int i;

    for (i = 0U; i < 100U; i++) {
        tick(30, FW_NAV_CTL_ALT);
    }

    TEST_ASSERT_INT_WITHIN(2, 1430, fwThrottleUs());
}

static void test_land_clamps_positive_pitch_correction_to_zero(void)
{
    fwApplyThrottle(100, FW_NAV_CTL_ALT | FW_NAV_CTL_LAND,
                    FW_AUTOLAND_STATE_IDLE, s_nowUs);

    TEST_ASSERT_EQUAL_UINT16(1400, fwThrottleUs());
}

static void test_min_speed_boost_raises_throttle_to_the_max_band(void)
{
    unsigned int i;

    s_pos.groundSpeedCms = 500;
    for (i = 0U; i < 12U; i++) {
        tick(0, FW_NAV_CTL_POS | FW_NAV_CTL_ALT);
    }

    TEST_ASSERT_EQUAL_UINT16(1700, fwThrottleUs());
}

static void test_glide_and_flare_force_the_idle_pulse(void)
{
    fwApplyThrottle(100, FW_NAV_CTL_ALT, FW_AUTOLAND_STATE_GLIDE, s_nowUs);
    TEST_ASSERT_EQUAL_UINT16(1000, fwThrottleUs());

    fwApplyThrottle(-100, FW_NAV_CTL_ALT, FW_AUTOLAND_STATE_FLARE, s_nowUs);
    TEST_ASSERT_EQUAL_UINT16(1000, fwThrottleUs());

    fwThrottleForceIdle();
    TEST_ASSERT_EQUAL_UINT16(1000, fwThrottleUs());
}

static void test_final_approach_scales_the_dive_correction(void)
{
    s_p2tMod = 100;

    paramBindStubSet("nav_fw_land_final_approach_pitch2throttle_mod", s_p2tMod);
    fwThrottleReset();
    fwApplyThrottle(-40, FW_NAV_CTL_ALT,
                    FW_AUTOLAND_STATE_FINAL_APPROACH, s_nowUs);
    TEST_ASSERT_EQUAL_UINT16(1360, fwThrottleUs());

    s_p2tMod = 200;


    paramBindStubSet("nav_fw_land_final_approach_pitch2throttle_mod", s_p2tMod);
    fwThrottleReset();
    fwApplyThrottle(-40, FW_NAV_CTL_ALT,
                    FW_AUTOLAND_STATE_FINAL_APPROACH, s_nowUs);
    TEST_ASSERT_EQUAL_UINT16(1320, fwThrottleUs());

    s_p2tMod = 400;


    paramBindStubSet("nav_fw_land_final_approach_pitch2throttle_mod", s_p2tMod);
    fwThrottleReset();
    fwApplyThrottle(-40, FW_NAV_CTL_ALT,
                    FW_AUTOLAND_STATE_FINAL_APPROACH, s_nowUs);
    TEST_ASSERT_EQUAL_UINT16(1240, fwThrottleUs());

    /* The modifier is dive-only and FINAL_APPROACH-only. */
    s_p2tMod = 400;

    paramBindStubSet("nav_fw_land_final_approach_pitch2throttle_mod", s_p2tMod);
    fwThrottleReset();
    fwApplyThrottle(40, FW_NAV_CTL_ALT,
                    FW_AUTOLAND_STATE_FINAL_APPROACH, s_nowUs);
    TEST_ASSERT_EQUAL_UINT16(1440, fwThrottleUs());

    fwThrottleReset();
    fwApplyThrottle(-40, FW_NAV_CTL_ALT, FW_AUTOLAND_STATE_BASE_LEG,
                    s_nowUs);
    TEST_ASSERT_EQUAL_UINT16(1360, fwThrottleUs());
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_pitch_outside_the_deadband_uses_the_raw_pitch);
    RUN_TEST(test_pitch_inside_the_deadband_uses_the_filtered_pitch);
    RUN_TEST(test_land_clamps_positive_pitch_correction_to_zero);
    RUN_TEST(test_min_speed_boost_raises_throttle_to_the_max_band);
    RUN_TEST(test_glide_and_flare_force_the_idle_pulse);
    RUN_TEST(test_final_approach_scales_the_dive_correction);
    return UNITY_END();
}
