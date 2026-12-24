/*
 * P6 - AUTO LEVEL TRIM host tests.
 *
 * The controller is iNav flight/pid.c:1387-1453 with the baro climb from 6.1
 * as the vertical-velocity input.  The doubles below model the services the
 * reduced host target does not link.
 */
#include "unity.h"

#include "control/level_trim.h"
#include "control/setpoint.h"
#include "fc/controlrate_profile.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "math/fixed.h"
#include "rx/rx.h"

#include <string.h>

static bool s_armed;
static bool s_autoMode;
static outputMode_t s_mode;
static rcChannels_t s_rx;
static controlRateConfig_t s_rate;
static int32_t s_trimDegrees;
static int32_t s_gain;
static int32_t *s_boundTrim;
static uint8_t *s_boundGain;
static uint32_t s_paramChanges;
static int s_saveCount;
static q16_t s_climbCms;

bool rcOutputIsArmed(void)
{
    return s_armed;
}

const rcChannels_t *rxGetChannels(void)
{
    return &s_rx;
}

const controlRateConfig_t *controlRateProfileActive(void)
{
    return &s_rate;
}

outputMode_t controlGetMode(void)
{
    return s_mode;
}

bool isFwAutoModeActive(boxId_e mode)
{
    return mode == BOXAUTOLEVELTRIM && s_autoMode;
}

q16_t altBaroClimbCms(void)
{
    return s_climbCms;
}

bool storageSaveForce(void)
{
    s_saveCount++;
    return true;
}

bool paramBind(const char *name, void *field)
{
    if (strcmp(name, "fw_level_pitch_trim") == 0) {
        s_boundTrim = (int32_t *)field;
        *s_boundTrim = s_trimDegrees;
        return true;
    }
    if (strcmp(name, "fw_level_pitch_gain") == 0) {
        s_boundGain = (uint8_t *)field;
        *s_boundGain = (uint8_t)s_gain;
        return true;
    }
    return false;
}

bool paramGet(const char *name, int32_t *out)
{
    int32_t value;

    if (strcmp(name, "fw_level_pitch_trim") == 0) {
        value = s_trimDegrees;
    } else if (strcmp(name, "fw_level_pitch_gain") == 0) {
        value = s_gain;
    } else {
        return false;
    }
    if (out != NULL) {
        *out = value;
    }
    return true;
}

bool paramSet(const char *name, int32_t in, int32_t *applied)
{
    if (strcmp(name, "fw_level_pitch_trim") == 0) {
        if (in > LEVEL_TRIM_MAX_ANGLE) {
            in = LEVEL_TRIM_MAX_ANGLE;
        } else if (in < -LEVEL_TRIM_MAX_ANGLE) {
            in = -LEVEL_TRIM_MAX_ANGLE;
        }
        s_trimDegrees = in;
        if (s_boundTrim != NULL) {
            *s_boundTrim = in;
        }
    } else if (strcmp(name, "fw_level_pitch_gain") == 0) {
        if (in < 0) {
            in = 0;
        } else if (in > 20) {
            in = 20;
        }
        s_gain = in;
        if (s_boundGain != NULL) {
            *s_boundGain = (uint8_t)in;
        }
    } else {
        return false;
    }
    s_paramChanges++;
    if (applied != NULL) {
        *applied = in;
    }
    return true;
}

uint32_t paramChangeCount(void)
{
    return s_paramChanges;
}

void setUp(void)
{
    memset(&s_rx, 0, sizeof(s_rx));
    memset(&s_rate, 0, sizeof(s_rate));
    s_rx.count = 4;
    s_rx.valid = true;
    s_rx.channel[0].data = 1500;
    s_rx.channel[1].data = 1500;
    s_rx.channel[2].data = 1500;
    s_rx.channel[3].data = 1500;
    s_armed = false;
    s_autoMode = true;
    s_mode = OUTPUT_MODE_STAB;
    s_trimDegrees = 0;
    s_gain = 20;
    s_boundTrim = NULL;
    s_boundGain = NULL;
    s_paramChanges = 1;
    s_saveCount = 0;
    s_climbCms = 0;
    stateFlags = AIRPLANE;
    levelTrimInit();
}

void tearDown(void)
{
}

static void runTicks(unsigned int count)
{
    unsigned int i;

    for (i = 0U; i < count; i++) {
        levelTrimUpdate(10000U);
    }
}

static void test_velocity_bias_drives_trim_to_the_clamp(void)
{
    s_armed = true;
    s_climbCms = 300 * Q16_ONE;

    runTicks(2500U);
    TEST_ASSERT_EQUAL_INT32(-100, levelTrimGetDecidegrees());

    runTicks(1000U);
    TEST_ASSERT_EQUAL_INT32(-100, levelTrimGetDecidegrees());

    s_climbCms = -300 * Q16_ONE;
    runTicks(5000U);
    TEST_ASSERT_EQUAL_INT32(100, levelTrimGetDecidegrees());
}

static void test_sticks_deflected_freeze_the_integrator(void)
{
    int32_t held;

    s_armed = true;
    s_climbCms = 300 * Q16_ONE;
    runTicks(1000U);
    held = levelTrimGetDecidegrees();
    TEST_ASSERT_TRUE(held < 0);

    s_rx.channel[1].data = 1600;
    runTicks(1000U);
    TEST_ASSERT_EQUAL_INT32(held, levelTrimGetDecidegrees());

    s_rx.channel[1].data = 1500;
    runTicks(1000U);
    TEST_ASSERT_TRUE(levelTrimGetDecidegrees() < held);
}

static void test_autotune_active_disables_level_trim(void)
{
    s_armed = true;
    s_autoMode = false;
    s_climbCms = 300 * Q16_ONE;

    runTicks(2000U);

    TEST_ASSERT_FALSE(levelTrimIsActive());
    TEST_ASSERT_EQUAL_INT32(0, levelTrimGetDecidegrees());
}

static void test_manual_mode_freezes_the_integrator(void)
{
    int32_t held;

    s_armed = true;
    s_climbCms = 300 * Q16_ONE;
    runTicks(500U);
    held = levelTrimGetDecidegrees();
    TEST_ASSERT_TRUE(held < 0);

    s_mode = OUTPUT_MODE_MANUAL;
    runTicks(1000U);

    TEST_ASSERT_EQUAL_INT32(held, levelTrimGetDecidegrees());
}

static void test_disarm_persists_and_reload_returns_the_trim(void)
{
    s_armed = true;
    s_climbCms = 300 * Q16_ONE;
    runTicks(2500U);
    TEST_ASSERT_EQUAL_INT32(-100, levelTrimGetDecidegrees());
    TEST_ASSERT_EQUAL_INT(0, s_saveCount);

    s_armed = false;
    levelTrimUpdate(10000U);

    TEST_ASSERT_EQUAL_INT(1, s_saveCount);
    TEST_ASSERT_EQUAL_INT32(-10, s_trimDegrees);
    TEST_ASSERT_EQUAL_INT32(-100, levelTrimGetDecidegrees());

    levelTrimInit();
    TEST_ASSERT_EQUAL_INT32(-100, levelTrimGetDecidegrees());
}

static void test_disarm_rounds_to_the_parameter_resolution(void)
{
    s_armed = true;
    s_climbCms = 300 * Q16_ONE;
    runTicks(100U);
    TEST_ASSERT_EQUAL_INT32(-6, levelTrimGetDecidegrees());

    s_armed = false;
    levelTrimUpdate(10000U);

    TEST_ASSERT_EQUAL_INT32(-1, s_trimDegrees);
    TEST_ASSERT_EQUAL_INT32(-10, levelTrimGetDecidegrees());
}

static void test_non_airplane_never_trims(void)
{
    stateFlags = MULTIROTOR;
    s_armed = true;
    s_climbCms = 300 * Q16_ONE;

    runTicks(1000U);

    TEST_ASSERT_EQUAL_INT32(0, levelTrimGetDecidegrees());
}

static void test_runtime_paramset_updates_trim_without_restart(void)
{
    TEST_ASSERT_TRUE(paramSet("fw_level_pitch_trim", 4, NULL));
    levelTrimUpdate(10000U);
    TEST_ASSERT_EQUAL_INT32(40, levelTrimGetDecidegrees());

    TEST_ASSERT_TRUE(paramSet("fw_level_pitch_trim", -3, NULL));
    levelTrimUpdate(10000U);
    TEST_ASSERT_EQUAL_INT32(-30, levelTrimGetDecidegrees());
}

static void test_runtime_paramset_updates_gain(void)
{
    s_armed = true;
    s_climbCms = 300 * Q16_ONE;
    TEST_ASSERT_TRUE(paramSet("fw_level_pitch_gain", 0, NULL));
    runTicks(1000U);
    TEST_ASSERT_EQUAL_INT32(0, levelTrimGetDecidegrees());

    TEST_ASSERT_TRUE(paramSet("fw_level_pitch_gain", 20, NULL));
    runTicks(1000U);
    TEST_ASSERT_TRUE(levelTrimGetDecidegrees() < 0);
}

static void test_disarm_without_trim_change_does_not_save(void)
{
    s_armed = true;
    runTicks(10U);

    s_armed = false;
    levelTrimUpdate(10000U);

    TEST_ASSERT_EQUAL_INT(0, s_saveCount);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_velocity_bias_drives_trim_to_the_clamp);
    RUN_TEST(test_sticks_deflected_freeze_the_integrator);
    RUN_TEST(test_autotune_active_disables_level_trim);
    RUN_TEST(test_manual_mode_freezes_the_integrator);
    RUN_TEST(test_disarm_persists_and_reload_returns_the_trim);
    RUN_TEST(test_disarm_rounds_to_the_parameter_resolution);
    RUN_TEST(test_non_airplane_never_trims);
    RUN_TEST(test_runtime_paramset_updates_trim_without_restart);
    RUN_TEST(test_runtime_paramset_updates_gain);
    RUN_TEST(test_disarm_without_trim_change_does_not_save);
    return UNITY_END();
}
