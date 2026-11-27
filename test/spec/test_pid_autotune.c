/*
 * P7 - fixed-wing AUTO TUNE tests.
 *
 * The control service is reduced to stubs so the test can pin the iNav gain
 * math: 256 samples of a constant 200 deg/s demand with a 500-unit P+FF output
 * must move the roll rate from 200 to 190 deg/s and clamp the FF at its 10
 * wire-unit floor; leaving AUTO TUNE restores the saved values.
 */
#include "unity.h"

#include "config/pg.h"
#include "control/pid.h"
#include "control/pid_autotune.h"
#include "fc/controlrate_profile.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "platform.h"

#include <string.h>

pidProfile_t pidProfiles[MAX_PID_PROFILE_COUNT];
systemConfig_t systemConfig;
controlRateConfig_t controlRateProfiles[MAX_CONTROL_RATE_PROFILE_COUNT];

static bool s_armed;
static bool s_autoMode;
static bool s_angleMode;
static outputMode_t s_mode;
static uint32_t s_nowMs;

bool rcOutputIsArmed(void)
{
    return s_armed;
}

bool isFwAutoModeActive(boxId_e mode)
{
    return mode == BOXAUTOTUNE && s_autoMode;
}

bool IS_RC_MODE_ACTIVE(boxId_e boxId)
{
    return boxId == BOXANGLE && s_angleMode;
}

outputMode_t controlGetMode(void)
{
    return s_mode;
}

static unsigned s_gainMirrorCount;
static unsigned s_rateMirrorCount;

void pidProfilesGainsStoreToParam(void)
{
    ++s_gainMirrorCount;
}

void controlRateProfileParamsLoad(uint8_t index)
{
    (void)index;
    ++s_rateMirrorCount;
}

uint8_t controlRateProfileIndex(void)
{
    return 0;
}

void setControlRateProfile(uint8_t index)
{
    (void)index;
}

uint32_t paramChangeCount(void)
{
    return 0;
}

bool paramGet(const char *name, int32_t *out)
{
    int32_t value;

    if (strcmp(name, "fw_autotune_min_stick") == 0) {
        value = 50;
    } else if (strcmp(name, "fw_autotune_rate_adjustment") == 0) {
        value = 2; /* AUTO */
    } else if (strcmp(name, "fw_autotune_max_rate_deflection") == 0) {
        value = 80;
    } else {
        return false;
    }
    if (out != NULL) {
        *out = value;
    }
    return true;
}

uint32_t platformMillis(void)
{
    return s_nowMs;
}

void setUp(void)
{
    memset(pidProfiles, 0, sizeof(pidProfiles));
    memset(&systemConfig, 0, sizeof(systemConfig));
    memset(controlRateProfiles, 0, sizeof(controlRateProfiles));
    systemConfig.current_profile_index = 0;
    controlRateProfiles[0].stabilized.rates[0] = 20;
    controlRateProfiles[0].stabilized.rates[1] = 20;
    controlRateProfiles[0].stabilized.rates[2] = 10;
    pidProfiles[0].max_angle_inclination[0] = 450;
    pidProfiles[0].max_angle_inclination[1] = 450;
    pidProfiles[0].bank_fw.pid[PID_LEVEL].P = pidGainFromWire(20);
    stateFlags = AIRPLANE;
    flightModeFlags = 0;
    s_armed = true;
    s_autoMode = true;
    s_angleMode = false;
    s_mode = OUTPUT_MODE_NAV;
    s_nowMs = 1000;
}

void tearDown(void)
{
}

static void runSamples(unsigned int count)
{
    unsigned int i;

    for (i = 0; i < count; i++) {
        s_nowMs += 20;
        autotuneFixedWingUpdate(PID_ROLL, 200 * Q16_ONE, 200 * Q16_ONE,
                                500 * Q16_ONE);
    }
}

static void test_gain_update_after_the_minimum_sample_count(void)
{
    autotuneUpdateState();
    TEST_ASSERT_TRUE(FLIGHT_MODE(AUTO_TUNE));

    runSamples(256U);

    TEST_ASSERT_EQUAL_UINT8(
        10, pidGainToWire(pidProfiles[0].bank_fw.pid[PID_ROLL].FF));
    TEST_ASSERT_EQUAL_UINT8(19, controlRateProfiles[0].stabilized.rates[0]);
}

static void test_leaving_autotune_restores_the_saved_values(void)
{
    autotuneUpdateState();
    runSamples(256U);
    TEST_ASSERT_EQUAL_UINT8(19, controlRateProfiles[0].stabilized.rates[0]);

    s_autoMode = false;
    autotuneUpdateState();

    TEST_ASSERT_FALSE(FLIGHT_MODE(AUTO_TUNE));
    TEST_ASSERT_EQUAL_UINT8(
        0, pidGainToWire(pidProfiles[0].bank_fw.pid[PID_ROLL].FF));
    TEST_ASSERT_EQUAL_UINT8(20, controlRateProfiles[0].stabilized.rates[0]);
}

static void test_box_toggle_restarts_accumulation(void)
{
    autotuneUpdateState();
    TEST_ASSERT_TRUE(FLIGHT_MODE(AUTO_TUNE));
    runSamples(256U);
    TEST_ASSERT_EQUAL_UINT8(19, controlRateProfiles[0].stabilized.rates[0]);
    TEST_ASSERT_EQUAL_UINT8(
        10, pidGainToWire(pidProfiles[0].bank_fw.pid[PID_ROLL].FF));

    s_autoMode = false;
    autotuneUpdateState();
    TEST_ASSERT_FALSE(FLIGHT_MODE(AUTO_TUNE));
    TEST_ASSERT_EQUAL_UINT8(20, controlRateProfiles[0].stabilized.rates[0]);
    TEST_ASSERT_EQUAL_UINT8(
        0, pidGainToWire(pidProfiles[0].bank_fw.pid[PID_ROLL].FF));

    s_autoMode = true;
    autotuneUpdateState();
    TEST_ASSERT_TRUE(FLIGHT_MODE(AUTO_TUNE));

    /* The old run's 256 samples had just reached a cadence point. A restarted
     * run must not update after two new samples; it needs 256 fresh ones. */
    runSamples(2U);
    TEST_ASSERT_EQUAL_UINT8(20, controlRateProfiles[0].stabilized.rates[0]);
    TEST_ASSERT_EQUAL_UINT8(
        0, pidGainToWire(pidProfiles[0].bank_fw.pid[PID_ROLL].FF));

    runSamples(254U);
    TEST_ASSERT_EQUAL_UINT8(19, controlRateProfiles[0].stabilized.rates[0]);
    TEST_ASSERT_EQUAL_UINT8(
        10, pidGainToWire(pidProfiles[0].bank_fw.pid[PID_ROLL].FF));
}

/* iNav 8.0 pid_autotune.c:192,207 gates the angle formula and rate
 * discovery on FLIGHT_MODE(ANGLE_MODE). HORIZON is a different flight mode,
 * so a STAB HORIZON sample must still adjust the rate. */
static void test_horizon_mode_adjusts_rates(void)
{
    s_mode = OUTPUT_MODE_STAB;
    s_angleMode = false;
    autotuneUpdateState();
    TEST_ASSERT_TRUE(FLIGHT_MODE(AUTO_TUNE));

    runSamples(256U);

    TEST_ASSERT_EQUAL_UINT8(19, controlRateProfiles[0].stabilized.rates[0]);
    TEST_ASSERT_EQUAL_UINT8(
        10, pidGainToWire(pidProfiles[0].bank_fw.pid[PID_ROLL].FF));
}

/* iNav 8.0 pid_autotune.c:207: rate discovery is not possible in ANGLE. */
static void test_angle_mode_keeps_the_rate(void)
{
    s_mode = OUTPUT_MODE_STAB;
    s_angleMode = true;
    autotuneUpdateState();
    TEST_ASSERT_TRUE(FLIGHT_MODE(AUTO_TUNE));

    runSamples(256U);

    TEST_ASSERT_EQUAL_UINT8(20, controlRateProfiles[0].stabilized.rates[0]);
    TEST_ASSERT_EQUAL_UINT8(
        10, pidGainToWire(pidProfiles[0].bank_fw.pid[PID_ROLL].FF));
}

static void test_priority_and_arming_gates(void)
{
    autotuneUpdateState();
    TEST_ASSERT_TRUE(FLIGHT_MODE(AUTO_TUNE));

    s_autoMode = false;
    autotuneUpdateState();
    TEST_ASSERT_FALSE(FLIGHT_MODE(AUTO_TUNE));

    s_autoMode = true;
    s_armed = false;
    autotuneUpdateState();
    TEST_ASSERT_FALSE(FLIGHT_MODE(AUTO_TUNE));

    s_armed = true;
    stateFlags = MULTIROTOR;
    autotuneUpdateState();
    TEST_ASSERT_FALSE(FLIGHT_MODE(AUTO_TUNE));

    stateFlags = AIRPLANE;
    s_mode = OUTPUT_MODE_MANUAL;
    autotuneUpdateState();
    /* iNav latches AUTO_TUNE in MANUAL and only skips the per-axis sample at
     * the pid.c:828-829 call site. */
    TEST_ASSERT_TRUE(FLIGHT_MODE(AUTO_TUNE));
}

static void test_updates_reach_the_parameter_mirror(void)
{
    s_gainMirrorCount = 0;
    s_rateMirrorCount = 0;

    autotuneUpdateState();
    runSamples(256U);
    TEST_ASSERT_TRUE(s_gainMirrorCount > 0);
    TEST_ASSERT_TRUE(s_rateMirrorCount > 0);

    s_autoMode = false;
    autotuneUpdateState();
    TEST_ASSERT_TRUE(s_gainMirrorCount > 0);
    TEST_ASSERT_TRUE(s_rateMirrorCount > 0);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_gain_update_after_the_minimum_sample_count);
    RUN_TEST(test_leaving_autotune_restores_the_saved_values);
    RUN_TEST(test_box_toggle_restarts_accumulation);
    RUN_TEST(test_horizon_mode_adjusts_rates);
    RUN_TEST(test_angle_mode_keeps_the_rate);
    RUN_TEST(test_priority_and_arming_gates);
    RUN_TEST(test_updates_reach_the_parameter_mirror);
    return UNITY_END();
}
