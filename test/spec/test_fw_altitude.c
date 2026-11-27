/*
 * P8 - fixed-wing altitude (pitch) controller tests.
 *
 * Pins the iNav altitude -> climb-rate stage and the fw_alt PID's dive/climb
 * limits.  The throttle side is task 8.2 and is not exercised here.
 */
#include "unity.h"

#include "config/pg.h"
#include "control/pid.h"
#include "nav/fw_altitude.h"

#include <string.h>

pidProfile_t pidProfiles[MAX_PID_PROFILE_COUNT];
systemConfig_t systemConfig;

uint32_t paramChangeCount(void)
{
    return 0;
}

bool paramGet(const char *name, int32_t *out)
{
    int32_t value;

    if (strcmp(name, "nav_fw_auto_climb_rate") == 0) {
        value = 500;
    } else if (strcmp(name, "nav_fw_manual_climb_rate") == 0) {
        value = 300;
    } else if (strcmp(name, "nav_fw_alt_control_response") == 0) {
        value = 20;
    } else if (strcmp(name, "nav_fw_climb_angle") == 0) {
        value = 20;
    } else if (strcmp(name, "nav_fw_dive_angle") == 0) {
        value = 15;
    } else if (strcmp(name, "nav_fw_control_smoothness") == 0) {
        value = 0;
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
    memset(pidProfiles, 0, sizeof(pidProfiles));
    memset(&systemConfig, 0, sizeof(systemConfig));
    systemConfig.current_profile_index = 0;
    pidProfiles[0].bank_fw.pid[PID_POS_Z].P = pidGainFromWire(40);
    pidProfiles[0].bank_fw.pid[PID_POS_Z].I = pidGainFromWire(5);
    pidProfiles[0].bank_fw.pid[PID_POS_Z].D = pidGainFromWire(10);
    fwAltitudeReset();
}

void tearDown(void)
{
}

static int16_t runTicks(unsigned int count)
{
    int16_t pitch = 0;
    unsigned int i;

    for (i = 0; i < count; i++) {
        pitch = fwAltitudeUpdate(100000U, 0, 0);
    }
    return pitch;
}

static void test_altitude_error_produces_the_climb_rate_setpoint(void)
{
    fwAltitudeSetClimbRate(0, 1000, FW_ALT_TARGET);
    (void)fwAltitudeUpdate(100000U, 0, 0);

    TEST_ASSERT_INT_WITHIN(1000, 200 * Q16_ONE, fwAltitudeDesiredClimbCms());
}

static void test_climb_rate_is_clamped_to_the_auto_limit(void)
{
    fwAltitudeSetClimbRate(0, 10000, FW_ALT_TARGET);
    (void)fwAltitudeUpdate(100000U, 0, 0);

    TEST_ASSERT_INT_WITHIN(1000, 500 * Q16_ONE, fwAltitudeDesiredClimbCms());
}

static void test_pitch_saturates_at_the_climb_and_dive_limits(void)
{
    int16_t pitch;

    fwAltitudeSetClimbRate(500, 0, FW_ALT_CONSTANT);
    pitch = runTicks(100U);
    TEST_ASSERT_EQUAL_INT16(200, pitch);

    fwAltitudeReset();
    fwAltitudeSetClimbRate(-500, 0, FW_ALT_CONSTANT);
    pitch = runTicks(200U);
    TEST_ASSERT_EQUAL_INT16(-150, pitch);
}

static void test_current_mode_holds_zero_climb(void)
{
    fwAltitudeSetClimbRate(0, 0, FW_ALT_CURRENT);
    (void)fwAltitudeUpdate(100000U, 500, 0);

    TEST_ASSERT_EQUAL_INT32(0, fwAltitudeDesiredClimbCms());
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_altitude_error_produces_the_climb_rate_setpoint);
    RUN_TEST(test_climb_rate_is_clamped_to_the_auto_limit);
    RUN_TEST(test_pitch_saturates_at_the_climb_and_dive_limits);
    RUN_TEST(test_current_mode_holds_zero_climb);
    return UNITY_END();
}
