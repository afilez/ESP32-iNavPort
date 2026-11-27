/*
 * P8 - fixed-wing position/heading controller tests.
 *
 * Pins the fw_nav roll PID, the bank-angle clamp and the forced turn
 * direction.  The yaw output is zero while nav_use_fw_yaw_control is off.
 */
#include "unity.h"

#include "config/pg.h"
#include "control/pid.h"
#include "nav/fw_position.h"

#include <string.h>

extern void paramBindStubSet(const char *name, int32_t value);

pidProfile_t pidProfiles[MAX_PID_PROFILE_COUNT];
systemConfig_t systemConfig;

static int32_t s_loiterDirection;

uint32_t paramChangeCount(void)
{
    /* Test double: s_loiterDirection is the only mutable parameter value. */
    return (uint32_t)s_loiterDirection;
}

bool paramGet(const char *name, int32_t *out)
{
    int32_t value;

    if (strcmp(name, "nav_fw_bank_angle") == 0) {
        value = 35;
    } else if (strcmp(name, "nav_fw_control_smoothness") == 0) {
        value = 0;
    } else if (strcmp(name, "fw_loiter_direction") == 0) {
        value = s_loiterDirection;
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
    pidProfiles[0].bank_fw.pid[PID_POS_XY].P = pidGainFromWire(75);
    pidProfiles[0].bank_fw.pid[PID_POS_XY].I = pidGainFromWire(5);
    pidProfiles[0].bank_fw.pid[PID_POS_XY].D = pidGainFromWire(8);
    s_loiterDirection = 0;
    fwPositionReset();
}

void tearDown(void)
{
}

static q16_t runTicks(int32_t targetCdeg, int32_t courseCdeg)
{
    q16_t roll = 0;
    q16_t yaw = 0;
    unsigned int i;

    for (i = 0U; i < 20U; i++) {
        fwPositionUpdate(100000U, targetCdeg, courseCdeg, &roll, &yaw);
    }
    return roll;
}

static void test_zero_error_gives_zero_roll(void)
{
    q16_t roll = 1;
    q16_t yaw = 1;

    fwPositionUpdate(100000U, 0, 0, &roll, &yaw);

    TEST_ASSERT_EQUAL_INT32(0, roll);
    TEST_ASSERT_EQUAL_INT32(0, yaw);
}

static void test_roll_clamps_at_the_bank_angle(void)
{
    TEST_ASSERT_INT_WITHIN(Q16_ONE, 35 * Q16_ONE, runTicks(9000, 0));
    TEST_ASSERT_INT_WITHIN(Q16_ONE, 35 * Q16_ONE, runTicks(18000, 0));
}

static void test_forced_turn_uses_the_loiter_direction(void)
{
    s_loiterDirection = 1; /* LEFT */
    paramBindStubSet("fw_loiter_direction", s_loiterDirection);
    fwPositionReset();

    TEST_ASSERT_INT_WITHIN(Q16_ONE, -35 * Q16_ONE, runTicks(17500, 0));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_zero_error_gives_zero_roll);
    RUN_TEST(test_roll_clamps_at_the_bank_angle);
    RUN_TEST(test_forced_turn_uses_the_loiter_direction);
    return UNITY_END();
}
