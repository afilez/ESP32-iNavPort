/*
 * S2 input table host test.
 *
 * Links the real input table, the real control service (controlGetLimits) and
 * the profile blocks that back the limits, so the three-mode source rules and
 * the canonical AERT RC mapping are checked against iNav's input-domain semantics
 * (servos.c:276-341).
 */
#include "unity.h"

#include <stdint.h>
#include <string.h>

#include "control/control.h"
#include "control/pid.h"
#include "config/pg.h"
#include "fc/controlrate_profile.h"
#include "fc/input_table.h"
#include "fc/legacy_config.h"
#include "math/fixed.h"
#include "rc/rc_channels.h"
#include "sensors/battery.h"
#include "sensors/sensor_bus.h"

#define DEG_Q16(deg)  ((q16_t)((int32_t)(deg) * Q16_ONE))
#define DPS_Q16(dps)  ((q16_t)((int32_t)(dps) * Q16_ONE))

static rcChannels_t s_rc;
static controlSetpoint_t s_ctl;

static void makeRc(void)
{
    memset(&s_rc, 0, sizeof(s_rc));
    s_rc.count = RC_CHANNEL_COUNT;
    s_rc.valid = true;
    for (int i = 0; i < RC_CHANNEL_COUNT; i++) {
        s_rc.channel[i].data = RC_CHANNEL_CENTER_US;
    }
}

static void makeManualCtl(void)
{
    memset(&s_ctl, 0, sizeof(s_ctl));
    s_ctl.axesValid = true;
    s_ctl.valid = true;
}

static void makeStabCtl(q16_t rollDeg, q16_t pitchDeg, q16_t yawRateDps)
{
    memset(&s_ctl, 0, sizeof(s_ctl));
    s_ctl.axesValid = false;
    s_ctl.valid = true;
    s_ctl.rollDeg = rollDeg;
    s_ctl.pitchDeg = pitchDeg;
    s_ctl.yawRateDps = yawRateDps;
}

void setUp(void)
{
    makeRc();
    makeManualCtl();

    pidProfiles[0].max_angle_inclination[0] = 450;
    pidProfiles[0].max_angle_inclination[1] = 300;
    controlRateProfiles[0].stabilized.rates[2] = 20;

    systemConfig.current_battery_profile_index = 0;
    batteryProfiles[0].motor.throttleScale = 1.0f;

    mspLegacyConfigInit();
}

void tearDown(void)
{
}

bool attitudeGetPreparedImu(imuSample_t *out)
{
    (void)out;
    return false;
}

static void test_manual_rc_three_point(void)
{
    s_rc.channel[0].data = 1000;
    inputTableBuild(&s_rc, &s_ctl);
    TEST_ASSERT_EQUAL_INT16(-500, input[INPUT_RC_ROLL]);

    s_rc.channel[0].data = 1500;
    inputTableBuild(&s_rc, &s_ctl);
    TEST_ASSERT_EQUAL_INT16(0, input[INPUT_RC_ROLL]);

    s_rc.channel[0].data = 2000;
    inputTableBuild(&s_rc, &s_ctl);
    TEST_ASSERT_EQUAL_INT16(500, input[INPUT_RC_ROLL]);
}

/*
 * Task C2 contract: with axesValid the axis[0..2] values ARE the mixer input
 * domain, so they are copied exactly - no Q15 rescale, no second negation.
 * axis[3] stays Q15 0..1.
 */
static void test_manual_axes_use_the_command_domain(void)
{
    s_ctl.axis[0] = 500;
    s_ctl.axis[1] = -500;
    s_ctl.axis[2] = 250;
    inputTableBuild(&s_rc, &s_ctl);

    TEST_ASSERT_EQUAL_INT16(500, input[INPUT_STABILIZED_ROLL]);
    TEST_ASSERT_EQUAL_INT16(-500, input[INPUT_STABILIZED_PITCH]);
    TEST_ASSERT_EQUAL_INT16(250, input[INPUT_STABILIZED_YAW]);

    s_ctl.axis[0] = -500;
    s_ctl.axis[1] = 500;
    s_ctl.axis[2] = -500;
    inputTableBuild(&s_rc, &s_ctl);

    TEST_ASSERT_EQUAL_INT16(-500, input[INPUT_STABILIZED_ROLL]);
    TEST_ASSERT_EQUAL_INT16(500, input[INPUT_STABILIZED_PITCH]);
    TEST_ASSERT_EQUAL_INT16(-500, input[INPUT_STABILIZED_YAW]);

    /* axis[3] is Q15 on the manual branch too. */
    s_ctl.axis[3] = 32767;
    inputTableBuild(&s_rc, &s_ctl);
    TEST_ASSERT_EQUAL_INT16(500, input[INPUT_STABILIZED_THROTTLE]);
}

/*
 * iNav fc_core.c:391-392: high pitch stick is positive and means nose-down,
 * while the yaw stick is negated once, in controlComputeRcCommand().  The
 * input table therefore sees the negated yaw command and must pass it through.
 */
static void test_manual_pitch_and_yaw_follow_inav_sign(void)
{
    s_ctl.axis[0] = 0;
    s_ctl.axis[1] = 500;
    /* A high yaw stick arrives here already negated. */
    s_ctl.axis[2] = -500;
    inputTableBuild(&s_rc, &s_ctl);

    TEST_ASSERT_EQUAL_INT16(500, input[INPUT_STABILIZED_PITCH]);
    TEST_ASSERT_EQUAL_INT16(-500, input[INPUT_STABILIZED_YAW]);

    s_ctl.axis[1] = -500;
    s_ctl.axis[2] = 500;
    inputTableBuild(&s_rc, &s_ctl);

    TEST_ASSERT_EQUAL_INT16(-500, input[INPUT_STABILIZED_PITCH]);
    TEST_ASSERT_EQUAL_INT16(500, input[INPUT_STABILIZED_YAW]);
}

static void test_null_ctl_zeroes_stabilized_only(void)
{
    s_rc.channel[0].data = 2000;
    s_rc.channel[1].data = 1000;
    s_rc.channel[2].data = 1200;
    s_rc.channel[3].data = 1800;
    mspLegacyConfig()->globalVariables[0] = 750;

    inputTableBuild(&s_rc, NULL);

    TEST_ASSERT_EQUAL_INT16(0, input[INPUT_STABILIZED_ROLL]);
    TEST_ASSERT_EQUAL_INT16(0, input[INPUT_STABILIZED_PITCH]);
    TEST_ASSERT_EQUAL_INT16(0, input[INPUT_STABILIZED_YAW]);
    TEST_ASSERT_EQUAL_INT16(0, input[INPUT_STABILIZED_THROTTLE]);
    TEST_ASSERT_EQUAL_INT16(500, input[INPUT_RC_ROLL]);
    TEST_ASSERT_EQUAL_INT16(-500, input[INPUT_RC_PITCH]);
    TEST_ASSERT_EQUAL_INT16(750, input[INPUT_GVAR_0]);
}

static void test_null_rc_zeroes_every_slot(void)
{
    mspLegacyConfig()->globalVariables[0] = 750;

    inputTableBuild(NULL, &s_ctl);

    for (int i = 0; i < INPUT_SOURCE_COUNT; i++) {
        TEST_ASSERT_EQUAL_INT16(0, input[i]);
    }
}

static void test_aert_mapping_is_required(void)
{
    int16_t aetrOrderYaw;
    int16_t aetrOrderThrottle;

    s_rc.channel[RC_CHANNEL_YAW].data = 1200;
    s_rc.channel[RC_CHANNEL_THROTTLE].data = 1800;

    inputTableBuild(&s_rc, &s_ctl);

    TEST_ASSERT_EQUAL_INT16(-300, input[INPUT_RC_YAW]);
    TEST_ASSERT_EQUAL_INT16(300, input[INPUT_RC_THROTTLE]);

    aetrOrderYaw = (int16_t)(s_rc.channel[RC_CHANNEL_YAW].data - RC_CHANNEL_CENTER_US);
    aetrOrderThrottle =
        (int16_t)(s_rc.channel[RC_CHANNEL_THROTTLE].data - RC_CHANNEL_CENTER_US);

    TEST_ASSERT_EQUAL_INT16(aetrOrderYaw, input[INPUT_RC_YAW]);
    TEST_ASSERT_EQUAL_INT16(aetrOrderThrottle, input[INPUT_RC_THROTTLE]);
}

static void test_aux_channels_map_from_index_four(void)
{
    for (int i = 4; i < RC_CHANNEL_COUNT; i++) {
        s_rc.channel[i].data = 1500 + (uint16_t)(i * 10);
    }

    inputTableBuild(&s_rc, &s_ctl);

    TEST_ASSERT_EQUAL_INT16(40, input[INPUT_RC_CH5]);
    TEST_ASSERT_EQUAL_INT16(70, input[INPUT_RC_CH8]);
    TEST_ASSERT_EQUAL_INT16(80, input[INPUT_RC_CH9]);
    TEST_ASSERT_EQUAL_INT16(150, input[INPUT_RC_CH16]);
}

/*
 * C3: the stabilization path publishes axis[0..2] directly, so a setpoint
 * without axesValid has no command to copy.  The old angle/rate rescale is
 * gone; these slots must be zero rather than re-derived from rollDeg.
 */
static void test_stab_without_axes_is_not_rescaled(void)
{
    makeStabCtl(DEG_Q16(30), DEG_Q16(15), DPS_Q16(200));

    inputTableBuild(&s_rc, &s_ctl);

    TEST_ASSERT_EQUAL_INT16(0, input[INPUT_STABILIZED_ROLL]);
    TEST_ASSERT_EQUAL_INT16(0, input[INPUT_STABILIZED_PITCH]);
    TEST_ASSERT_EQUAL_INT16(0, input[INPUT_STABILIZED_YAW]);
}

static void test_throttle_three_point(void)
{
    makeStabCtl(0, 0, 0);

    s_ctl.axis[3] = 0;
    inputTableBuild(&s_rc, &s_ctl);
    TEST_ASSERT_EQUAL_INT16(-500, input[INPUT_STABILIZED_THROTTLE]);

    s_ctl.axis[3] = 16384;
    inputTableBuild(&s_rc, &s_ctl);
    TEST_ASSERT_EQUAL_INT16(0, input[INPUT_STABILIZED_THROTTLE]);

    s_ctl.axis[3] = 32767;
    inputTableBuild(&s_rc, &s_ctl);
    TEST_ASSERT_EQUAL_INT16(500, input[INPUT_STABILIZED_THROTTLE]);
}

static void test_max_and_plus_minus_slots(void)
{
    s_ctl.axis[0] = 500;
    s_ctl.axis[1] = -500;
    s_ctl.axis[2] = -250;

    inputTableBuild(&s_rc, &s_ctl);

    TEST_ASSERT_EQUAL_INT16(500, input[INPUT_MAX]);
    TEST_ASSERT_EQUAL_INT16(500, input[INPUT_STABILIZED_ROLL_PLUS]);
    TEST_ASSERT_EQUAL_INT16(0, input[INPUT_STABILIZED_ROLL_MINUS]);
    TEST_ASSERT_EQUAL_INT16(0, input[INPUT_STABILIZED_PITCH_PLUS]);
    TEST_ASSERT_EQUAL_INT16(-500, input[INPUT_STABILIZED_PITCH_MINUS]);
    TEST_ASSERT_EQUAL_INT16(0, input[INPUT_STABILIZED_YAW_PLUS]);
    TEST_ASSERT_EQUAL_INT16(-250, input[INPUT_STABILIZED_YAW_MINUS]);
    TEST_ASSERT_EQUAL_INT16(0, input[INPUT_GIMBAL_PITCH]);
    TEST_ASSERT_EQUAL_INT16(0, input[INPUT_GIMBAL_ROLL]);
    TEST_ASSERT_EQUAL_INT16(0, input[INPUT_FEATURE_FLAPS]);
    TEST_ASSERT_EQUAL_INT16(0, input[INPUT_MIXER_TRANSITION]);
}

static void test_gvar_slots_are_clamped_to_pm_1000(void)
{
    mspLegacyConfig()->globalVariables[0] = 1000;
    mspLegacyConfig()->globalVariables[1] = -1000;
    mspLegacyConfig()->globalVariables[2] = 5000;
    mspLegacyConfig()->globalVariables[3] = -5000;
    mspLegacyConfig()->globalVariables[4] = 321;

    inputTableBuild(&s_rc, &s_ctl);

    TEST_ASSERT_EQUAL_INT16(1000, input[INPUT_GVAR_0]);
    TEST_ASSERT_EQUAL_INT16(-1000, input[INPUT_GVAR_1]);
    TEST_ASSERT_EQUAL_INT16(1000, input[INPUT_GVAR_2]);
    TEST_ASSERT_EQUAL_INT16(-1000, input[INPUT_GVAR_3]);
    TEST_ASSERT_EQUAL_INT16(321, input[INPUT_GVAR_4]);
}

static void test_zero_and_missing_rc_channels_use_neutral_mixer_inputs(void)
{
    memset(&s_rc, 0, sizeof(s_rc));
    s_rc.count = RC_CHANNEL_COUNT;
    memset(&s_ctl, 0, sizeof(s_ctl));
    s_ctl.valid = true;
    s_ctl.axesValid = true;

    inputTableBuild(&s_rc, &s_ctl);

    TEST_ASSERT_EQUAL_INT16(0, input[INPUT_RC_ROLL]);
    TEST_ASSERT_EQUAL_INT16(0, input[INPUT_RC_PITCH]);
    TEST_ASSERT_EQUAL_INT16(0, input[INPUT_RC_YAW]);
    TEST_ASSERT_EQUAL_INT16(0, input[INPUT_RC_THROTTLE]);
    TEST_ASSERT_EQUAL_INT16(0, input[INPUT_RC_CH5]);
    TEST_ASSERT_EQUAL_INT16(0, input[INPUT_RC_CH16]);
    TEST_ASSERT_EQUAL_INT16(0, input[INPUT_STABILIZED_ROLL]);
    TEST_ASSERT_EQUAL_INT16(0, input[INPUT_STABILIZED_PITCH]);
    TEST_ASSERT_EQUAL_INT16(0, input[INPUT_STABILIZED_YAW]);
    TEST_ASSERT_EQUAL_INT16(-500, input[INPUT_STABILIZED_THROTTLE]);

    s_rc.channel[RC_CHANNEL_THROTTLE].data = 1000;
    inputTableBuild(&s_rc, &s_ctl);
    TEST_ASSERT_EQUAL_INT16(-500, input[INPUT_RC_THROTTLE]);

    s_rc.count = 0;
    inputTableBuild(&s_rc, &s_ctl);
    TEST_ASSERT_EQUAL_INT16(0, input[INPUT_RC_ROLL]);
    TEST_ASSERT_EQUAL_INT16(0, input[INPUT_RC_THROTTLE]);
}

static void test_control_get_limits(void)
{
    q16_t rollDeg;
    q16_t pitchDeg;
    q16_t yawRateDps;

    controlGetLimits(&rollDeg, &pitchDeg, &yawRateDps);

    TEST_ASSERT_EQUAL_INT32(DEG_Q16(45), rollDeg);
    TEST_ASSERT_EQUAL_INT32(DEG_Q16(30), pitchDeg);
    TEST_ASSERT_EQUAL_INT32(DPS_Q16(200), yawRateDps);
}

static void test_input_table_get_bounds(void)
{
    int16_t value;

    s_ctl.axis[0] = 500;
    inputTableBuild(&s_rc, &s_ctl);
    TEST_ASSERT_TRUE(inputTableGet(INPUT_STABILIZED_ROLL, &value));
    TEST_ASSERT_EQUAL_INT16(500, value);
    TEST_ASSERT_TRUE(inputTableGet(INPUT_MIXER_TRANSITION, &value));
    TEST_ASSERT_EQUAL_INT16(0, value);
    TEST_ASSERT_FALSE(inputTableGet(INPUT_SOURCE_COUNT, &value));
    TEST_ASSERT_FALSE(inputTableGet(0, NULL));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_manual_rc_three_point);
    RUN_TEST(test_manual_axes_use_the_command_domain);
    RUN_TEST(test_manual_pitch_and_yaw_follow_inav_sign);
    RUN_TEST(test_null_ctl_zeroes_stabilized_only);
    RUN_TEST(test_null_rc_zeroes_every_slot);
    RUN_TEST(test_aert_mapping_is_required);
    RUN_TEST(test_aux_channels_map_from_index_four);
    RUN_TEST(test_stab_without_axes_is_not_rescaled);
    RUN_TEST(test_throttle_three_point);
    RUN_TEST(test_max_and_plus_minus_slots);
    RUN_TEST(test_gvar_slots_are_clamped_to_pm_1000);
    RUN_TEST(test_zero_and_missing_rc_channels_use_neutral_mixer_inputs);
    RUN_TEST(test_control_get_limits);
    RUN_TEST(test_input_table_get_bounds);
    return UNITY_END();
}
