#include "unity.h"

#include "config/param.h"
#include "config/pg.h"
#include "control/mixer.h"
#include "control/pid.h"
#include "fc/controlrate_profile.h"
#include "fc/legacy_config.h"
#include "fc/rc_adjustments.h"
#include "fc/rc_modes.h"
#include "sensors/battery.h"

#include <stdint.h>
#include <string.h>

static uint8_t s_blob[512];

void setUp(void)
{
    TEST_ASSERT_TRUE(paramInit());
    mspLegacyConfigInit();
    pgResetAll();
}

void tearDown(void)
{
}

/*
 * A compiled-default parameter table must reproduce the documented factory
 * table through the migration path: the mix_* parameters carry exactly the
 * same four rules, servo travel and PID limits.
 */
static void test_factory_defaults(void)
{
    const servoMixer_t *rules = mixerProfiles[0].ServoMixers;
    static const uint8_t expectedTarget[4] = {0, 1, 2, 3};
    static const uint8_t expectedInput[4] = {
        INPUT_STABILIZED_ROLL, INPUT_STABILIZED_PITCH,
        INPUT_STABILIZED_THROTTLE, INPUT_STABILIZED_YAW};

    for (uint8_t i = 0; i < 4; i++) {
        TEST_ASSERT_EQUAL_UINT8(expectedTarget[i], rules[i].targetChannel);
        TEST_ASSERT_EQUAL_UINT8(expectedInput[i], rules[i].inputSource);
        TEST_ASSERT_EQUAL_INT16(100, rules[i].rate);
        TEST_ASSERT_EQUAL_INT8(-1, rules[i].conditionId);
    }
    TEST_ASSERT_EQUAL_INT16(0, rules[4].rate);
    TEST_ASSERT_EQUAL_INT8(-1, rules[MAX_SERVO_RULES - 1].conditionId);
    TEST_ASSERT_EQUAL_INT16(0, mixerProfiles[1].ServoMixers[0].rate);
    TEST_ASSERT_EQUAL_INT8(-1, mixerProfiles[1].ServoMixers[0].conditionId);

    TEST_ASSERT_EQUAL_INT16(1500, servoParams[2].middle);
    TEST_ASSERT_EQUAL_INT16(1000, servoParams[0].min);
    TEST_ASSERT_EQUAL_INT16(2000, servoParams[0].max);
    TEST_ASSERT_EQUAL_INT8(100, servoParams[0].rate);

    TEST_ASSERT_EQUAL_INT16(450, pidProfiles[0].max_angle_inclination[0]);
    TEST_ASSERT_EQUAL_INT16(300, pidProfiles[0].max_angle_inclination[1]);
    TEST_ASSERT_EQUAL_INT16(1500, pidProfiles[0].fixedWingReferenceAirspeed);
    TEST_ASSERT_EQUAL_INT32(3277, pidProfiles[0].pid[PID_ROLL][0]);
    TEST_ASSERT_EQUAL_INT32(19661, pidProfiles[0].pid[PID_YAW][0]);
    TEST_ASSERT_EQUAL_INT32(3277, pidProfiles[1].pid[PID_ROLL][0]);

    TEST_ASSERT_EQUAL_UINT8(70, controlRateProfiles[0].stabilized.rcExpo8);
    TEST_ASSERT_EQUAL_UINT8(20, controlRateProfiles[0].stabilized.rcYawExpo8);
    TEST_ASSERT_EQUAL_UINT8(20, controlRateProfiles[0].stabilized.rates[0]);
    TEST_ASSERT_EQUAL_UINT8(20, controlRateProfiles[0].stabilized.rates[2]);
    TEST_ASSERT_EQUAL_UINT8(50, controlRateProfiles[1].throttle.rcMid8);

    TEST_ASSERT_EQUAL_FLOAT(1.0f, batteryProfiles[0].motor.throttleScale);
    TEST_ASSERT_EQUAL_FLOAT(15.0f, batteryProfiles[0].motor.throttleIdle);
    TEST_ASSERT_EQUAL_UINT16(1000, batteryProfiles[0].failsafe_throttle);

    TEST_ASSERT_EQUAL_UINT8(BOXARM,
                            (uint8_t)modeActivationConditions[0].modeId);
    TEST_ASSERT_EQUAL_UINT8(24, modeActivationConditions[0].range.startStep);
    TEST_ASSERT_EQUAL_UINT8(48, modeActivationConditions[0].range.endStep);
    TEST_ASSERT_EQUAL_UINT8(BOXID_NONE,
                            (uint8_t)modeActivationConditions[1].modeId);

    TEST_ASSERT_EQUAL_UINT8(0, adjustmentRanges[0].adjustmentFunction);
    TEST_ASSERT_EQUAL_UINT8(0, systemConfig.current_profile_index);
}

static void test_blob_sizes(void)
{
    TEST_ASSERT_EQUAL_UINT32(3u, systemConfigStorageBlob(s_blob, sizeof(s_blob)));
    TEST_ASSERT_EQUAL_UINT32(400u,
                             mixerProfilesStorageBlob(s_blob, sizeof(s_blob)));
    TEST_ASSERT_EQUAL_UINT32(168u,
                             pidProfilesStorageBlob(s_blob, sizeof(s_blob)));
    TEST_ASSERT_EQUAL_UINT32(60u, controlRateProfilesStorageBlob(
                                      s_blob, sizeof(s_blob)));
    TEST_ASSERT_EQUAL_UINT32(132u,
                             batteryProfilesStorageBlob(s_blob, sizeof(s_blob)));
    TEST_ASSERT_EQUAL_UINT32(24u,
                             batteryMetersStorageBlob(s_blob, sizeof(s_blob)));
    TEST_ASSERT_EQUAL_UINT32(320u,
                             modeConditionsStorageBlob(s_blob, sizeof(s_blob)));
    TEST_ASSERT_EQUAL_UINT32(128u,
                             servoParamsStorageBlob(s_blob, sizeof(s_blob)));
    TEST_ASSERT_EQUAL_UINT32(120u, adjustmentRangesStorageBlob(
                                       s_blob, sizeof(s_blob)));

    TEST_ASSERT_EQUAL_UINT32(1355u, PG_BLOCK_BLOB_SIZE_TOTAL);
    TEST_ASSERT_EQUAL_UINT32(1427u,
                             PG_BLOCK_BLOB_SIZE_TOTAL + 9u * 8u);
}

static void test_blob_round_trips(void)
{
    systemConfig.current_profile_index = 2;
    TEST_ASSERT_EQUAL_UINT32(
        3u, systemConfigStorageBlob(s_blob, sizeof(s_blob)));
    systemConfigReset();
    TEST_ASSERT_EQUAL_UINT8(0, systemConfig.current_profile_index);
    TEST_ASSERT_TRUE(systemConfigStorageLoad(s_blob, 3u));
    TEST_ASSERT_EQUAL_UINT8(2, systemConfig.current_profile_index);

    pidProfiles[0].pid[PID_PITCH][2] = 4242;
    TEST_ASSERT_EQUAL_UINT32(
        168u, pidProfilesStorageBlob(s_blob, sizeof(s_blob)));
    pidProfilesReset();
    TEST_ASSERT_TRUE(pidProfilesStorageLoad(s_blob, 168u));
    TEST_ASSERT_EQUAL_INT32(4242, pidProfiles[0].pid[PID_PITCH][2]);

    mixerProfiles[0].ServoMixers[5].rate = 77;
    mixerProfiles[0].ServoMixers[5].conditionId = 3;
    TEST_ASSERT_EQUAL_UINT32(
        400u, mixerProfilesStorageBlob(s_blob, sizeof(s_blob)));
    mixerProfilesReset();
    TEST_ASSERT_TRUE(mixerProfilesStorageLoad(s_blob, 400u));
    TEST_ASSERT_EQUAL_INT16(77, mixerProfiles[0].ServoMixers[5].rate);
    TEST_ASSERT_EQUAL_INT8(3, mixerProfiles[0].ServoMixers[5].conditionId);

    controlRateProfiles[1].stabilized.rates[2] = 42;
    TEST_ASSERT_EQUAL_UINT32(
        60u, controlRateProfilesStorageBlob(s_blob, sizeof(s_blob)));
    controlRateProfilesReset();
    TEST_ASSERT_TRUE(controlRateProfilesStorageLoad(s_blob, 60u));
    TEST_ASSERT_EQUAL_UINT8(42, controlRateProfiles[1].stabilized.rates[2]);

    batteryProfiles[2].capacity.value = 4321;
    TEST_ASSERT_EQUAL_UINT32(
        132u, batteryProfilesStorageBlob(s_blob, sizeof(s_blob)));
    batteryProfilesReset();
    TEST_ASSERT_TRUE(batteryProfilesStorageLoad(s_blob, 132u));
    TEST_ASSERT_EQUAL_UINT32(4321, batteryProfiles[2].capacity.value);

    batteryMetersConfig.current.scale = -42;
    TEST_ASSERT_EQUAL_UINT32(
        24u, batteryMetersStorageBlob(s_blob, sizeof(s_blob)));
    batteryMetersReset();
    TEST_ASSERT_TRUE(batteryMetersStorageLoad(s_blob, 24u));
    TEST_ASSERT_EQUAL_INT16(-42, batteryMetersConfig.current.scale);

    modeActivationConditions[20].modeId = BOXANGLE;
    modeActivationConditions[20].auxChannelIndex = 4;
    TEST_ASSERT_EQUAL_UINT32(
        320u, modeConditionsStorageBlob(s_blob, sizeof(s_blob)));
    modeConditionsReset();
    TEST_ASSERT_TRUE(modeConditionsStorageLoad(s_blob, 320u));
    TEST_ASSERT_EQUAL_UINT8(BOXANGLE,
                            (uint8_t)modeActivationConditions[20].modeId);
    TEST_ASSERT_EQUAL_UINT8(4, modeActivationConditions[20].auxChannelIndex);

    servoParams[9].min = 900;
    TEST_ASSERT_EQUAL_UINT32(
        128u, servoParamsStorageBlob(s_blob, sizeof(s_blob)));
    servoParamsReset();
    TEST_ASSERT_TRUE(servoParamsStorageLoad(s_blob, 128u));
    TEST_ASSERT_EQUAL_INT16(900, servoParams[9].min);

    adjustmentRanges[7].range_endStep = 30;
    TEST_ASSERT_EQUAL_UINT32(
        120u, adjustmentRangesStorageBlob(s_blob, sizeof(s_blob)));
    adjustmentRangesReset();
    TEST_ASSERT_TRUE(adjustmentRangesStorageLoad(s_blob, 120u));
    TEST_ASSERT_EQUAL_UINT8(30, adjustmentRanges[7].range_endStep);
}

static void test_load_rejects_wrong_length(void)
{
    TEST_ASSERT_EQUAL_UINT32(
        3u, systemConfigStorageBlob(s_blob, sizeof(s_blob)));
    systemConfig.current_profile_index = 1;

    TEST_ASSERT_FALSE(systemConfigStorageLoad(s_blob, 2u));
    TEST_ASSERT_EQUAL_UINT8(0, systemConfig.current_profile_index);

    TEST_ASSERT_EQUAL_UINT32(24u, batteryMetersStorageBlob(s_blob,
                                                           sizeof(s_blob)));
    batteryMetersConfig.idle_power = 77;
    TEST_ASSERT_FALSE(batteryMetersStorageLoad(NULL, 24u));
    TEST_ASSERT_EQUAL_UINT16(0, batteryMetersConfig.idle_power);
}

static void test_profile_activation(void)
{
    const int32_t gainBefore = pidProfiles[0].pid[PID_ROLL][0];

    pgActivateProfile(2);
    TEST_ASSERT_EQUAL_UINT8(2, systemConfig.current_profile_index);
    TEST_ASSERT_EQUAL_INT32(gainBefore, pidProfiles[0].pid[PID_ROLL][0]);

    pgActivateProfile(0);
    TEST_ASSERT_EQUAL_UINT8(0, systemConfig.current_profile_index);

    pgActivateProfile(MAX_PROFILE_COUNT);
    TEST_ASSERT_EQUAL_UINT8(0, systemConfig.current_profile_index);
}

/*
 * The block loaders carry no checksum of their own (storage v17 owns the
 * per-block CRC), so an invalid block is a wrong-size blob here.  The point of
 * this test is that a failed block load resets that block only.
 */
static void test_bad_block_resets_only_itself(void)
{
    pidProfiles[0].pid[PID_ROLL][0] = 12345;
    TEST_ASSERT_EQUAL_UINT32(
        400u, mixerProfilesStorageBlob(s_blob, sizeof(s_blob)));

    TEST_ASSERT_FALSE(mixerProfilesStorageLoad(s_blob, 399u));
    TEST_ASSERT_EQUAL_INT16(100, mixerProfiles[0].ServoMixers[0].rate);
    TEST_ASSERT_EQUAL_INT32(12345, pidProfiles[0].pid[PID_ROLL][0]);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_factory_defaults);
    RUN_TEST(test_blob_sizes);
    RUN_TEST(test_blob_round_trips);
    RUN_TEST(test_load_rejects_wrong_length);
    RUN_TEST(test_profile_activation);
    RUN_TEST(test_bad_block_resets_only_itself);
    return UNITY_END();
}
