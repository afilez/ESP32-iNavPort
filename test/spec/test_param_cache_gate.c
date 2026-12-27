/*
 * Phase 2 runtime gate: the periodic control/output paths must not scan the
 * string-keyed parameter table after their caches are warm.
 */
#include "unity.h"

#include "attitude/attitude.h"
#include "config/param.h"
#include "config/feature_map.h"
#include "config/pg.h"
#include "control/control.h"
#include "fc/legacy_config.h"
#include "fc/rc_modes.h"
#include "pwm/output_model.h"
#include "pwm/servo_protocol.h"
#include "rc/rc_channels.h"
#include "rc/rc_output.h"
#include "sensors/battery.h"
#include "sensors/esc_sensor.h"

#include <string.h>

void setUp(void)
{
    TEST_ASSERT_TRUE(paramInit());
    pgResetAll();
    TEST_ASSERT_TRUE(featureInit());
    TEST_ASSERT_TRUE(outputModelBootResolve());
}

void tearDown(void)
{
}

bool attitudeGetPreparedImu(imuSample_t *out)
{
    (void)out;
    return false;
}

escSensorData_t *escSensorGetData(void)
{
    return NULL;
}

uint32_t adcGetMillivolts(uint8_t channel)
{
    (void)channel;
    return 0;
}

static void test_control_limits_use_the_cache(void)
{
    q16_t roll;
    q16_t pitch;
    q16_t yaw;

    TEST_ASSERT_TRUE(controlInit());
    paramFindIndexReset();
    for (int i = 0; i < 10; i++) {
        controlGetLimits(&roll, &pitch, &yaw);
    }
    TEST_ASSERT_EQUAL_UINT32(0U, paramFindIndexCount());
}

static void test_legacy_throttle_idle_uses_the_cache(void)
{
    mspLegacyConfigInit();
    systemConfig.current_battery_profile_index = 0;
    batteryProfiles[0].motor.throttleIdle = 8.0f;
    batteryProfiles[1].motor.throttleIdle = 12.0f;
    paramFindIndexReset();
    for (int i = 0; i < 10; i++) {
        TEST_ASSERT_EQUAL_UINT16(1068, getThrottleIdleValue());
    }
    /* Direct PG bit changes must refresh without a parameter scan. */
    batteryProfiles[0].motor.throttleIdle = 8.5f;
    TEST_ASSERT_EQUAL_UINT16(1072, getThrottleIdleValue());
    systemConfig.current_battery_profile_index = 1;
    TEST_ASSERT_EQUAL_UINT16(1102, getThrottleIdleValue());
    TEST_ASSERT_EQUAL_UINT32(0U, paramFindIndexCount());
    systemConfig.current_battery_profile_index = 0;
    batteryProfiles[0].motor.throttleIdle = 8.0f;
}

static void test_battery_update_uses_the_cache(void)
{
    batteryInit();
    paramFindIndexReset();
    for (int i = 0; i < 10; i++) {
        batteryUpdate(20000U);
        (void)isBatteryVoltageConfigured();
        (void)isAmperageConfigured();
    }
    TEST_ASSERT_EQUAL_UINT32(0U, paramFindIndexCount());
}

static void test_rc_output_process_uses_the_cache(void)
{
    rcChannels_t rc;

    memset(&rc, 0, sizeof(rc));
    rc.count = RC_CHANNEL_COUNT;
    rc.valid = true;
    for (uint8_t i = 0; i < RC_CHANNEL_COUNT; i++) {
        rc.channel[i].data = i == RC_CHANNEL_THROTTLE ? 1000U : 1500U;
    }

    TEST_ASSERT_TRUE(rcOutputInit());
    paramFindIndexReset();
    rcOutputProcess(&rc, NULL, OUTPUT_MODE_MANUAL, 10000U);
    TEST_ASSERT_EQUAL_UINT32(0U, paramFindIndexCount());
}

static void test_rc_output_sbus_protocol_uses_the_cache(void)
{
    rcChannels_t rc;

    memset(&rc, 0, sizeof(rc));
    rc.count = RC_CHANNEL_COUNT;
    rc.valid = true;
    for (uint8_t i = 0; i < RC_CHANNEL_COUNT; i++) {
        rc.channel[i].data = i == RC_CHANNEL_THROTTLE ? 1000U : 1500U;
    }

    TEST_ASSERT_TRUE(paramSet("servo_protocol", SERVO_PROTOCOL_SBUS, NULL));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_TRUE(rcOutputInit());
    paramFindIndexReset();
    rcOutputProcess(&rc, NULL, OUTPUT_MODE_MANUAL, 10000U);
    TEST_ASSERT_EQUAL_UINT32(0U, paramFindIndexCount());
}

static void test_rc_output_reversible_motors_use_the_cache(void)
{
    rcChannels_t rc;

    memset(&rc, 0, sizeof(rc));
    rc.count = RC_CHANNEL_COUNT;
    rc.valid = true;
    for (uint8_t i = 0; i < RC_CHANNEL_COUNT; i++) {
        rc.channel[i].data = 1500U;
    }

    featureSet(FEATURE_REVERSIBLE_MOTORS);
    TEST_ASSERT_TRUE(feature(FEATURE_REVERSIBLE_MOTORS));
    TEST_ASSERT_TRUE(rcOutputInit());
    TEST_ASSERT_TRUE(rcModesInit());
    paramFindIndexReset();
    rcOutputProcess(&rc, NULL, OUTPUT_MODE_MANUAL, 10000U);
    TEST_ASSERT_EQUAL_UINT32(0U, paramFindIndexCount());
    featureClear(FEATURE_REVERSIBLE_MOTORS);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_control_limits_use_the_cache);
    RUN_TEST(test_legacy_throttle_idle_uses_the_cache);
    RUN_TEST(test_battery_update_uses_the_cache);
    RUN_TEST(test_rc_output_process_uses_the_cache);
    RUN_TEST(test_rc_output_sbus_protocol_uses_the_cache);
    RUN_TEST(test_rc_output_reversible_motors_use_the_cache);
    return UNITY_END();
}
