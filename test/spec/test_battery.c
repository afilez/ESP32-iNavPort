/*
 * TODO 8 - battery profile state and throttle scaling.
 *
 * Contract: .sisyphus/plans/kernel-inav-alignment.md TODO 8.
 */
#include "unity.h"

#include <stdint.h>
#include <string.h>

#include "config/param.h"
#include "config/pg.h"
#include "config/storage.h"
#include "control/setpoint.h"
#include "fake_storage.h"
#include "fc/input_table.h"
#include "msp_fc.h"
#include "sensors/battery.h"

#define CMD_SELECT_BATTERY_PROFILE 0x2018
#define AXIS_FULL   32767
#define AXIS_HALF   16384

static void buildRc(rcChannels_t *rc)
{
    uint8_t i;

    memset(rc, 0, sizeof(*rc));
    rc->count = 4;
    for (i = 0; i < 4; i++) {
        rc->us[i] = RC_CHANNEL_CENTER_US;
    }
}

static int16_t throttleInput(q15_t throttle)
{
    controlSetpoint_t ctl;
    rcChannels_t rc;

    memset(&ctl, 0, sizeof(ctl));
    buildRc(&rc);
    ctl.valid = true;
    ctl.axesValid = true;
    ctl.axis[3] = throttle;

    inputTableBuild(&rc, &ctl);
    return input[INPUT_STABILIZED_THROTTLE];
}

static bool selectProfile(uint8_t index, uint16_t length)
{
    mspPacket_t request;
    uint8_t reply[8];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    request.cmd = CMD_SELECT_BATTERY_PROFILE;
    request.dataSize = length;
    request.payload[0] = index;
    return mspFcHandle(&request, reply, (int)sizeof(reply), &replyLen);
}

void setUp(void)
{
    fakeStorageReset();
    TEST_ASSERT_TRUE(paramInit());
    TEST_ASSERT_TRUE(storageInit());
    TEST_ASSERT_TRUE(storageLoad());
}

void tearDown(void)
{
}

static void test_battery_profile_defaults(void)
{
    TEST_ASSERT_EQUAL_FLOAT(1.0f, batteryProfiles[0].motor.throttleScale);
    TEST_ASSERT_EQUAL_FLOAT(15.0f, batteryProfiles[0].motor.throttleIdle);
    TEST_ASSERT_EQUAL_UINT16(1000, batteryProfiles[0].failsafe_throttle);
}

static void test_profile_access(void)
{
    TEST_ASSERT_EQUAL_PTR(&batteryProfiles[1], batteryProfileGet(1));
    TEST_ASSERT_NULL(batteryProfileGet(MAX_BATTERY_PROFILE_COUNT));

    systemConfig.current_battery_profile_index = 2;
    TEST_ASSERT_EQUAL_PTR(&batteryProfiles[2], currentBatteryProfile());

    systemConfig.current_battery_profile_index = 9;
    TEST_ASSERT_EQUAL_PTR(&batteryProfiles[0], currentBatteryProfile());
}

static void test_default_throttle_scale_keeps_full_range(void)
{
    systemConfig.current_battery_profile_index = 0;

    TEST_ASSERT_EQUAL_INT16(500, throttleInput(AXIS_FULL));
    TEST_ASSERT_EQUAL_INT16(0, throttleInput(AXIS_HALF));
}

static void test_throttle_scale_anchors(void)
{
    systemConfig.current_battery_profile_index = 0;

    batteryProfiles[0].motor.throttleScale = 0.5f;
    TEST_ASSERT_EQUAL_INT16(0, throttleInput(AXIS_FULL));
    TEST_ASSERT_EQUAL_INT16(-250, throttleInput(AXIS_HALF));

    batteryProfiles[0].motor.throttleScale = 1.0f;
    TEST_ASSERT_EQUAL_INT16(0, throttleInput(AXIS_HALF));
}

static void test_throttle_scale_follows_active_profile(void)
{
    batteryProfiles[0].motor.throttleScale = 1.0f;
    batteryProfiles[1].motor.throttleScale = 0.5f;

    systemConfig.current_battery_profile_index = 0;
    TEST_ASSERT_EQUAL_INT16(500, throttleInput(AXIS_FULL));

    systemConfig.current_battery_profile_index = 1;
    TEST_ASSERT_EQUAL_INT16(0, throttleInput(AXIS_FULL));
}

static void test_select_battery_profile_validates_and_persists(void)
{
    systemConfig.current_battery_profile_index = 1;

    TEST_ASSERT_FALSE(selectProfile(MAX_BATTERY_PROFILE_COUNT, 1));
    TEST_ASSERT_EQUAL_UINT8(1, systemConfig.current_battery_profile_index);

    TEST_ASSERT_FALSE(selectProfile(0, 0));
    TEST_ASSERT_EQUAL_UINT8(1, systemConfig.current_battery_profile_index);

    TEST_ASSERT_TRUE(selectProfile(2, 1));
    TEST_ASSERT_EQUAL_UINT8(2, systemConfig.current_battery_profile_index);

    TEST_ASSERT_TRUE(storageSave());
    systemConfig.current_battery_profile_index = 0;
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_UINT8(2, systemConfig.current_battery_profile_index);
}

static void test_no_configured_source(void)
{
    TEST_ASSERT_FALSE(isBatteryVoltageConfigured());
    TEST_ASSERT_FALSE(isAmperageConfigured());

    batteryMetersConfig.voltageSource = 2; /* VOLTAGE_SENSOR_ESC */
    batteryMetersConfig.current.type = 4;  /* CURRENT_SENSOR_ESC */
    TEST_ASSERT_TRUE(isBatteryVoltageConfigured());
    TEST_ASSERT_TRUE(isAmperageConfigured());
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_battery_profile_defaults);
    RUN_TEST(test_profile_access);
    RUN_TEST(test_default_throttle_scale_keeps_full_range);
    RUN_TEST(test_throttle_scale_anchors);
    RUN_TEST(test_throttle_scale_follows_active_profile);
    RUN_TEST(test_select_battery_profile_validates_and_persists);
    RUN_TEST(test_no_configured_source);
    return UNITY_END();
}
