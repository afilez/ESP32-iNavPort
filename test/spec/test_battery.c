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
#include "fake_ibus_esc.h"
#include "fake_storage.h"
#include "fc/hil.h"
#include "fc/input_table.h"
#include "msp_fc.h"
#include "platform.h"
#include "sensors/battery.h"

#define CMD_SELECT_BATTERY_PROFILE 0x2018
#define AXIS_FULL   32767
#define AXIS_HALF   16384

/* iNav registers the battery task at TASK_PERIOD_HZ(50) (fc_tasks.c:644-649);
 * one tick is 20 ms. */
#define VBAT_TICK_US 20000u
#define VOLTAGE_SENSOR_ESC_PARAM 2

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
    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", VOLTAGE_SENSOR_ESC_PARAM,
                              NULL));
    fakeIbusEscReset();
    hilInit();
    hilSetSimulatorFlags(0);
    batteryInit();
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

/*
 * One 50 Hz battery tick against a fresh ESC telemetry sample.  The fake clock
 * advances with the tick, so the sample stamp stays inside ESC_DATA_MAX_AGE
 * exactly as a live ESC telemetry link would.
 */
static void escTick(uint16_t voltage01V)
{
    fakeStorageAdvanceMs(VBAT_TICK_US / 1000u);
    fakeIbusEscSetVoltage(voltage01V, platformMillis());
    batteryUpdate(VBAT_TICK_US);
}

/*
 * Drive the monitor through the present transition and the non-blocking
 * VBATT_STABLE_DELAY, then assert it settled on a constant source.  Eight
 * ticks cover the filter ramp, the 40 ms stable window and the reset.
 */
static void bringUp(uint16_t voltage01V)
{
    uint8_t i;

    for (i = 0; i < 8; i++) {
        escTick(voltage01V);
    }
    TEST_ASSERT_EQUAL_UINT16(voltage01V, getBatteryVoltage());
    TEST_ASSERT_EQUAL_UINT8(BATTERY_OK, getBatteryState());
}

/*
 * iNav PT1 (common/filter.c:47-50,93-104) with VBATT_LPF_FREQ 1 and the 50 Hz
 * task period:
 *   RC = 1 / (2 * pi * 1 Hz) = 0.15915494 s
 *   alpha = dT / (RC + dT) = 0.02 / 0.17915494 = 0.11163521
 *   state_{n+1} = state_n + alpha * (v - state_n)
 * From the 12.60 V reset the 10.00 V step yields
 *   1230.97, 1205.19, 1182.28 (0.01 V), truncated to 1230, 1205, 1182.
 */
static void test_pt1_filter_matches_inav_formula(void)
{
    bringUp(1260);

    escTick(1000);
    TEST_ASSERT_INT_WITHIN(1, 1231, getBatteryVoltage());
    escTick(1000);
    TEST_ASSERT_INT_WITHIN(1, 1205, getBatteryVoltage());
    escTick(1000);
    TEST_ASSERT_INT_WITHIN(1, 1182, getBatteryVoltage());
}

/*
 * iNav sensors/battery.c:300-303 overwrites the source sample with the
 * simulator vbat and returns before the filter.  Starting from a settled
 * 10.00 V the first simulated tick must therefore read 12.60 V exactly, not
 * the PT1 step (which would be 10.00 + 0.11163521 * 2.60 = 10.29 V).
 */
static void test_hil_vbat_overrides_source_unfiltered(void)
{
    bringUp(1000);

    (void)hilSetActive(true);
    hilSetSimulatorFlags(HIL_FLAG_SIMULATE_BATTERY);
    hilInjectVbat(126);
    batteryUpdate(VBAT_TICK_US);
    TEST_ASSERT_EQUAL_UINT16(1260, getBatteryVoltage());

    batteryUpdate(VBAT_TICK_US);
    TEST_ASSERT_EQUAL_UINT16(1260, getBatteryVoltage());

    (void)hilSetActive(false);
    fakeIbusEscSetVoltage(1000, platformMillis());
    batteryUpdate(VBAT_TICK_US);
    TEST_ASSERT_EQUAL_UINT16(1000, getBatteryVoltage());
}

/*
 * Without HIL_FLAG_SIMULATE_BATTERY the simulator value is ignored and the
 * ESC source is filtered: from a settled 10.00 V toward 9.00 V the next tick
 * is 10.00 + 0.11163521 * (9.00 - 10.00) = 9.89 V.
 */
static void test_hil_vbat_ignored_without_simulate_flag(void)
{
    bringUp(1000);

    (void)hilSetActive(true);
    hilSetSimulatorFlags(0);
    hilInjectVbat(126);
    fakeIbusEscSetVoltage(900, platformMillis());
    batteryUpdate(VBAT_TICK_US);
    TEST_ASSERT_INT_WITHIN(1, 989, getBatteryVoltage());
    TEST_ASSERT_TRUE(getBatteryVoltage() != 1260);
}

/*
 * Fresh ESC telemetry is the source value; a stamp older than
 * ESC_DATA_MAX_AGE (iNav esc_sensor.h:42, 10 ms) makes the source report 0.
 * The stale case lands on the justConnected reset so the zero sample is
 * observable directly instead of through the filter decay.
 */
static void test_esc_source_fresh_and_stale(void)
{
    uint8_t i;

    escTick(1260);
    escTick(1260);
    escTick(1260);
    TEST_ASSERT_EQUAL_UINT8(BATTERY_OK, getBatteryState());

    fakeStorageAdvanceMs(100);
    fakeIbusEscSetVoltage(1260, platformMillis() - 11u);
    batteryUpdate(VBAT_TICK_US);
    TEST_ASSERT_EQUAL_UINT8(BATTERY_OK, getBatteryState());
    batteryUpdate(VBAT_TICK_US);
    TEST_ASSERT_EQUAL_UINT16(0, getBatteryVoltage());

    for (i = 0; i < 100; i++) {
        escTick(0);
    }
    TEST_ASSERT_EQUAL_UINT8(BATTERY_NOT_PRESENT, getBatteryState());
    TEST_ASSERT_EQUAL_UINT16(0, getBatteryVoltage());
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
    RUN_TEST(test_pt1_filter_matches_inav_formula);
    RUN_TEST(test_hil_vbat_overrides_source_unfiltered);
    RUN_TEST(test_hil_vbat_ignored_without_simulate_flag);
    RUN_TEST(test_esc_source_fresh_and_stale);
    return UNITY_END();
}
