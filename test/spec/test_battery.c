/*
 * TODO 8 - battery profile state and throttle scaling.
 *
 * Contract: .sisyphus/plans/kernel-inav-alignment.md TODO 8.
 */
#include "unity.h"

#include <stdint.h>
#include <string.h>

#include "config/feature_map.h"
#include "config/param.h"
#include "config/pg.h"
#include "config/storage.h"
#include "control/setpoint.h"
#include "fake_esc_sensor.h"
#include "fake_storage.h"
#include "fc/hil.h"
#include "fc/input_table.h"
#include "msp_fc.h"
#include "platform.h"
#include "sensors/adc.h"
#include "sensors/battery.h"
#include "sensors/esc_sensor.h"

#define CMD_SELECT_BATTERY_PROFILE 0x2018
#define AXIS_FULL   32767
#define AXIS_HALF   16384

/* iNav registers the battery task at TASK_PERIOD_HZ(50) (fc_tasks.c:644-649);
 * one tick is 20 ms. */
#define VBAT_TICK_US 20000u
#define VOLTAGE_SENSOR_ESC_PARAM 2

static uint32_t s_adcMv[ADC_CHN_COUNT];

uint32_t adcGetMillivolts(uint8_t channel)
{
    if (channel >= ADC_CHN_COUNT) {
        return 0;
    }
    return s_adcMv[channel];
}

static void buildRc(rcChannels_t *rc)
{
    uint8_t i;

    memset(rc, 0, sizeof(*rc));
    rc->count = 4;
    for (i = 0; i < 4; i++) {
        rc->channel[i].data = RC_CHANNEL_CENTER_US;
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
    s_adcMv[ADC_CHN_1] = 0;
    s_adcMv[ADC_CHN_2] = 0;
    fakeEscSensorReset();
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
    TEST_ASSERT_EQUAL_FLOAT(8.0f, batteryProfiles[0].motor.throttleIdle);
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

/* iNav input_table publishes the throttle slot in the raw -500..+500
 * command domain; the battery profile throttleScale is applied around idle in
 * the mixer microsecond domain, not here. */
static void test_input_throttle_domain_matches_raw_q15_anchors(void)
{
    systemConfig.current_battery_profile_index = 0;

    TEST_ASSERT_EQUAL_INT16(500, throttleInput(AXIS_FULL));
    TEST_ASSERT_EQUAL_INT16(0, throttleInput(AXIS_HALF));
    TEST_ASSERT_EQUAL_INT16(-500, throttleInput(0));
}

static void test_input_throttle_domain_ignores_throttle_scale_and_profile(void)
{
    batteryProfiles[0].motor.throttleScale = 0.0f;
    batteryProfiles[1].motor.throttleScale = 0.25f;

    systemConfig.current_battery_profile_index = 0;
    TEST_ASSERT_EQUAL_INT16(500, throttleInput(AXIS_FULL));

    batteryProfiles[0].motor.throttleScale = 2.0f;
    TEST_ASSERT_EQUAL_INT16(500, throttleInput(AXIS_FULL));
    TEST_ASSERT_EQUAL_INT16(0, throttleInput(AXIS_HALF));

    systemConfig.current_battery_profile_index = 1;
    TEST_ASSERT_EQUAL_INT16(500, throttleInput(AXIS_FULL));
    TEST_ASSERT_EQUAL_INT16(0, throttleInput(AXIS_HALF));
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
    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("current_meter_type", 0, NULL));
    batteryInit();
    TEST_ASSERT_FALSE(isBatteryVoltageConfigured());
    TEST_ASSERT_FALSE(isAmperageConfigured());

    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", VOLTAGE_SENSOR_ESC_PARAM,
                              NULL));
    TEST_ASSERT_TRUE(paramSet("current_meter_type", 4, NULL));
    TEST_ASSERT_TRUE(isBatteryVoltageConfigured());
    TEST_ASSERT_TRUE(isAmperageConfigured());

    /* iNav battery.c:521-524 also requires FEATURE_CURRENT_METER. */
    featureClear(FEATURE_CURRENT_METER);
    TEST_ASSERT_FALSE(isAmperageConfigured());
    featureSet(FEATURE_CURRENT_METER);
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
    fakeEscSensorSet(voltage01V, 0, 0);
    batteryUpdate(VBAT_TICK_US);
}

/*
 * Drive the monitor through the present transition and the non-blocking
 * VBATT_STABLE_DELAY, then assert it settled on a constant source.  Eight
 * ticks cover the filter ramp, the 40 ms stable window and the reset.
 */
static void connectPack(uint16_t voltage01V)
{
    uint8_t i;

    for (i = 0; i < 8; i++) {
        escTick(voltage01V);
    }
    TEST_ASSERT_EQUAL_UINT16(voltage01V, getBatteryVoltage());
}

static void bringUp(uint16_t voltage01V)
{
    connectPack(voltage01V);
}

/* 200 ticks is far past the PT1 settle time at the 50 Hz task period. */
static void settle(uint16_t voltage01V)
{
    uint8_t i;

    for (i = 0; i < 200; i++) {
        escTick(voltage01V);
    }
    TEST_ASSERT_INT_WITHIN(1, voltage01V, getBatteryVoltage());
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
    fakeEscSensorSet(1000, 0, 0);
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
    fakeEscSensorSet(900, 0, 0);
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
    fakeEscSensorSet(1260, 0, 11);
    batteryUpdate(VBAT_TICK_US);
    batteryUpdate(VBAT_TICK_US);
    TEST_ASSERT_EQUAL_UINT16(0, getBatteryVoltage());

    for (i = 0; i < 100; i++) {
        escTick(0);
    }
    TEST_ASSERT_EQUAL_UINT8(BATTERY_NOT_PRESENT, getBatteryState());
    TEST_ASSERT_EQUAL_UINT16(0, getBatteryVoltage());
}

/*
 * iNav battery.c:374-382: bat_cells 0 -> (vbat / cellDetect) + 1, 7/9/11
 * round up to 8/10/12, then MIN(..., 12).  Default cellDetect is 425.
 */
/*
 * The ESC sample is the current source too.  A settled 12.34 A sample fills
 * getAmperage(); an aged sample drops it to zero without touching the voltage.
 */
static void test_esc_current_meter_sample(void)
{
    uint8_t i;

    featureSet(FEATURE_CURRENT_METER);
    TEST_ASSERT_TRUE(paramSet("current_meter_type", 4, NULL));
    batteryInit();

    for (i = 0; i < 200; i++) {
        fakeStorageAdvanceMs(VBAT_TICK_US / 1000u);
        fakeEscSensorSet(1260, 1234, 0);
        batteryUpdate(VBAT_TICK_US);
    }
    TEST_ASSERT_INT_WITHIN(1, 1234, getAmperage());
    TEST_ASSERT_TRUE(getMAhDrawn() > 0);

    fakeEscSensorSetAge(ESC_DATA_MAX_AGE + 1);
    batteryUpdate(VBAT_TICK_US);
    TEST_ASSERT_EQUAL_INT16(0, getAmperage());
}

static void test_cell_count_from_injected_voltage(void)
{
    connectPack(1260);
    TEST_ASSERT_EQUAL_UINT8(3, getBatteryCellCount());
    TEST_ASSERT_EQUAL_UINT16(420, getBatteryAverageCellVoltage());

    batteryInit();
    connectPack(2560);
    TEST_ASSERT_EQUAL_UINT8(8, getBatteryCellCount());

    batteryInit();
    connectPack(3400);
    TEST_ASSERT_EQUAL_UINT8(10, getBatteryCellCount());

    batteryInit();
    connectPack(4250);
    TEST_ASSERT_EQUAL_UINT8(12, getBatteryCellCount());

    batteryInit();
    connectPack(6000);
    TEST_ASSERT_EQUAL_UINT8(12, getBatteryCellCount());
}

/* iNav battery.c:373-375: a configured cell count wins over detection. */
static void test_configured_cell_count_overrides_detection(void)
{
    TEST_ASSERT_TRUE(paramSet("bat_cells", 4, NULL));

    bringUp(1260);
    TEST_ASSERT_EQUAL_UINT8(4, getBatteryCellCount());
    TEST_ASSERT_EQUAL_UINT16(315, getBatteryAverageCellVoltage());
}

/*
 * iNav battery.c:385-390: the pack thresholds are cell count times the
 * parameter values, not constants.  With cells 3 and warning 400 the warning
 * threshold is 1200, so 1189 must warn; the default 350 (1050) would not.
 * With min 300 the critical threshold is 900, so 891 stays in warning; the
 * default 330 (990) would already be critical.
 */
static void test_thresholds_follow_parameters(void)
{
    TEST_ASSERT_TRUE(paramSet("bat_cells", 3, NULL));
    TEST_ASSERT_TRUE(paramSet("vbat_warning_cell_voltage", 400, NULL));
    TEST_ASSERT_TRUE(paramSet("vbat_min_cell_voltage", 300, NULL));

    bringUp(1260);
    TEST_ASSERT_EQUAL_UINT8(BATTERY_OK, getBatteryState());

    settle(1189);
    TEST_ASSERT_EQUAL_UINT8(BATTERY_WARNING, getBatteryState());

    settle(891);
    TEST_ASSERT_EQUAL_UINT8(BATTERY_WARNING, getBatteryState());

    settle(889);
    TEST_ASSERT_EQUAL_UINT8(BATTERY_CRITICAL, getBatteryState());
}

/*
 * iNav battery.c:314-340 hysteresis, VBATT_HYSTERESIS 10: a transition needs
 * warning - 10 / critical - 10 and a recovery needs warning + 10 /
 * critical + 10.
 */
static void test_voltage_state_hysteresis(void)
{
    TEST_ASSERT_TRUE(paramSet("bat_cells", 3, NULL));

    bringUp(1260);
    TEST_ASSERT_EQUAL_UINT8(BATTERY_OK, getBatteryState());

    settle(1041);
    TEST_ASSERT_EQUAL_UINT8(BATTERY_OK, getBatteryState());

    settle(1039);
    TEST_ASSERT_EQUAL_UINT8(BATTERY_WARNING, getBatteryState());

    settle(1059);
    TEST_ASSERT_EQUAL_UINT8(BATTERY_WARNING, getBatteryState());

    settle(1062);
    TEST_ASSERT_EQUAL_UINT8(BATTERY_OK, getBatteryState());

    settle(1039);
    TEST_ASSERT_EQUAL_UINT8(BATTERY_WARNING, getBatteryState());

    settle(981);
    TEST_ASSERT_EQUAL_UINT8(BATTERY_WARNING, getBatteryState());

    settle(979);
    TEST_ASSERT_EQUAL_UINT8(BATTERY_CRITICAL, getBatteryState());

    settle(1000);
    TEST_ASSERT_EQUAL_UINT8(BATTERY_CRITICAL, getBatteryState());

    settle(1002);
    TEST_ASSERT_EQUAL_UINT8(BATTERY_WARNING, getBatteryState());
}

/* iNav battery.c:397-403: no pack leaves the cell count at zero. */
static void test_no_pack_reports_zero_cells(void)
{
    TEST_ASSERT_EQUAL_UINT8(0, getBatteryCellCount());

    bringUp(1260);
    TEST_ASSERT_EQUAL_UINT8(3, getBatteryCellCount());

    settle(0);
    TEST_ASSERT_EQUAL_UINT8(BATTERY_NOT_PRESENT, getBatteryState());
    TEST_ASSERT_EQUAL_UINT8(0, getBatteryCellCount());
    TEST_ASSERT_EQUAL_UINT16(0, getBatteryAverageCellVoltage());
}

/*
 * iNav battery.c:390,408-416: capacity thresholds need FEATURE_CURRENT_METER,
 * a configured current meter, a full pack, and all three capacity values.
 */
static void test_capacity_thresholds_require_all_conditions(void)
{
    batteryProfiles[0].capacity.value = 3000;
    batteryProfiles[0].capacity.warning = 2500;
    batteryProfiles[0].capacity.critical = 2000;
    batteryProfiles[0].capacity.unit = 0;
    TEST_ASSERT_TRUE(paramSet("current_meter_type", 4, NULL));

    bringUp(1260);
    TEST_ASSERT_TRUE(batteryWasFullWhenPluggedIn());
    TEST_ASSERT_TRUE(batteryUsesCapacityThresholds());
    TEST_ASSERT_EQUAL_UINT32(1000, getBatteryRemainingCapacity());

    featureClear(FEATURE_CURRENT_METER);
    batteryInit();
    bringUp(1260);
    TEST_ASSERT_FALSE(batteryUsesCapacityThresholds());

    featureSet(FEATURE_CURRENT_METER);
    TEST_ASSERT_TRUE(paramSet("current_meter_type", 0, NULL));
    batteryInit();
    bringUp(1260);
    TEST_ASSERT_FALSE(batteryUsesCapacityThresholds());

    TEST_ASSERT_TRUE(paramSet("current_meter_type", 4, NULL));
    batteryInit();
    bringUp(1200);
    TEST_ASSERT_FALSE(batteryWasFullWhenPluggedIn());
    TEST_ASSERT_FALSE(batteryUsesCapacityThresholds());

    batteryInit();
    batteryProfiles[0].capacity.warning = 0;
    bringUp(1260);
    TEST_ASSERT_FALSE(batteryUsesCapacityThresholds());

    batteryProfiles[0].capacity.warning = 2500;
    batteryProfiles[0].capacity.value = 0;
    batteryInit();
    bringUp(1260);
    TEST_ASSERT_FALSE(batteryUsesCapacityThresholds());

    batteryProfiles[0].capacity.value = 3000;
    batteryProfiles[0].capacity.critical = 0;
    batteryInit();
    bringUp(1260);
    TEST_ASSERT_FALSE(batteryUsesCapacityThresholds());
}

static void adcTicks(uint8_t count)
{
    for (uint8_t i = 0; i < count; i++) {
        fakeStorageAdvanceMs(VBAT_TICK_US / 1000u);
        batteryUpdate(VBAT_TICK_US);
    }
}

static void test_adc_voltage_formula(void)
{
    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", ADC_CHN_1, NULL));
    TEST_ASSERT_TRUE(paramSet("current_meter_type", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("vbat_scale", 1076, NULL));
    /* 1650 mV * 1076 / 1000 = 1775.4 -> 1775 (0.01 V). */
    s_adcMv[ADC_CHN_1] = 1650;
    batteryInit();
    adcTicks(8);
    TEST_ASSERT_EQUAL_UINT16(1775, getBatteryVoltage());

    batteryInit();
    s_adcMv[ADC_CHN_1] = 3000;
    adcTicks(8);
    TEST_ASSERT_EQUAL_UINT16(3228, getBatteryVoltage());

    batteryInit();
    s_adcMv[ADC_CHN_1] = 0;
    adcTicks(8);
    TEST_ASSERT_EQUAL_UINT16(0, getBatteryVoltage());
}

static void test_adc_current_formula(void)
{
    uint8_t i;

    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("current_meter_type", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", ADC_CHN_2, NULL));
    TEST_ASSERT_TRUE(paramSet("current_meter_scale", 376, NULL));
    TEST_ASSERT_TRUE(paramSet("current_meter_offset", 1, NULL));
    featureSet(FEATURE_CURRENT_METER);
    /* 1650 mV * 1000 - 1 mV * 1000 = 1649000 uV; / 376 = 4385.6 -> 4385. */
    s_adcMv[ADC_CHN_2] = 1650;
    batteryInit();

    for (i = 0; i < 200; i++) {
        batteryUpdate(VBAT_TICK_US);
    }
    TEST_ASSERT_INT_WITHIN(1, 4385, getAmperage());
    TEST_ASSERT_TRUE(getMAhDrawn() > 0);

    TEST_ASSERT_TRUE(paramSet("current_meter_type", 0, NULL));
    batteryInit();
    for (i = 0; i < 20; i++) {
        batteryUpdate(VBAT_TICK_US);
    }
    TEST_ASSERT_EQUAL_INT16(0, getAmperage());
}

static void test_current_meter_sources(void)
{
    uint8_t i;

    TEST_ASSERT_TRUE(paramSet("current_meter_type", 4, NULL));
    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", VOLTAGE_SENSOR_ESC_PARAM,
                              NULL));
    featureSet(FEATURE_CURRENT_METER);
    batteryInit();
    for (i = 0; i < 200; i++) {
        fakeStorageAdvanceMs(VBAT_TICK_US / 1000u);
        fakeEscSensorSet(1260, 1234, 0);
        batteryUpdate(VBAT_TICK_US);
    }
    TEST_ASSERT_INT_WITHIN(1, 1234, getAmperage());

    TEST_ASSERT_TRUE(paramSet("current_meter_type", 5, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", ADC_CHN_2, NULL));
    TEST_ASSERT_TRUE(paramSet("current_meter_scale", 376, NULL));
    TEST_ASSERT_TRUE(paramSet("current_meter_offset", 1, NULL));
    s_adcMv[ADC_CHN_2] = 1650;
    batteryInit();
    for (i = 0; i < 200; i++) {
        batteryUpdate(VBAT_TICK_US);
    }
    TEST_ASSERT_INT_WITHIN(1, 4385, getAmperage());
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_battery_profile_defaults);
    RUN_TEST(test_profile_access);
    RUN_TEST(test_input_throttle_domain_matches_raw_q15_anchors);
    RUN_TEST(test_input_throttle_domain_ignores_throttle_scale_and_profile);
    RUN_TEST(test_select_battery_profile_validates_and_persists);
    RUN_TEST(test_no_configured_source);
    RUN_TEST(test_pt1_filter_matches_inav_formula);
    RUN_TEST(test_hil_vbat_overrides_source_unfiltered);
    RUN_TEST(test_hil_vbat_ignored_without_simulate_flag);
    RUN_TEST(test_esc_source_fresh_and_stale);
    RUN_TEST(test_esc_current_meter_sample);
    RUN_TEST(test_cell_count_from_injected_voltage);
    RUN_TEST(test_configured_cell_count_overrides_detection);
    RUN_TEST(test_thresholds_follow_parameters);
    RUN_TEST(test_voltage_state_hysteresis);
    RUN_TEST(test_no_pack_reports_zero_cells);
    RUN_TEST(test_capacity_thresholds_require_all_conditions);
    RUN_TEST(test_adc_voltage_formula);
    RUN_TEST(test_adc_current_formula);
    RUN_TEST(test_current_meter_sources);
    return UNITY_END();
}
