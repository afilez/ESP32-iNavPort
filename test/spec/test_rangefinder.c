/*
 * Rangefinder subsystem host tests.
 *
 * Provenance: iNav 8.0 sensors/rangefinder.c, io/rangefinder_msp.c,
 * io/rangefinder_fake.c, drivers/rangefinder/rangefinder_virtual.c and
 * sensors/diagnostics.c.  The MSP decode path goes through the real
 * mspFcHandle() entry point.
 */
#include "unity.h"
#include "msp_fc.h"
#include "msp_sensor.h"
#include "target_config.h"

#include "config/feature_map.h"
#include "config/param.h"
#include "config/param_inav_index.h"
#include "config/pg.h"
#include "config/pg_registry.h"
#include "config/port_config.h"
#include "control/mixer.h"
#include "control/setpoint.h"
#include "fc/controlrate_profile.h"
#include "fc/hil.h"
#include "fc/logic_conditions.h"
#include "fc/rc_adjustments.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "led/led_config.h"
#include "led/led_strip.h"
#include "mock_ws2812.h"
#include "nav/alt_estimator.h"
#include "nav/gnss_solution.h"
#include "nav/nmea.h"
#include "fc/legacy_config.h"
#include "nav/fw_autoland.h"
#include "nav/mission.h"
#include "nav/position.h"
#include "nav/safehome.h"
#include "nav/waypoint.h"
#include "osd/osd.h"
#include "pwm/output_slot.h"
#include "rc/failsafe.h"
#include "sensors/battery.h"
#include "sensors/barometer.h"
#include "sensors/calibration.h"
#include "sensors/mag_cal.h"
#include "sensors/sensor_bus.h"

#include <math.h>
#include <stdint.h>
#include <string.h>
#include "sensors/diagnostics.h"
#include "sensors/rangefinder.h"

#include "msp_fc_test_doubles.inc"

/* pg.c is not linked here, so the PG 1006 state lives in this fixture. */
rangefinderConfig_t rangefinderConfig;

#define Q16_COS30 56756

static void makePosition(position_t *pos, int32_t northCm, int32_t eastCm,
                         int32_t altitudeCm)
{
    memset(pos, 0, sizeof(*pos));
    pos->valid = true;
    pos->originSet = true;
    pos->northCm = northCm;
    pos->eastCm = eastCm;
    pos->altMm = altitudeCm * 10L;
}

static void configureRangefinder(uint8_t hardware, uint8_t medianFilter)
{
    TEST_ASSERT_TRUE(paramSet("rangefinder_hardware", hardware, NULL));
    TEST_ASSERT_TRUE(paramSet("rangefinder_median_filter", medianFilter, NULL));
    rangefinderConfig.rangefinder_hardware = hardware;
    rangefinderConfig.use_median_filtering = medianFilter;
    memset(&rangefinder, 0, sizeof(rangefinder));
    TEST_ASSERT_EQUAL(hardware == RANGEFINDER_MSP ||
                          hardware == RANGEFINDER_FAKE,
                      rangefinderInit());
}

static void feedRangefinderFrame(uint8_t quality, int32_t distanceMm)
{
    mspPacket_t request;
    mspSensorRangefinderDataMessage_t message;
    uint8_t reply[16];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(&message, 0, sizeof(message));
    message.quality = quality;
    message.distanceMm = distanceMm;

    request.version = 2;
    request.cmd = MSP2_SENSOR_RANGEFINDER;
    request.dataSize = (uint16_t)sizeof(message);
    memcpy(request.payload, &message, sizeof(message));

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
}

static void moveToGlideStage(void)
{
    position_t pos;
    fwAutolandOutput_t output;
    navFwAutolandApproach_t approach;

    memset(&approach, 0, sizeof(approach));
    approach.approachAlt = 5000;
    approach.landAlt = 0;
    approach.isSeaLevelRef = false;
    approach.approachDirection = FW_AUTOLAND_APPROACH_DIRECTION_RIGHT;
    approach.landApproachHeading1 = 180;

    fwAutolandReset();
    resetFwAutolandApproach(-1);
    TEST_ASSERT_TRUE(fwAutolandSetApproach(FW_AUTOLAND_MISSION_APPROACH_BASE,
                                           &approach));

    makePosition(&pos, 0, 0, 5000);
    s_nowMs = 0U;
    fwAutolandStart(0, 0, 0, FW_AUTOLAND_MISSION_APPROACH_BASE, 0, 5000, 0U);
    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_STAGE_LOITER,
                          fwAutolandUpdate(&pos, false, 0, 0, 0U, false, 15U,
                                           &output));

    s_nowMs = 30000U;
    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_STAGE_APPROACH,
                          fwAutolandUpdate(&pos, true, 0, 0, s_nowMs, false,
                                           15U, &output));

    makePosition(&pos, 0, 0, 200);
    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_STAGE_GLIDE,
                          fwAutolandUpdate(&pos, true, 0, 0, s_nowMs, false,
                                           15U, &output));
}

static void test_hardware_none_reports_none_and_out_of_range(void)
{
    configureRangefinder(RANGEFINDER_NONE, 0);

    TEST_ASSERT_EQUAL(HW_SENSOR_NONE, getHwRangefinderStatus());
    TEST_ASSERT_EQUAL_INT32(RANGEFINDER_OUT_OF_RANGE,
                            rangefinderGetLatestAltitude());
    TEST_ASSERT_TRUE(rangefinderProcess(65536));
    TEST_ASSERT_EQUAL_INT32(RANGEFINDER_OUT_OF_RANGE,
                            rangefinderGetLatestAltitude());
}

static void test_virtual_device_constants_match_inav(void)
{
    configureRangefinder(RANGEFINDER_FAKE, 0);

    TEST_ASSERT_EQUAL_UINT32(30, rangefinder.dev.delayMs);
    TEST_ASSERT_EQUAL_INT16(250, rangefinder.dev.maxRangeCm);
    TEST_ASSERT_EQUAL_INT16(900, rangefinder.dev.detectionConeDeciDegrees);
    TEST_ASSERT_EQUAL_INT16(900,
                            rangefinder.dev.detectionConeExtendedDeciDegrees);
    TEST_ASSERT_EQUAL_INT32(30, rangefinderUpdate());
}

static void test_msp_frame_sets_centimetres_and_ok_status(void)
{
    configureRangefinder(RANGEFINDER_MSP, 0);
    TEST_ASSERT_EQUAL(HW_SENSOR_OK, getHwRangefinderStatus());

    feedRangefinderFrame(100U, 1234);
    TEST_ASSERT_TRUE(rangefinderProcess(65536));
    TEST_ASSERT_EQUAL_INT32(123, rangefinderGetLatestRawAltitude());
    TEST_ASSERT_EQUAL_INT32(123, rangefinderGetLatestAltitude());
    TEST_ASSERT_EQUAL(HW_SENSOR_OK, getHwRangefinderStatus());

    /* One frame is one sample: the next read is NO_NEW_DATA. */
    TEST_ASSERT_FALSE(rangefinderProcess(65536));
    TEST_ASSERT_EQUAL_INT32(123, rangefinderGetLatestAltitude());
}

static void test_non_positive_distance_is_out_of_range(void)
{
    configureRangefinder(RANGEFINDER_MSP, 0);

    feedRangefinderFrame(50U, 0);
    TEST_ASSERT_TRUE(rangefinderProcess(65536));
    TEST_ASSERT_EQUAL_INT32(RANGEFINDER_OUT_OF_RANGE,
                            rangefinderGetLatestRawAltitude());
    TEST_ASSERT_EQUAL_INT32(RANGEFINDER_OUT_OF_RANGE,
                            rangefinderGetLatestAltitude());

    feedRangefinderFrame(50U, -500);
    TEST_ASSERT_TRUE(rangefinderProcess(65536));
    TEST_ASSERT_EQUAL_INT32(RANGEFINDER_OUT_OF_RANGE,
                            rangefinderGetLatestRawAltitude());
}

static void test_no_frame_for_500ms_is_unhealthy(void)
{
    configureRangefinder(RANGEFINDER_MSP, 0);

    feedRangefinderFrame(100U, 1000);
    TEST_ASSERT_TRUE(rangefinderProcess(65536));
    TEST_ASSERT_EQUAL(HW_SENSOR_OK, getHwRangefinderStatus());

    s_nowMs = 500U;
    TEST_ASSERT_EQUAL(HW_SENSOR_UNHEALTHY, getHwRangefinderStatus());
}

static void test_median_filter_uses_five_samples(void)
{
    static const int32_t samples[5] = {100, 200, 300, 400, 500};
    int32_t expected[5] = {100, 200, 300, 400, 300};

    configureRangefinder(RANGEFINDER_FAKE, 1);

    for (size_t i = 0; i < 5; ++i) {
        fakeRangefindersSetData(samples[i]);
        TEST_ASSERT_TRUE(rangefinderProcess(65536));
        TEST_ASSERT_EQUAL_INT32(expected[i],
                                rangefinderGetLatestRawAltitude());
    }
}

static void test_median_filter_off_keeps_raw_sample(void)
{
    configureRangefinder(RANGEFINDER_FAKE, 0);

    fakeRangefindersSetData(321);
    TEST_ASSERT_TRUE(rangefinderProcess(65536));
    TEST_ASSERT_EQUAL_INT32(321, rangefinderGetLatestRawAltitude());
}

static void test_tilt_correction_uses_q16_cosine(void)
{
    configureRangefinder(RANGEFINDER_FAKE, 0);

    TEST_ASSERT_INT32_WITHIN(100, 46341, rangefinder.maxTiltCos);

    fakeRangefindersSetData(100);
    TEST_ASSERT_TRUE(rangefinderProcess(Q16_COS30));
    TEST_ASSERT_EQUAL_INT32(86, rangefinderGetLatestAltitude());

    fakeRangefindersSetData(100);
    TEST_ASSERT_TRUE(rangefinderProcess(32768));
    TEST_ASSERT_EQUAL_INT32(RANGEFINDER_OUT_OF_RANGE,
                            rangefinderGetLatestAltitude());
}

static void test_autoland_flare_opens_with_healthy_fake(void)
{
    position_t pos;
    fwAutolandOutput_t output;

    configureRangefinder(RANGEFINDER_FAKE, 0);
    moveToGlideStage();

    fakeRangefindersSetData(150);
    TEST_ASSERT_TRUE(rangefinderProcess(65536));
    TEST_ASSERT_EQUAL(HW_SENSOR_OK, getHwRangefinderStatus());

    makePosition(&pos, 0, 0, 150);
    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_STAGE_FLARE,
                          fwAutolandUpdate(&pos, true, 0, 0, s_nowMs, false,
                                           15U, &output));
    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_STATE_FLARE, output.subState);
}

static void test_autoland_stays_glide_when_rangefinder_unhealthy(void)
{
    position_t pos;
    fwAutolandOutput_t output;

    configureRangefinder(RANGEFINDER_FAKE, 0);
    moveToGlideStage();

    fakeRangefindersSetData(150);
    TEST_ASSERT_TRUE(rangefinderProcess(65536));
    s_nowMs += 501U;
    TEST_ASSERT_EQUAL(HW_SENSOR_UNHEALTHY, getHwRangefinderStatus());

    makePosition(&pos, 0, 0, 150);
    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_STAGE_GLIDE,
                          fwAutolandUpdate(&pos, true, 0, 0, s_nowMs, false,
                                           15U, &output));
    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_STATE_GLIDE, output.subState);
}

static void test_autoland_stays_glide_when_rangefinder_none(void)
{
    position_t pos;
    fwAutolandOutput_t output;

    configureRangefinder(RANGEFINDER_NONE, 0);
    moveToGlideStage();
    TEST_ASSERT_EQUAL(HW_SENSOR_NONE, getHwRangefinderStatus());

    makePosition(&pos, 0, 0, 150);
    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_STAGE_GLIDE,
                          fwAutolandUpdate(&pos, true, 0, 0, s_nowMs, false,
                                           15U, &output));
    TEST_ASSERT_EQUAL_INT(FW_AUTOLAND_STATE_GLIDE, output.subState);
}

void setUp(void)
{
    TEST_ASSERT_TRUE(paramInit());
    s_nowMs = 0U;
    memset(&rangefinderConfig, 0, sizeof(rangefinderConfig));
    memset(&rangefinder, 0, sizeof(rangefinder));
    mspPacketReset();
    fwAutolandReset();
    resetFwAutolandApproach(-1);
}

void tearDown(void)
{
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_hardware_none_reports_none_and_out_of_range);
    RUN_TEST(test_virtual_device_constants_match_inav);
    RUN_TEST(test_msp_frame_sets_centimetres_and_ok_status);
    RUN_TEST(test_non_positive_distance_is_out_of_range);
    RUN_TEST(test_no_frame_for_500ms_is_unhealthy);
    RUN_TEST(test_median_filter_uses_five_samples);
    RUN_TEST(test_median_filter_off_keeps_raw_sample);
    RUN_TEST(test_tilt_correction_uses_q16_cosine);
    RUN_TEST(test_autoland_flare_opens_with_healthy_fake);
    RUN_TEST(test_autoland_stays_glide_when_rangefinder_unhealthy);
    RUN_TEST(test_autoland_stays_glide_when_rangefinder_none);
    return UNITY_END();
}