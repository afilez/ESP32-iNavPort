#include "unity.h"

#include "config/param.h"
#include "config/pg.h"
#include "config/pg_registry.h"
#include "control/mixer.h"
#include "control/pid.h"
#include "fc/controlrate_profile.h"
#include "fc/legacy_config.h"
#include "fc/rc_adjustments.h"
#include "fc/rc_modes.h"
#include "sensors/battery.h"

#include <stdint.h>
#include <string.h>

static uint8_t s_blob[OSD_LAYOUTS_BLOB_SIZE];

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
 * table through the migration path: the mixer is empty (the operator
 * provisions an airframe mixer), servo travel and PID limits are the
 * documented defaults.
 */
static void test_factory_defaults(void)
{
    const servoMixer_t *rules = mixerProfiles[0].ServoMixers;

    TEST_ASSERT_EQUAL_UINT8(PLATFORM_AIRPLANE,
                            mixerProfiles[0].mixer_config.platformType);
    TEST_ASSERT_EQUAL_HEX16(0xFFFF,
                            mixerProfiles[0].mixer_config.appliedMixerPreset);
    for (uint8_t profile = 0; profile < MAX_MIXER_PROFILE_COUNT; profile++) {
        for (uint8_t i = 0; i < MAX_SERVO_RULES; i++) {
            TEST_ASSERT_EQUAL_INT16(0, mixerProfiles[profile].ServoMixers[i].rate);
            TEST_ASSERT_EQUAL_INT8(
                -1, mixerProfiles[profile].ServoMixers[i].conditionId);
        }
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
    TEST_ASSERT_EQUAL_INT16(450, pidProfiles[0].max_angle_inclination[1]);
    TEST_ASSERT_EQUAL_INT16(1500, pidProfiles[0].fixedWingReferenceAirspeed);
    TEST_ASSERT_EQUAL_INT32(pidGainFromWire(40),
                            pidProfiles[0].bank_mc.pid[PID_ROLL].P);
    TEST_ASSERT_EQUAL_INT32(pidGainFromWire(85),
                            pidProfiles[0].bank_mc.pid[PID_YAW].P);
    TEST_ASSERT_EQUAL_INT32(pidGainFromWire(40),
                            pidProfiles[1].bank_mc.pid[PID_ROLL].P);

    TEST_ASSERT_EQUAL_UINT8(70, controlRateProfiles[0].stabilized.rcExpo8);
    TEST_ASSERT_EQUAL_UINT8(20, controlRateProfiles[0].stabilized.rcYawExpo8);
    TEST_ASSERT_EQUAL_UINT8(20, controlRateProfiles[0].stabilized.rates[0]);
    TEST_ASSERT_EQUAL_UINT8(20, controlRateProfiles[0].stabilized.rates[2]);
    TEST_ASSERT_EQUAL_UINT8(50, controlRateProfiles[1].throttle.rcMid8);

    TEST_ASSERT_EQUAL_FLOAT(1.0f, batteryProfiles[0].motor.throttleScale);
    TEST_ASSERT_EQUAL_FLOAT(8.0f, batteryProfiles[0].motor.throttleIdle);
    TEST_ASSERT_EQUAL_UINT16(1000, batteryProfiles[0].failsafe_throttle);

    TEST_ASSERT_EQUAL_UINT8(BOXARM,
                            (uint8_t)modeActivationConditions[0].modeId);
    TEST_ASSERT_EQUAL_UINT8(24, modeActivationConditions[0].range.startStep);
    TEST_ASSERT_EQUAL_UINT8(48, modeActivationConditions[0].range.endStep);
    TEST_ASSERT_EQUAL_UINT8(BOXID_NONE,
                            (uint8_t)modeActivationConditions[1].modeId);

    TEST_ASSERT_EQUAL_UINT8(0, adjustmentRanges[0].adjustmentFunction);
    TEST_ASSERT_EQUAL_UINT8(0, systemConfig.current_profile_index);

    {
        static const uint8_t expectedMap[RX_MAP_COUNT] = {
            1u, 2u, 4u, 3u, 5u, 6u, 7u, 8u
        };

        for (uint8_t i = 0; i < RX_MAP_COUNT; i++) {
            TEST_ASSERT_EQUAL_UINT8(expectedMap[i],
                                    rxInputConfig.channelMap[i]);
        }
    }
    for (uint8_t i = 0; i < RX_RANGE_CHANNEL_COUNT; i++) {
        TEST_ASSERT_EQUAL_UINT16(1000, rxInputConfig.rxrangeMin[i]);
        TEST_ASSERT_EQUAL_UINT16(2000, rxInputConfig.rxrangeMax[i]);
    }
}

static void test_blob_sizes(void)
{
    TEST_ASSERT_EQUAL_UINT32(20u, systemConfigStorageBlob(s_blob, sizeof(s_blob)));
    TEST_ASSERT_EQUAL_UINT32(400u,
                             mixerProfilesStorageBlob(s_blob, sizeof(s_blob)));
    TEST_ASSERT_EQUAL_UINT32(1080u,
                             pidProfilesStorageBlob(s_blob, sizeof(s_blob)));
    TEST_ASSERT_EQUAL_UINT32(78u, controlRateProfilesStorageBlob(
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
    TEST_ASSERT_EQUAL_UINT32(72u,
                             rxInputConfigStorageBlob(s_blob, sizeof(s_blob)));
    TEST_ASSERT_EQUAL_UINT32(192u,
                             motorProfileStorageBlob(s_blob, sizeof(s_blob)));
    TEST_ASSERT_EQUAL_UINT32(6u,
                             boardAlignmentStorageBlob(s_blob, sizeof(s_blob)));
    TEST_ASSERT_EQUAL_UINT32(8u,
                             compassConfigStorageBlob(s_blob, sizeof(s_blob)));
    TEST_ASSERT_EQUAL_UINT32(16u,
                             gpsConfigStorageBlob(s_blob, sizeof(s_blob)));
    TEST_ASSERT_EQUAL_UINT32(
        10u, rcControlsConfigStorageBlob(s_blob, sizeof(s_blob)));
    TEST_ASSERT_EQUAL_UINT32(1336u,
                             osdLayoutsStorageBlob(s_blob, sizeof(s_blob)));

    TEST_ASSERT_EQUAL_UINT32(4600u, PG_BLOCK_BLOB_SIZE_TOTAL);
    TEST_ASSERT_EQUAL_UINT32(4760u,
                             PG_BLOCK_BLOB_SIZE_TOTAL + 20u * 8u);
}

static int32_t gpsParamDefault(const char *name)
{
    for (int i = 0; i < paramCount(); ++i) {
        const paramDef_t *p = paramAt(i);
        if (p != NULL && strcmp(p->name, name) == 0) {
            return p->defaultValue;
        }
    }
    TEST_FAIL_MESSAGE("gps parameter missing");
    return -1;
}

static void assertGpsDefaults(void)
{
    TEST_ASSERT_EQUAL_UINT8(0, gpsConfig.provider);
    TEST_ASSERT_EQUAL_UINT8(6, gpsConfig.sbasMode);
    TEST_ASSERT_EQUAL_UINT8(1, gpsConfig.autoConfig);
    TEST_ASSERT_EQUAL_UINT8(1, gpsConfig.autoBaud);
    TEST_ASSERT_EQUAL_UINT8(3, gpsConfig.dynModel);
    TEST_ASSERT_EQUAL_UINT8(0, gpsConfig.ubloxGalileo);
    TEST_ASSERT_EQUAL_UINT8(0, gpsConfig.ubloxBeidou);
    TEST_ASSERT_EQUAL_UINT8(0, gpsConfig.ubloxGlonass);
    TEST_ASSERT_EQUAL_UINT8(6, gpsConfig.gpsMinSats);
    TEST_ASSERT_EQUAL_UINT8(10, gpsConfig.ubloxNavHz);
    TEST_ASSERT_EQUAL_UINT8(5, gpsConfig.autoBaudMax);

    TEST_ASSERT_EQUAL_INT32(gpsParamDefault("gps_provider"),
                            gpsConfig.provider);
    TEST_ASSERT_EQUAL_INT32(gpsParamDefault("gps_sbas_mode"),
                            gpsConfig.sbasMode);
    TEST_ASSERT_EQUAL_INT32(gpsParamDefault("gps_auto_config"),
                            gpsConfig.autoConfig);
    TEST_ASSERT_EQUAL_INT32(gpsParamDefault("gps_auto_baud"),
                            gpsConfig.autoBaud);
    TEST_ASSERT_EQUAL_INT32(gpsParamDefault("gps_dyn_model"),
                            gpsConfig.dynModel);
    TEST_ASSERT_EQUAL_INT32(gpsParamDefault("gps_ublox_use_galileo"),
                            gpsConfig.ubloxGalileo);
    TEST_ASSERT_EQUAL_INT32(gpsParamDefault("gps_ublox_use_beidou"),
                            gpsConfig.ubloxBeidou);
    TEST_ASSERT_EQUAL_INT32(gpsParamDefault("gps_ublox_use_glonass"),
                            gpsConfig.ubloxGlonass);
    TEST_ASSERT_EQUAL_INT32(gpsParamDefault("gps_min_sats"),
                            gpsConfig.gpsMinSats);
    TEST_ASSERT_EQUAL_INT32(gpsParamDefault("gps_ublox_nav_hz"),
                            gpsConfig.ubloxNavHz);
    TEST_ASSERT_EQUAL_INT32(gpsParamDefault("gps_auto_baud_max_supported"),
                            gpsConfig.autoBaudMax);
}

static void test_gps_config_defaults(void)
{
    TEST_ASSERT_EQUAL_UINT32(16u, sizeof(gpsConfig_t));

    gpsConfigReset();
    assertGpsDefaults();

    TEST_ASSERT_TRUE(paramDefaults());
    pgResetAll();
    assertGpsDefaults();
}

static void test_gps_config_live_binding_and_reset(void)
{
    int32_t applied = 0;
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramSet("gps_provider", 3, &applied));
    TEST_ASSERT_TRUE(paramSet("gps_sbas_mode", 2, &applied));
    TEST_ASSERT_EQUAL_UINT8(3, gpsConfig.provider);
    TEST_ASSERT_EQUAL_UINT8(2, gpsConfig.sbasMode);

    gpsConfigReset();
    TEST_ASSERT_EQUAL_UINT8(3, gpsConfig.provider);
    TEST_ASSERT_EQUAL_UINT8(2, gpsConfig.sbasMode);
    TEST_ASSERT_TRUE(paramGet("gps_provider", &value));
    TEST_ASSERT_EQUAL_INT32(3, value);
    TEST_ASSERT_TRUE(paramGet("gps_sbas_mode", &value));
    TEST_ASSERT_EQUAL_INT32(2, value);

    gpsConfigResetToDefaults();
    assertGpsDefaults();
    TEST_ASSERT_TRUE(paramGet("gps_provider", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
}

static void test_gps_config_blob_preserves_live_fields_and_reserved(void)
{
    int32_t applied = 0;

    memset(s_blob, 0xAA, sizeof(s_blob));
    TEST_ASSERT_TRUE(paramSet("gps_provider", 3, &applied));
    TEST_ASSERT_TRUE(paramSet("gps_min_sats", 9, &applied));
    TEST_ASSERT_EQUAL_UINT32(16u, gpsConfigStorageBlob(s_blob, sizeof(s_blob)));
    TEST_ASSERT_EQUAL_UINT8(3u, s_blob[0]);
    TEST_ASSERT_EQUAL_UINT8(9u, s_blob[8]);
    for (uint8_t i = 11; i < 16; i++) {
        TEST_ASSERT_EQUAL_UINT8(0u, s_blob[i]);
    }
    TEST_ASSERT_EQUAL_UINT8(3u, gpsConfig.provider);
    TEST_ASSERT_EQUAL_UINT8(9u, gpsConfig.gpsMinSats);
}

static void test_v19_blocks_round_trip(void)
{
    int32_t applied = 0;
    int32_t value = 0;
    const paramEnum_t *alignMag = paramEnumByName("align_mag");
    const paramEnum_t *provider = paramEnumByName("gps_provider");
    const paramEnum_t *sbas = paramEnumByName("gps_sbas_mode");

    TEST_ASSERT_EQUAL_UINT32(16u, sizeof(motorMixer_t));
    TEST_ASSERT_EQUAL_UINT32(192u, sizeof(motorProfile_t));
    TEST_ASSERT_EQUAL_UINT32(6u, sizeof(boardAlignment_t));
    TEST_ASSERT_EQUAL_UINT32(8u, sizeof(compassConfig_t));
    TEST_ASSERT_EQUAL_UINT32(16u, sizeof(gpsConfig_t));

    motorProfile.mixer[11].throttle = 65536;
    TEST_ASSERT_EQUAL_UINT32(
        192u, motorProfileStorageBlob(s_blob, sizeof(s_blob)));
    motorProfileReset();
    TEST_ASSERT_EQUAL_INT32(0, motorProfile.mixer[11].throttle);
    TEST_ASSERT_TRUE(motorProfileStorageLoad(s_blob, 192u));
    TEST_ASSERT_EQUAL_INT32(65536, motorProfile.mixer[11].throttle);

    TEST_ASSERT_TRUE(paramSet("align_board_roll", 900, &applied));
    TEST_ASSERT_EQUAL_INT32(900, applied);
    TEST_ASSERT_EQUAL_UINT32(
        6u, boardAlignmentStorageBlob(s_blob, sizeof(s_blob)));
    TEST_ASSERT_EQUAL_INT16(900, (int16_t)(s_blob[0] | (s_blob[1] << 8)));
    TEST_ASSERT_TRUE(paramSet("align_board_roll", 0, NULL));
    TEST_ASSERT_TRUE(boardAlignmentStorageLoad(s_blob, 6u));
    TEST_ASSERT_TRUE(paramGet("align_board_roll", &value));
    TEST_ASSERT_EQUAL_INT32(900, value);

    TEST_ASSERT_TRUE(paramSet("align_mag", 2, NULL));
    TEST_ASSERT_TRUE(paramSet("align_mag_roll", 900, NULL));
    TEST_ASSERT_EQUAL_UINT32(
        8u, compassConfigStorageBlob(s_blob, sizeof(s_blob)));
    TEST_ASSERT_EQUAL_UINT8(2u, s_blob[0]);
    TEST_ASSERT_TRUE(paramSet("align_mag", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("align_mag_roll", 0, NULL));
    TEST_ASSERT_TRUE(compassConfigStorageLoad(s_blob, 8u));
    TEST_ASSERT_TRUE(paramGet("align_mag", &value));
    TEST_ASSERT_EQUAL_INT32(2, value);
    TEST_ASSERT_TRUE(paramGet("align_mag_roll", &value));
    TEST_ASSERT_EQUAL_INT32(900, value);

    gpsConfigReset();
    TEST_ASSERT_EQUAL_UINT8(0, gpsConfig.provider);
    TEST_ASSERT_EQUAL_UINT8(6, gpsConfig.sbasMode);
    TEST_ASSERT_EQUAL_UINT8(1, gpsConfig.autoConfig);
    TEST_ASSERT_EQUAL_UINT8(1, gpsConfig.autoBaud);
    TEST_ASSERT_EQUAL_UINT8(10, gpsConfig.ubloxNavHz);

    TEST_ASSERT_TRUE(paramSet("gps_provider", 3, NULL));
    TEST_ASSERT_TRUE(paramSet("gps_sbas_mode", 2, NULL));
    TEST_ASSERT_EQUAL_UINT32(
        16u, gpsConfigStorageBlob(s_blob, sizeof(s_blob)));
    TEST_ASSERT_EQUAL_UINT8(3u, s_blob[0]);
    TEST_ASSERT_EQUAL_UINT8(2u, s_blob[1]);
    TEST_ASSERT_TRUE(paramSet("gps_provider", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("gps_sbas_mode", 6, NULL));
    TEST_ASSERT_TRUE(gpsConfigStorageLoad(s_blob, 16u));
    TEST_ASSERT_TRUE(paramGet("gps_provider", &value));
    TEST_ASSERT_EQUAL_INT32(3, value);
    TEST_ASSERT_TRUE(paramGet("gps_sbas_mode", &value));
    TEST_ASSERT_EQUAL_INT32(2, value);

    TEST_ASSERT_NOT_NULL(alignMag);
    TEST_ASSERT_EQUAL_STRING("CW90", paramEnumValueName(alignMag, 2));
    TEST_ASSERT_NOT_NULL(provider);
    TEST_ASSERT_EQUAL_UINT16(4u, provider->count);
    TEST_ASSERT_EQUAL_STRING("FAKE", paramEnumValueName(provider, 2));
    TEST_ASSERT_EQUAL_STRING("NMEA", paramEnumValueName(provider, 3));
    TEST_ASSERT_NOT_NULL(sbas);
    TEST_ASSERT_EQUAL_STRING("NONE", paramEnumValueName(sbas, 6));
}

static void test_blob_round_trips(void)
{
    systemConfig.current_profile_index = 2;
    memcpy(systemConfig.craftName, "GYRO", 5);
    TEST_ASSERT_EQUAL_UINT32(
        20u, systemConfigStorageBlob(s_blob, sizeof(s_blob)));
    systemConfigReset();
    TEST_ASSERT_EQUAL_UINT8(0, systemConfig.current_profile_index);
    TEST_ASSERT_EQUAL_STRING("", systemConfig.craftName);
    TEST_ASSERT_TRUE(systemConfigStorageLoad(s_blob, 20u));
    TEST_ASSERT_EQUAL_UINT8(2, systemConfig.current_profile_index);
    TEST_ASSERT_EQUAL_STRING("GYRO", systemConfig.craftName);

    pidProfiles[0].bank_mc.pid[PID_PITCH].D = pidGainFromWire(100);
    pidProfilesGainsStoreToParam();
    TEST_ASSERT_EQUAL_UINT32(
        1080u, pidProfilesStorageBlob(s_blob, sizeof(s_blob)));
    pidProfilesReset();
    TEST_ASSERT_TRUE(pidProfilesStorageLoad(s_blob, 1080u));
    TEST_ASSERT_EQUAL_INT32(pidGainFromWire(100),
                            pidProfiles[0].bank_mc.pid[PID_PITCH].D);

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
        78u, controlRateProfilesStorageBlob(s_blob, sizeof(s_blob)));
    controlRateProfilesReset();
    TEST_ASSERT_TRUE(controlRateProfilesStorageLoad(s_blob, 78u));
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

    rxInputConfig.channelMap[0] = 4;
    rxInputConfig.rxrangeMin[3] = 1100;
    rxInputConfig.rxrangeMax[3] = 1900;
    TEST_ASSERT_EQUAL_UINT32(
        72u, rxInputConfigStorageBlob(s_blob, sizeof(s_blob)));
    rxInputConfigReset();
    TEST_ASSERT_EQUAL_UINT8(1, rxInputConfig.channelMap[0]);
    TEST_ASSERT_EQUAL_UINT8(4, rxInputConfig.channelMap[2]);
    TEST_ASSERT_EQUAL_UINT8(3, rxInputConfig.channelMap[3]);
    TEST_ASSERT_TRUE(rxInputConfigStorageLoad(s_blob, 72u));
    TEST_ASSERT_EQUAL_UINT8(4, rxInputConfig.channelMap[0]);
    TEST_ASSERT_EQUAL_UINT16(1100, rxInputConfig.rxrangeMin[3]);
    TEST_ASSERT_EQUAL_UINT16(1900, rxInputConfig.rxrangeMax[3]);
}

/*
 * iNav rcControlsConfig_t (fc/rc_controls.h:104-113) with the PG reset
 * template defaults from fc/rc_controls.c:80-89.  Only the two airmode fields
 * have a C1 parameter; the four deadbands stay in the block.
 */
static void test_rc_controls_defaults_and_round_trip(void)
{
    int32_t applied = 0;
    int32_t value = 0;

    TEST_ASSERT_EQUAL_UINT32(10u, sizeof(rcControlsConfig_t));
    rcControlsConfigReset();
    TEST_ASSERT_EQUAL_UINT8(2u, rcControlsConfig.deadband);
    TEST_ASSERT_EQUAL_UINT8(2u, rcControlsConfig.yaw_deadband);
    TEST_ASSERT_EQUAL_UINT8(10u, rcControlsConfig.pos_hold_deadband);
    TEST_ASSERT_EQUAL_UINT8(50u, rcControlsConfig.alt_hold_deadband);
    TEST_ASSERT_EQUAL_UINT16(50u, rcControlsConfig.mid_throttle_deadband);
    TEST_ASSERT_EQUAL_UINT8(0u, rcControlsConfig.airmodeHandlingType);
    TEST_ASSERT_EQUAL_UINT16(1150u, rcControlsConfig.airmodeThrottleThreshold);

    rcControlsConfig.deadband = 7;
    TEST_ASSERT_TRUE(paramSet("airmode_type", 2, &applied));
    TEST_ASSERT_EQUAL_INT32(2, applied);
    TEST_ASSERT_TRUE(paramSet("airmode_throttle_threshold", 1300, &applied));
    TEST_ASSERT_EQUAL_INT32(1300, applied);

    TEST_ASSERT_EQUAL_UINT32(
        10u, rcControlsConfigStorageBlob(s_blob, sizeof(s_blob)));
    TEST_ASSERT_EQUAL_UINT8(7u, s_blob[0]);
    TEST_ASSERT_EQUAL_UINT8(2u, s_blob[6]);
    TEST_ASSERT_EQUAL_UINT8(0x14, s_blob[8]); /* 1300 */
    TEST_ASSERT_EQUAL_UINT8(0x05, s_blob[9]);

    TEST_ASSERT_TRUE(paramSet("airmode_type", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("airmode_throttle_threshold", 1150, NULL));
    rcControlsConfigReset();
    TEST_ASSERT_EQUAL_UINT8(0u, rcControlsConfig.airmodeHandlingType);
    TEST_ASSERT_EQUAL_UINT16(1150u, rcControlsConfig.airmodeThrottleThreshold);
    TEST_ASSERT_TRUE(rcControlsConfigStorageLoad(s_blob, 10u));
    TEST_ASSERT_EQUAL_UINT8(7u, rcControlsConfig.deadband);
    TEST_ASSERT_EQUAL_UINT8(2u, rcControlsConfig.airmodeHandlingType);
    TEST_ASSERT_EQUAL_UINT16(1300u, rcControlsConfig.airmodeThrottleThreshold);
    TEST_ASSERT_TRUE(paramGet("airmode_type", &value));
    TEST_ASSERT_EQUAL_INT32(2, value);
    TEST_ASSERT_TRUE(paramGet("airmode_throttle_threshold", &value));
    TEST_ASSERT_EQUAL_INT32(1300, value);

    TEST_ASSERT_FALSE(rcControlsConfigStorageLoad(s_blob, 9u));
    TEST_ASSERT_EQUAL_UINT8(2u, rcControlsConfig.deadband);
    TEST_ASSERT_EQUAL_UINT8(2u, rcControlsConfig.airmodeHandlingType);
    TEST_ASSERT_EQUAL_UINT16(1300u, rcControlsConfig.airmodeThrottleThreshold);

    TEST_ASSERT_TRUE(paramSet("3d_deadband_throttle", 75, &applied));
    TEST_ASSERT_EQUAL_UINT16(75u, rcControlsConfig.mid_throttle_deadband);
    rcControlsConfigReset();
    TEST_ASSERT_EQUAL_UINT16(75u, rcControlsConfig.mid_throttle_deadband);
    TEST_ASSERT_TRUE(paramGet("3d_deadband_throttle", &value));
    TEST_ASSERT_EQUAL_INT32(75, value);
}

static void test_load_rejects_wrong_length(void)
{
    TEST_ASSERT_EQUAL_UINT32(
        20u, systemConfigStorageBlob(s_blob, sizeof(s_blob)));
    systemConfig.current_profile_index = 1;

    TEST_ASSERT_FALSE(systemConfigStorageLoad(s_blob, 19u));
    TEST_ASSERT_EQUAL_UINT8(0, systemConfig.current_profile_index);

    TEST_ASSERT_EQUAL_UINT32(24u, batteryMetersStorageBlob(s_blob,
                                                           sizeof(s_blob)));
    batteryMetersConfig.idle_power = 77;
    TEST_ASSERT_FALSE(batteryMetersStorageLoad(NULL, 24u));
    TEST_ASSERT_EQUAL_UINT16(0, batteryMetersConfig.idle_power);
}

static void test_profile_activation(void)
{
    const int32_t gainBefore = pidProfiles[0].bank_mc.pid[PID_ROLL].P;

    pgActivateProfile(2);
    TEST_ASSERT_EQUAL_UINT8(2, systemConfig.current_profile_index);
    TEST_ASSERT_EQUAL_INT32(gainBefore, pidProfiles[0].bank_mc.pid[PID_ROLL].P);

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
    pidProfiles[0].bank_mc.pid[PID_ROLL].P = 12345;
    TEST_ASSERT_EQUAL_UINT32(
        400u, mixerProfilesStorageBlob(s_blob, sizeof(s_blob)));

    TEST_ASSERT_FALSE(mixerProfilesStorageLoad(s_blob, 399u));
    TEST_ASSERT_EQUAL_INT16(0, mixerProfiles[0].ServoMixers[0].rate);
    TEST_ASSERT_EQUAL_INT8(-1, mixerProfiles[0].ServoMixers[0].conditionId);
    TEST_ASSERT_EQUAL_INT32(12345, pidProfiles[0].bank_mc.pid[PID_ROLL].P);
}

static void test_pg_compass_raw_mag_run(void)
{
    static const char *const names[6] = {
        "magzero_x", "magzero_y", "magzero_z",
        "maggain_x", "maggain_y", "maggain_z",
    };
    const pgRegistryEntry_t *compass = pgRegistryFind(40);
    uint16_t start = 0;
    uint16_t end = 0;

    TEST_ASSERT_NOT_NULL(compass);
    TEST_ASSERT_EQUAL_STRING("compass", compass->name);
    for (size_t i = 0; i < 6; ++i) {
        TEST_ASSERT_EQUAL_PTR(compass, pgRegistryFindByParam(names[i]));
    }
    TEST_ASSERT_TRUE(pgRegistryParamRange(compass, &start, &end));
    TEST_ASSERT_EQUAL_INT(6, (int)(end - start) + 1);
    TEST_ASSERT_EQUAL_UINT16(12, pgRegistrySize(compass));
}

static void test_motor_poles_owner_and_registry(void)
{
    const pgRegistryEntry_t *motorParams = pgRegistryFind(2037);
    uint16_t start = 0;
    uint16_t end = 0;
    int32_t applied = 0;
    int32_t value = 0;

    TEST_ASSERT_NOT_NULL(motorParams);
    TEST_ASSERT_EQUAL_STRING("motor_params", motorParams->name);
    TEST_ASSERT_EQUAL_PTR(motorParams, pgRegistryFindByParam("motor_poles"));
    TEST_ASSERT_TRUE(pgRegistryParamRange(motorParams, &start, &end));
    TEST_ASSERT_EQUAL_UINT16(start, end);
    TEST_ASSERT_EQUAL_UINT16(1, pgRegistrySize(motorParams));

    TEST_ASSERT_TRUE(paramGet("motor_poles", &value));
    TEST_ASSERT_EQUAL_INT32(14, value);
    TEST_ASSERT_EQUAL_UINT8(14, legacyMotorPoles());

    TEST_ASSERT_TRUE(paramSet("motor_poles", 6, &applied));
    TEST_ASSERT_EQUAL_INT32(6, applied);
    TEST_ASSERT_EQUAL_UINT8(6, legacyMotorPoles());

    TEST_ASSERT_TRUE(paramSet("motor_poles", 3, &applied));
    TEST_ASSERT_EQUAL_INT32(4, applied);
    TEST_ASSERT_EQUAL_UINT8(4, legacyMotorPoles());

    TEST_ASSERT_TRUE(paramSet("motor_poles", 256, &applied));
    TEST_ASSERT_EQUAL_INT32(255, applied);
    TEST_ASSERT_EQUAL_UINT8(255, legacyMotorPoles());

    TEST_ASSERT_TRUE(paramDefaults());
    TEST_ASSERT_EQUAL_UINT8(14, legacyMotorPoles());
}

static void test_timer_overrides_defaults_and_round_trip(void)
{
    uint8_t blob[TIMER_OVERRIDES_BLOB_SIZE];

    TEST_ASSERT_EQUAL_UINT32(7u, TIMER_OVERRIDES_BLOB_SIZE);
    TEST_ASSERT_TRUE(timerOutputModeIsValid(TIMER_OUTPUT_MODE_AUTO));
    TEST_ASSERT_TRUE(timerOutputModeIsValid(TIMER_OUTPUT_MODE_LED));
    TEST_ASSERT_FALSE(timerOutputModeIsValid(-1));
    TEST_ASSERT_FALSE(timerOutputModeIsValid((int32_t)TIMER_OUTPUT_MODE_COUNT));
    TEST_ASSERT_EQUAL_STRING("MOTORS",
                             timerOutputModeName(TIMER_OUTPUT_MODE_MOTORS));

    pgResetAll();
    for (uint8_t i = 0u; i < TIMER_OUTPUT_OVERRIDE_COUNT; ++i) {
        TEST_ASSERT_EQUAL_UINT8(TIMER_OUTPUT_MODE_AUTO,
                                timerOutputModeConfigGet(i));
    }
    TEST_ASSERT_EQUAL_UINT32(7u, timerOverridesStorageBlob(blob, sizeof(blob)));
    TEST_ASSERT_EQUAL_UINT8(0u, blob[0]);
    TEST_ASSERT_EQUAL_UINT8(0u, timerOverridesStorageBlob(blob, 6u));

    TEST_ASSERT_TRUE(timerOutputModeConfigSet(1u, TIMER_OUTPUT_MODE_MOTORS));
    TEST_ASSERT_TRUE(timerOutputModeConfigSet(3u, TIMER_OUTPUT_MODE_LED));
    TEST_ASSERT_FALSE(timerOutputModeConfigSet(
        TIMER_OUTPUT_OVERRIDE_COUNT, TIMER_OUTPUT_MODE_SERVOS));
    TEST_ASSERT_FALSE(timerOutputModeConfigSet(1u, TIMER_OUTPUT_MODE_COUNT));
    TEST_ASSERT_EQUAL_UINT8(TIMER_OUTPUT_MODE_MOTORS,
                            timerOutputModeConfigGet(1u));

    TEST_ASSERT_EQUAL_UINT32(7u, timerOverridesStorageBlob(blob, sizeof(blob)));
    TEST_ASSERT_EQUAL_UINT8(TIMER_OUTPUT_MODE_MOTORS, blob[1]);
    TEST_ASSERT_EQUAL_UINT8(TIMER_OUTPUT_MODE_LED, blob[3]);

    timerOverridesReset();
    TEST_ASSERT_EQUAL_UINT8(TIMER_OUTPUT_MODE_AUTO,
                            timerOutputModeConfigGet(1u));
    TEST_ASSERT_FALSE(timerOverridesStorageLoad(blob, 6u));
    TEST_ASSERT_EQUAL_UINT8(TIMER_OUTPUT_MODE_AUTO,
                            timerOutputModeConfigGet(1u));
    TEST_ASSERT_TRUE(timerOverridesStorageLoad(blob, sizeof(blob)));
    TEST_ASSERT_EQUAL_UINT8(TIMER_OUTPUT_MODE_MOTORS,
                            timerOutputModeConfigGet(1u));
    TEST_ASSERT_EQUAL_UINT8(TIMER_OUTPUT_MODE_LED,
                            timerOutputModeConfigGet(3u));
    TEST_ASSERT_EQUAL_UINT8(TIMER_OUTPUT_MODE_AUTO,
                            timerOutputModeConfigGet(0u));

    blob[2] = (uint8_t)TIMER_OUTPUT_MODE_COUNT;
    TEST_ASSERT_FALSE(timerOverridesStorageLoad(blob, sizeof(blob)));
    TEST_ASSERT_EQUAL_UINT8(TIMER_OUTPUT_MODE_AUTO,
                            timerOutputModeConfigGet(1u));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_factory_defaults);
    RUN_TEST(test_pg_compass_raw_mag_run);
    RUN_TEST(test_motor_poles_owner_and_registry);
    RUN_TEST(test_blob_sizes);
    RUN_TEST(test_gps_config_defaults);
    RUN_TEST(test_gps_config_live_binding_and_reset);
    RUN_TEST(test_gps_config_blob_preserves_live_fields_and_reserved);
    RUN_TEST(test_v19_blocks_round_trip);
    RUN_TEST(test_blob_round_trips);
    RUN_TEST(test_rc_controls_defaults_and_round_trip);
    RUN_TEST(test_load_rejects_wrong_length);
    RUN_TEST(test_profile_activation);
    RUN_TEST(test_bad_block_resets_only_itself);
    RUN_TEST(test_timer_overrides_defaults_and_round_trip);
    return UNITY_END();
}
