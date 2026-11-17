/*
 * P0 parameter-group state instances and block storage.
 *
 * The state definitions live here so the fifteen blocks exist before the modules
 * that consume them are ported; the extern declarations live in the owning
 * header.  modeActivationConditions is the one exception: rc_modes.c already
 * owned the activation table, so it stays there and this file only provides
 * the blob wrappers.
 *
 * Reset order and values follow the plan's factory-default table.  Every reset
 * memsets first, so struct padding is deterministic and the blob round-trips
 * byte for byte.
 */
#include "config/pg.h"

#include <stdio.h>
#include <stddef.h>
#include <string.h>

#include "config/param.h"
#include "control/control.h"
#include "control/mixer.h"
#include "control/pid.h"
#include "fc/controlrate_profile.h"
#include "fc/legacy_config.h"
#include "fc/rc_adjustments.h"
#include "fc/rc_modes.h"
#include "nav/geozone.h"
#include "osd/osd.h"
#include "sensors/battery.h"

systemConfig_t systemConfig;
pidProfile_t pidProfiles[MAX_PID_PROFILE_COUNT];
mixerProfile_t mixerProfiles[MAX_MIXER_PROFILE_COUNT];
controlRateConfig_t controlRateProfiles[MAX_CONTROL_RATE_PROFILE_COUNT];
batteryProfile_t batteryProfiles[MAX_BATTERY_PROFILE_COUNT];
batteryMetersConfig_t batteryMetersConfig;
servoParam_t servoParams[MAX_SUPPORTED_SERVOS];
adjustmentRange_t adjustmentRanges[MAX_ADJUSTMENT_RANGE_COUNT];
rxInputConfig_t rxInputConfig;
motorProfile_t motorProfile;
boardAlignment_t boardAlignment;
compassConfig_t compassConfig;
gpsConfig_t gpsConfig;
rcControlsConfig_t rcControlsConfig;
geozone_config_t geoZoneConfig;
geoZoneConfig_t geoZonesConfig[MAX_GEOZONES_IN_CONFIG];
vertexConfig_t geoZoneVertices[MAX_VERTICES_IN_CONFIG];

_Static_assert(SYSTEM_CONFIG_BLOB_SIZE == sizeof(systemConfig),
               "SYSTEM_CONFIG_BLOB_SIZE must follow systemConfig_t");
_Static_assert(MIXER_PROFILES_BLOB_SIZE == sizeof(mixerProfiles),
               "MIXER_PROFILES_BLOB_SIZE must follow mixerProfiles");
_Static_assert(PID_PROFILES_BLOB_SIZE == sizeof(pidProfiles),
               "PID_PROFILES_BLOB_SIZE must follow pidProfiles");
_Static_assert(CONTROL_RATE_PROFILES_BLOB_SIZE == sizeof(controlRateProfiles),
               "CONTROL_RATE_PROFILES_BLOB_SIZE must follow controlRateProfiles");
_Static_assert(BATTERY_PROFILES_BLOB_SIZE == sizeof(batteryProfiles),
               "BATTERY_PROFILES_BLOB_SIZE must follow batteryProfiles");
_Static_assert(BATTERY_METERS_BLOB_SIZE == sizeof(batteryMetersConfig),
               "BATTERY_METERS_BLOB_SIZE must follow batteryMetersConfig");
_Static_assert(MODE_CONDITIONS_BLOB_SIZE == sizeof(modeActivationConditions),
               "MODE_CONDITIONS_BLOB_SIZE must follow the activation table");
_Static_assert(SERVO_PARAMS_BLOB_SIZE == sizeof(servoParams),
               "SERVO_PARAMS_BLOB_SIZE must follow servoParams");
_Static_assert(ADJUSTMENT_RANGES_BLOB_SIZE == sizeof(adjustmentRanges),
               "ADJUSTMENT_RANGES_BLOB_SIZE must follow adjustmentRanges");
_Static_assert(RX_INPUT_CONFIG_BLOB_SIZE == sizeof(rxInputConfig),
               "RX_INPUT_CONFIG_BLOB_SIZE must follow rxInputConfig");
_Static_assert(MOTOR_MIXER_BLOB_SIZE == sizeof(motorProfile),
               "MOTOR_MIXER_BLOB_SIZE must follow motorProfile");
_Static_assert(BOARD_ALIGNMENT_BLOB_SIZE == sizeof(boardAlignment),
               "BOARD_ALIGNMENT_BLOB_SIZE must follow boardAlignment");
_Static_assert(COMPASS_CONFIG_BLOB_SIZE == sizeof(compassConfig),
               "COMPASS_CONFIG_BLOB_SIZE must follow compassConfig");
_Static_assert(GPS_CONFIG_BLOB_SIZE == sizeof(gpsConfig),
               "GPS_CONFIG_BLOB_SIZE must follow gpsConfig");
_Static_assert(RC_CONTROLS_CONFIG_BLOB_SIZE == sizeof(rcControlsConfig),
               "RC_CONTROLS_CONFIG_BLOB_SIZE must follow rcControlsConfig");
_Static_assert(MAX_ADJUSTMENT_RANGE_COUNT == MSP_LEGACY_ADJUSTMENT_RANGE_COUNT,
               "the legacy adjustment block seeds one range per PG slot");

/* pidProfile_t term order: P, I, D, FF, matching pidTerms_t. */
enum { PID_TERM_P = 0, PID_TERM_I, PID_TERM_D, PID_TERM_FF };

/*
 * iNav settings.yaml 1960-2160: the mc_* and fw_* rows are the CLI/MSP face of
 * pidProfile_t.bank_mc/bank_fw.  bank selects the bank, axis/term the
 * pidIndex_e item and pidTerms_t field.  fw_p_level/fw_i_level/fw_d_level are
 * the PID_LEVEL item of bank_fw, not a separate controller.
 */
typedef struct {
    const char *name;
    uint8_t     bank; /* 0 = bank_mc, 1 = bank_fw */
    uint8_t     axis;
    uint8_t     term;
} pidGainParam_t;

static const pidGainParam_t s_pidGainParams[] = {
    {"mc_p_pitch", 0, PID_PITCH, PID_TERM_P},
    {"mc_i_pitch", 0, PID_PITCH, PID_TERM_I},
    {"mc_d_pitch", 0, PID_PITCH, PID_TERM_D},
    {"mc_cd_pitch", 0, PID_PITCH, PID_TERM_FF},
    {"mc_p_roll", 0, PID_ROLL, PID_TERM_P},
    {"mc_i_roll", 0, PID_ROLL, PID_TERM_I},
    {"mc_d_roll", 0, PID_ROLL, PID_TERM_D},
    {"mc_cd_roll", 0, PID_ROLL, PID_TERM_FF},
    {"mc_p_yaw", 0, PID_YAW, PID_TERM_P},
    {"mc_i_yaw", 0, PID_YAW, PID_TERM_I},
    {"mc_d_yaw", 0, PID_YAW, PID_TERM_D},
    {"mc_cd_yaw", 0, PID_YAW, PID_TERM_FF},
    {"mc_p_level", 0, PID_LEVEL, PID_TERM_P},
    {"mc_i_level", 0, PID_LEVEL, PID_TERM_I},
    {"mc_d_level", 0, PID_LEVEL, PID_TERM_D},
    {"fw_p_pitch", 1, PID_PITCH, PID_TERM_P},
    {"fw_i_pitch", 1, PID_PITCH, PID_TERM_I},
    {"fw_d_pitch", 1, PID_PITCH, PID_TERM_D},
    {"fw_ff_pitch", 1, PID_PITCH, PID_TERM_FF},
    {"fw_p_roll", 1, PID_ROLL, PID_TERM_P},
    {"fw_i_roll", 1, PID_ROLL, PID_TERM_I},
    {"fw_d_roll", 1, PID_ROLL, PID_TERM_D},
    {"fw_ff_roll", 1, PID_ROLL, PID_TERM_FF},
    {"fw_p_yaw", 1, PID_YAW, PID_TERM_P},
    {"fw_i_yaw", 1, PID_YAW, PID_TERM_I},
    {"fw_d_yaw", 1, PID_YAW, PID_TERM_D},
    {"fw_ff_yaw", 1, PID_YAW, PID_TERM_FF},
    {"fw_p_level", 1, PID_LEVEL, PID_TERM_P},
    {"fw_i_level", 1, PID_LEVEL, PID_TERM_I},
    {"fw_d_level", 1, PID_LEVEL, PID_TERM_D},
};

static int32_t paramOrDefault(const char *name, int32_t fallback)
{
    int32_t value = fallback;

    (void)paramGet(name, &value);
    return value;
}

void systemConfigReset(void)
{
    memset(&systemConfig, 0, sizeof(systemConfig));
}

static void pidProfileSetDefaults(pidProfile_t *profile)
{
    memset(profile, 0, sizeof(*profile));

    /* iNav flight/pid.c:184-250 PG_RESET_TEMPLATE, settings.yaml values. */
    profile->bank_mc.pid[PID_ROLL] =
        (pidTerms_t){pidGainFromWire(40), pidGainFromWire(30),
                     pidGainFromWire(23), pidGainFromWire(60)};
    profile->bank_mc.pid[PID_PITCH] =
        (pidTerms_t){pidGainFromWire(40), pidGainFromWire(30),
                     pidGainFromWire(23), pidGainFromWire(60)};
    profile->bank_mc.pid[PID_YAW] =
        (pidTerms_t){pidGainFromWire(85), pidGainFromWire(45),
                     pidGainFromWire(0), pidGainFromWire(60)};
    profile->bank_mc.pid[PID_LEVEL] =
        (pidTerms_t){pidGainFromWire(20), pidGainFromWire(15),
                     pidGainFromWire(75), pidGainFromWire(0)};
    profile->bank_mc.pid[PID_HEADING] =
        (pidTerms_t){pidGainFromWire(60), 0, 0, 0};
    profile->bank_mc.pid[PID_POS_XY] =
        (pidTerms_t){pidGainFromWire(65), 0, 0, 0};
    profile->bank_mc.pid[PID_VEL_XY] =
        (pidTerms_t){pidGainFromWire(40), pidGainFromWire(15),
                     pidGainFromWire(100), pidGainFromWire(40)};
    profile->bank_mc.pid[PID_POS_Z] =
        (pidTerms_t){pidGainFromWire(50), 0, 0, 0};
    profile->bank_mc.pid[PID_VEL_Z] =
        (pidTerms_t){pidGainFromWire(100), pidGainFromWire(50),
                     pidGainFromWire(10), 0};

    profile->bank_fw.pid[PID_ROLL] =
        (pidTerms_t){pidGainFromWire(5), pidGainFromWire(7),
                     pidGainFromWire(0), pidGainFromWire(50)};
    profile->bank_fw.pid[PID_PITCH] =
        (pidTerms_t){pidGainFromWire(5), pidGainFromWire(7),
                     pidGainFromWire(0), pidGainFromWire(50)};
    profile->bank_fw.pid[PID_YAW] =
        (pidTerms_t){pidGainFromWire(6), pidGainFromWire(10),
                     pidGainFromWire(0), pidGainFromWire(60)};
    profile->bank_fw.pid[PID_LEVEL] =
        (pidTerms_t){pidGainFromWire(20), pidGainFromWire(5),
                     pidGainFromWire(75), pidGainFromWire(0)};
    profile->bank_fw.pid[PID_HEADING] =
        (pidTerms_t){pidGainFromWire(60), 0, 0, 0};
    profile->bank_fw.pid[PID_POS_Z] =
        (pidTerms_t){pidGainFromWire(40), pidGainFromWire(5),
                     pidGainFromWire(10), 0};
    profile->bank_fw.pid[PID_POS_XY] =
        (pidTerms_t){pidGainFromWire(75), pidGainFromWire(5),
                     pidGainFromWire(8), 0};
    profile->bank_fw.pid[PID_POS_HEADING] =
        (pidTerms_t){pidGainFromWire(30), pidGainFromWire(2), 0, 0};

    profile->max_angle_inclination[0] = 450;
    profile->max_angle_inclination[1] = 450;
    profile->fixedWingReferenceAirspeed = 1500;
    profile->pidControllerType = PID_TYPE_AUTO;
}

static uint8_t pidActiveProfileIndex(void)
{
    uint8_t index = systemConfig.current_profile_index;

    return index < MAX_PID_PROFILE_COUNT ? index : 0;
}

/* mc_* and fw_* parameters -> active profile's bank (iNav PG 14 settings). */
void pidProfilesSyncGainsFromParams(void)
{
    pidProfile_t *profile = &pidProfiles[pidActiveProfileIndex()];
    int32_t value;

    for (size_t i = 0; i < sizeof(s_pidGainParams) / sizeof(s_pidGainParams[0]);
         ++i) {
        pidBank_t *bank = s_pidGainParams[i].bank ? &profile->bank_fw
                                                  : &profile->bank_mc;

        if (!paramGet(s_pidGainParams[i].name, &value)) {
            continue;
        }
        *pidBankTerm(bank, s_pidGainParams[i].axis,
                          s_pidGainParams[i].term) =
            pidGainFromWire((uint8_t)value);
    }
    if (paramGet("fw_reference_airspeed", &value)) {
        profile->fixedWingReferenceAirspeed = (int16_t)value;
    }
}

/* Active profile's bank -> the mc_* and fw_* parameters. */
void pidProfilesGainsStoreToParam(void)
{
    const pidProfile_t *profile = &pidProfiles[pidActiveProfileIndex()];

    for (size_t i = 0; i < sizeof(s_pidGainParams) / sizeof(s_pidGainParams[0]);
         ++i) {
        const pidBank_t *bank = s_pidGainParams[i].bank ? &profile->bank_fw
                                                        : &profile->bank_mc;
        q16_t gain = *pidBankTermConst(bank, s_pidGainParams[i].axis,
                                s_pidGainParams[i].term);

        (void)paramSetFromStorage(s_pidGainParams[i].name,
                                  (int32_t)pidGainToWire(gain));
    }
    (void)paramSetFromStorage("fw_reference_airspeed",
                              profile->fixedWingReferenceAirspeed);
}

/*
 * pid_type is a C1 parameter and the active profile's pidControllerType is its
 * projection, like rcControlsConfig.airmodeHandlingType.
 */
void pidProfilesSyncControllerTypeFromParam(void)
{
    int32_t value = PID_TYPE_AUTO;

    (void)paramGet("pid_type", &value);
    pidProfiles[pidActiveProfileIndex()].pidControllerType = (uint8_t)value;
}

void pidProfilesControllerTypeStoreToParam(void)
{
    (void)paramSetFromStorage(
        "pid_type", pidProfiles[pidActiveProfileIndex()].pidControllerType);
}

void pidProfilesMigrateControllerType(void)
{
    for (uint8_t i = 0; i < MAX_PID_PROFILE_COUNT; i++) {
        pidProfiles[i].pidControllerType = PID_TYPE_AUTO;
    }
}

/*
 * max_angle_inclination_rll/pit are the iNav 8.0 setting names
 * (settings.yaml:2140-2146) and the C1 parameters are authoritative; the
 * active profile's max_angle_inclination[] is their projection, the same
 * split pid_type uses for pidControllerType.
 */
void pidProfilesSyncLimitsFromParams(void)
{
    pidProfile_t *profile = &pidProfiles[pidActiveProfileIndex()];
    int32_t value;

    if (paramGet("max_angle_inclination_rll", &value)) {
        profile->max_angle_inclination[0] = (int16_t)value;
    }
    if (paramGet("max_angle_inclination_pit", &value)) {
        profile->max_angle_inclination[1] = (int16_t)value;
    }
}

void pidProfilesLimitsStoreToParam(void)
{
    const pidProfile_t *profile = &pidProfiles[pidActiveProfileIndex()];

    (void)paramSetFromStorage("max_angle_inclination_rll",
                              profile->max_angle_inclination[0]);
    (void)paramSetFromStorage("max_angle_inclination_pit",
                              profile->max_angle_inclination[1]);
}

void pidProfilesReset(void)
{
    for (uint8_t i = 0; i < MAX_PID_PROFILE_COUNT; i++) {
        pidProfileSetDefaults(&pidProfiles[i]);
    }
    pidProfilesControllerTypeStoreToParam();
    pidProfilesLimitsStoreToParam();
    pidProfilesGainsStoreToParam();
}

void pidProfileResetActive(uint8_t index)
{
    if (index >= MAX_PID_PROFILE_COUNT) {
        return;
    }
    pidProfileSetDefaults(&pidProfiles[index]);
    if (index == pidActiveProfileIndex()) {
        pidProfilesControllerTypeStoreToParam();
        pidProfilesLimitsStoreToParam();
        pidProfilesGainsStoreToParam();
    }
}

/*
 * iNav Reset_servoMixers() leaves the rule table empty: the operator must
 * provision a mixer for the airframe before any servo output is driven.  Only
 * the profile metadata is a factory value; both profiles carry zero rules with
 * conditionId -1 ("condition always true") in every slot.
 */
static void resetMixerFactory(void)
{
    mixerProfile_t *primary = &mixerProfiles[0];

    memset(mixerProfiles, 0, sizeof(mixerProfiles));

    primary->mixer_config.platformType = PLATFORM_AIRPLANE;
    primary->mixer_config.appliedMixerPreset = 0xFFFF; /* iNav default -1 */

    for (uint8_t profile = 0; profile < MAX_MIXER_PROFILE_COUNT; profile++) {
        for (uint8_t i = 0; i < MAX_SERVO_RULES; i++) {
            mixerProfiles[profile].ServoMixers[i].conditionId = -1;
        }
    }
}

void mixerProfilesReset(void)
{
    resetMixerFactory();
}

void controlRateProfilesReset(void)
{
    for (uint8_t i = 0; i < MAX_CONTROL_RATE_PROFILE_COUNT; i++) {
        memset(&controlRateProfiles[i], 0, sizeof(controlRateProfiles[i]));

        /* iNav settings.yaml default_value, lines 1273..1372. */
        controlRateProfiles[i].throttle.rcMid8 = 50;
        controlRateProfiles[i].throttle.rcExpo8 = 0;
        controlRateProfiles[i].throttle.dynPID = 0;
        controlRateProfiles[i].throttle.dynPID_on_YAW = false;
        controlRateProfiles[i].throttle.pa_breakpoint = 1500;
        controlRateProfiles[i].throttle.fixedWingTauMs = 1500;

        controlRateProfiles[i].stabilized.rcExpo8 = 70;
        controlRateProfiles[i].stabilized.rcYawExpo8 = 20;
        controlRateProfiles[i].stabilized.rates[0] = 20;
        controlRateProfiles[i].stabilized.rates[1] = 20;
        controlRateProfiles[i].stabilized.rates[2] = 20;

        controlRateProfiles[i].manual.rcExpo8 = 35;
        controlRateProfiles[i].manual.rcYawExpo8 = 20;
        controlRateProfiles[i].manual.rates[0] = 100;
        controlRateProfiles[i].manual.rates[1] = 100;
        controlRateProfiles[i].manual.rates[2] = 100;

        controlRateProfiles[i].misc.fpvCamAngleDegrees = 0;

        controlRateProfiles[i].rateDynamics.sensitivityCenter = 100;
        controlRateProfiles[i].rateDynamics.sensitivityEnd = 100;
        controlRateProfiles[i].rateDynamics.correctionCenter = 10;
        controlRateProfiles[i].rateDynamics.correctionEnd = 10;
        controlRateProfiles[i].rateDynamics.weightCenter = 0;
        controlRateProfiles[i].rateDynamics.weightEnd = 0;
    }
}

/*
 * v16 -> v17 migration only: carry the persisted MSP_RC_TUNING scalars into
 * profile 0.  Never call this on a factory-default device, where the iNav
 * defaults (rc_expo 70, rc_yaw_expo 20) must win.  A stored rate of 0 becomes
 * iNav's 20 (200 dps) because 0 would clamp the stabilized rate command to
 * zero.
 */
void controlRateProfilesImportLegacy(void)
{
    const mspLegacyConfig_t *legacy = mspLegacyConfigConst();

    if (legacy == NULL) {
        return;
    }

    controlRateProfiles[0].throttle.rcMid8 = legacy->throttleRcMid8;
    controlRateProfiles[0].throttle.rcExpo8 = legacy->throttleRcExpo8;
    controlRateProfiles[0].throttle.dynPID = legacy->throttleDynPid;
    controlRateProfiles[0].throttle.pa_breakpoint =
        legacy->throttlePaBreakpoint;
    controlRateProfiles[0].stabilized.rcExpo8 = legacy->rcExpo8;
    controlRateProfiles[0].stabilized.rcYawExpo8 = legacy->rcYawExpo8;
    for (uint8_t i = 0; i < 3; i++) {
        controlRateProfiles[0].stabilized.rates[i] =
            legacy->rates[i] == 0 ? 20 : legacy->rates[i];
    }
}

void batteryProfilesReset(void)
{
    int32_t value = paramOrDefault("battery_capacity", 0);
    int32_t warning = paramOrDefault("battery_capacity_warning", 0);
    int32_t critical = paramOrDefault("battery_capacity_critical", 0);
    int32_t unit = paramOrDefault("battery_capacity_unit", 0);

    for (uint8_t i = 0; i < MAX_BATTERY_PROFILE_COUNT; i++) {
        memset(&batteryProfiles[i], 0, sizeof(batteryProfiles[i]));

        batteryProfiles[i].capacity.value = (uint32_t)value;
        batteryProfiles[i].capacity.warning = (uint32_t)warning;
        batteryProfiles[i].capacity.critical = (uint32_t)critical;
        batteryProfiles[i].capacity.unit = (uint8_t)unit;
        batteryProfiles[i].controlRateProfile = 0;

        /* settings.yaml:1033,1038,1052 -- never memset 0: scale 0 would pin
         * the stabilized throttle input at its minimum. */
        batteryProfiles[i].motor.throttleScale = 1.0f;
        batteryProfiles[i].motor.throttleIdle = 15.0f;
        batteryProfiles[i].failsafe_throttle = 1000;
    }
}

void batteryMetersReset(void)
{
    memset(&batteryMetersConfig, 0, sizeof(batteryMetersConfig));
}

void modeConditionsReset(void)
{
    rcModesResetConditions();
}

void servoParamsReset(void)
{
    int32_t minUs = paramOrDefault("pwm_min_us", 1000);
    int32_t maxUs = paramOrDefault("pwm_max_us", 2000);

    for (uint8_t i = 0; i < MAX_SUPPORTED_SERVOS; i++) {
        memset(&servoParams[i], 0, sizeof(servoParams[i]));
        servoParams[i].min = (int16_t)minUs;
        servoParams[i].max = (int16_t)maxUs;
        servoParams[i].middle = 1500;
        servoParams[i].rate = 100;
    }
}

void adjustmentRangesReset(void)
{
    const mspLegacyConfig_t *legacy = mspLegacyConfigConst();

    memset(adjustmentRanges, 0, sizeof(adjustmentRanges));
    if (legacy == NULL) {
        return;
    }

    for (uint8_t i = 0; i < MAX_ADJUSTMENT_RANGE_COUNT; i++) {
        adjustmentRanges[i].adjustmentConfigIndex =
            legacy->adjustments[i].adjustmentIndex;
        adjustmentRanges[i].auxChannelIndex =
            legacy->adjustments[i].auxChannelIndex;
        adjustmentRanges[i].range_startStep = legacy->adjustments[i].startStep;
        adjustmentRanges[i].range_endStep = legacy->adjustments[i].endStep;
        adjustmentRanges[i].adjustmentFunction =
            legacy->adjustments[i].adjustmentFunction;
        adjustmentRanges[i].auxSwitchChannelIndex =
            legacy->adjustments[i].auxSwitchChannelIndex;
    }
}

void rxInputConfigReset(void)
{
    memset(&rxInputConfig, 0, sizeof(rxInputConfig));

    for (uint8_t i = 0; i < RX_MAP_COUNT; i++) {
        rxInputConfig.channelMap[i] = (uint8_t)(i + 1u);
    }
    for (uint8_t i = 0; i < RX_RANGE_CHANNEL_COUNT; i++) {
        rxInputConfig.rxrangeMin[i] = 1000u;
        rxInputConfig.rxrangeMax[i] = 2000u;
    }
}

const rxInputConfig_t *rxInputConfigGet(void)
{
    return &rxInputConfig;
}

/*
 * The four v19 blocks below are hand-written rather than DEFINE_PG_BLOCK:
 * board_alignment, compass_config and gps_config duplicate parameter values,
 * and the parameters are authoritative.  Reset installs the literal parameter
 * defaults (it may run before paramInit()); StorageBlob copies the live
 * parameter values into the block before the memcpy; StorageLoad memcpys in
 * and then pushes each field through paramSetFromStorage().
 */
void motorProfileReset(void)
{
    memset(&motorProfile, 0, sizeof(motorProfile));
}

size_t motorProfileStorageBlob(uint8_t *out, size_t capacity)
{
    if (out == NULL || capacity < MOTOR_MIXER_BLOB_SIZE) {
        return 0;
    }
    memcpy(out, &motorProfile, MOTOR_MIXER_BLOB_SIZE);
    return MOTOR_MIXER_BLOB_SIZE;
}

bool motorProfileStorageLoad(const uint8_t *in, size_t length)
{
    if (in == NULL || length != MOTOR_MIXER_BLOB_SIZE) {
        motorProfileReset();
        return false;
    }
    memcpy(&motorProfile, in, MOTOR_MIXER_BLOB_SIZE);
    return true;
}

void boardAlignmentReset(void)
{
    memset(&boardAlignment, 0, sizeof(boardAlignment));
}

size_t boardAlignmentStorageBlob(uint8_t *out, size_t capacity)
{
    if (out == NULL || capacity < BOARD_ALIGNMENT_BLOB_SIZE) {
        return 0;
    }
    boardAlignment.rollDeciDegrees =
        (int16_t)paramOrDefault("align_board_roll", 0);
    boardAlignment.pitchDeciDegrees =
        (int16_t)paramOrDefault("align_board_pitch", 0);
    boardAlignment.yawDeciDegrees =
        (int16_t)paramOrDefault("align_board_yaw", 0);
    memcpy(out, &boardAlignment, BOARD_ALIGNMENT_BLOB_SIZE);
    return BOARD_ALIGNMENT_BLOB_SIZE;
}

bool boardAlignmentStorageLoad(const uint8_t *in, size_t length)
{
    if (in == NULL || length != BOARD_ALIGNMENT_BLOB_SIZE) {
        boardAlignmentReset();
        return false;
    }
    memcpy(&boardAlignment, in, BOARD_ALIGNMENT_BLOB_SIZE);
    (void)paramSetFromStorage("align_board_roll",
                              boardAlignment.rollDeciDegrees);
    (void)paramSetFromStorage("align_board_pitch",
                              boardAlignment.pitchDeciDegrees);
    (void)paramSetFromStorage("align_board_yaw",
                              boardAlignment.yawDeciDegrees);
    return true;
}

void compassConfigReset(void)
{
    memset(&compassConfig, 0, sizeof(compassConfig));
}

size_t compassConfigStorageBlob(uint8_t *out, size_t capacity)
{
    if (out == NULL || capacity < COMPASS_CONFIG_BLOB_SIZE) {
        return 0;
    }
    compassConfig.alignMag = (uint8_t)paramOrDefault("align_mag", 0);
    compassConfig.rollDeciDegrees =
        (int16_t)paramOrDefault("align_mag_roll", 0);
    compassConfig.pitchDeciDegrees =
        (int16_t)paramOrDefault("align_mag_pitch", 0);
    compassConfig.yawDeciDegrees =
        (int16_t)paramOrDefault("align_mag_yaw", 0);
    memcpy(out, &compassConfig, COMPASS_CONFIG_BLOB_SIZE);
    return COMPASS_CONFIG_BLOB_SIZE;
}

bool compassConfigStorageLoad(const uint8_t *in, size_t length)
{
    if (in == NULL || length != COMPASS_CONFIG_BLOB_SIZE) {
        compassConfigReset();
        return false;
    }
    memcpy(&compassConfig, in, COMPASS_CONFIG_BLOB_SIZE);
    (void)paramSetFromStorage("align_mag", compassConfig.alignMag);
    (void)paramSetFromStorage("align_mag_roll",
                              compassConfig.rollDeciDegrees);
    (void)paramSetFromStorage("align_mag_pitch",
                              compassConfig.pitchDeciDegrees);
    (void)paramSetFromStorage("align_mag_yaw",
                              compassConfig.yawDeciDegrees);
    return true;
}

static const gpsConfig_t s_gpsConfigDefaults = {
    .provider = 0,      /* UBLOX */
    .sbasMode = 6,      /* NONE */
    .autoConfig = 1,
    .autoBaud = 1,
    .dynModel = 3,      /* AIR_2G */
    .ubloxGalileo = 0,
    .ubloxBeidou = 0,
    .ubloxGlonass = 0,
    .gpsMinSats = 6,
    .ubloxNavHz = 10,
    .autoBaudMax = 5,   /* 230400 */
};

void gpsConfigReset(void)
{
    gpsConfig = s_gpsConfigDefaults;
}

void gpsConfigResetToDefaults(void)
{
    gpsConfigReset();
    (void)paramSetFromStorage("gps_provider", s_gpsConfigDefaults.provider);
    (void)paramSetFromStorage("gps_sbas_mode", s_gpsConfigDefaults.sbasMode);
    (void)paramSetFromStorage("gps_auto_config", s_gpsConfigDefaults.autoConfig);
    (void)paramSetFromStorage("gps_auto_baud", s_gpsConfigDefaults.autoBaud);
    (void)paramSetFromStorage("gps_dyn_model", s_gpsConfigDefaults.dynModel);
    (void)paramSetFromStorage("gps_ublox_use_galileo",
                              s_gpsConfigDefaults.ubloxGalileo);
    (void)paramSetFromStorage("gps_ublox_use_beidou",
                              s_gpsConfigDefaults.ubloxBeidou);
    (void)paramSetFromStorage("gps_ublox_use_glonass",
                              s_gpsConfigDefaults.ubloxGlonass);
    (void)paramSetFromStorage("gps_min_sats", s_gpsConfigDefaults.gpsMinSats);
    (void)paramSetFromStorage("gps_ublox_nav_hz", s_gpsConfigDefaults.ubloxNavHz);
    (void)paramSetFromStorage("gps_auto_baud_max_supported",
                              s_gpsConfigDefaults.autoBaudMax);
}

size_t gpsConfigStorageBlob(uint8_t *out, size_t capacity)
{
    if (out == NULL || capacity < GPS_CONFIG_BLOB_SIZE) {
        return 0;
    }
    memset(&gpsConfig, 0, sizeof(gpsConfig));   /* reserved bytes stay zero */
    gpsConfig.provider = (uint8_t)paramOrDefault("gps_provider", 0);
    gpsConfig.sbasMode = (uint8_t)paramOrDefault("gps_sbas_mode", 6);
    gpsConfig.autoConfig = (uint8_t)paramOrDefault("gps_auto_config", 1);
    gpsConfig.autoBaud = (uint8_t)paramOrDefault("gps_auto_baud", 1);
    gpsConfig.dynModel = (uint8_t)paramOrDefault("gps_dyn_model", 3);
    gpsConfig.ubloxGalileo =
        (uint8_t)paramOrDefault("gps_ublox_use_galileo", 0);
    gpsConfig.ubloxBeidou =
        (uint8_t)paramOrDefault("gps_ublox_use_beidou", 0);
    gpsConfig.ubloxGlonass =
        (uint8_t)paramOrDefault("gps_ublox_use_glonass", 0);
    gpsConfig.gpsMinSats = (uint8_t)paramOrDefault("gps_min_sats", 6);
    gpsConfig.ubloxNavHz = (uint8_t)paramOrDefault("gps_ublox_nav_hz", 10);
    gpsConfig.autoBaudMax =
        (uint8_t)paramOrDefault("gps_auto_baud_max_supported", 5);
    memcpy(out, &gpsConfig, GPS_CONFIG_BLOB_SIZE);
    return GPS_CONFIG_BLOB_SIZE;
}

bool gpsConfigStorageLoad(const uint8_t *in, size_t length)
{
    if (in == NULL || length != GPS_CONFIG_BLOB_SIZE) {
        gpsConfigReset();
        return false;
    }
    memcpy(&gpsConfig, in, GPS_CONFIG_BLOB_SIZE);
    (void)paramSetFromStorage("gps_provider", gpsConfig.provider);
    (void)paramSetFromStorage("gps_sbas_mode", gpsConfig.sbasMode);
    (void)paramSetFromStorage("gps_auto_config", gpsConfig.autoConfig);
    (void)paramSetFromStorage("gps_auto_baud", gpsConfig.autoBaud);
    (void)paramSetFromStorage("gps_dyn_model", gpsConfig.dynModel);
    (void)paramSetFromStorage("gps_ublox_use_galileo",
                              gpsConfig.ubloxGalileo);
    (void)paramSetFromStorage("gps_ublox_use_beidou", gpsConfig.ubloxBeidou);
    (void)paramSetFromStorage("gps_ublox_use_glonass",
                              gpsConfig.ubloxGlonass);
    (void)paramSetFromStorage("gps_min_sats", gpsConfig.gpsMinSats);
    (void)paramSetFromStorage("gps_ublox_nav_hz", gpsConfig.ubloxNavHz);
    (void)paramSetFromStorage("gps_auto_baud_max_supported",
                              gpsConfig.autoBaudMax);
    return true;
}

/*
 * iNav PG_RESET_TEMPLATE defaults, fc/rc_controls.c:80-89 and
 * settings.yaml:1917-1941 (deadband 2, yaw_deadband 2, pos_hold_deadband 10,
 * alt_hold_deadband 50, 3d_deadband_throttle 50, airmode STICK_CENTER/1150).
 * The two airmode fields follow their parameters, which are the single owner.
 */
void rcControlsConfigReset(void)
{
    memset(&rcControlsConfig, 0, sizeof(rcControlsConfig));
    rcControlsConfig.deadband = 2;
    rcControlsConfig.yaw_deadband = 2;
    rcControlsConfig.pos_hold_deadband = 10;
    rcControlsConfig.alt_hold_deadband = 50;
    rcControlsConfig.mid_throttle_deadband = 50;
    rcControlsConfig.airmodeHandlingType =
        (uint8_t)paramOrDefault("airmode_type", 0);
    rcControlsConfig.airmodeThrottleThreshold =
        (uint16_t)paramOrDefault("airmode_throttle_threshold", 1150);
}

size_t rcControlsConfigStorageBlob(uint8_t *out, size_t capacity)
{
    if (out == NULL || capacity < RC_CONTROLS_CONFIG_BLOB_SIZE) {
        return 0;
    }
    rcControlsConfig.airmodeHandlingType =
        (uint8_t)paramOrDefault("airmode_type", 0);
    rcControlsConfig.airmodeThrottleThreshold =
        (uint16_t)paramOrDefault("airmode_throttle_threshold", 1150);
    memcpy(out, &rcControlsConfig, RC_CONTROLS_CONFIG_BLOB_SIZE);
    return RC_CONTROLS_CONFIG_BLOB_SIZE;
}

bool rcControlsConfigStorageLoad(const uint8_t *in, size_t length)
{
    if (in == NULL || length != RC_CONTROLS_CONFIG_BLOB_SIZE) {
        rcControlsConfigReset();
        return false;
    }
    memcpy(&rcControlsConfig, in, RC_CONTROLS_CONFIG_BLOB_SIZE);
    (void)paramSetFromStorage("airmode_type",
                              rcControlsConfig.airmodeHandlingType);
    (void)paramSetFromStorage("airmode_throttle_threshold",
                              rcControlsConfig.airmodeThrottleThreshold);
    return true;
}

/*
 * iNav 8.0.0 geozone reset templates (navigation_geozone.c:122-167).  The
 * official geoZonesConfig template names the two fields crosswise
 * (shape = GEOZONE_TYPE_EXCLUSIVE, type = GEOZONE_SHAPE_CIRCULAR); both
 * constants are zero, so the stored values are 0 either way.
 */
void geoZoneConfigReset(void)
{
    memset(&geoZoneConfig, 0, sizeof(geoZoneConfig));
    geoZoneConfig.fenceDetectionDistance = 50000;
    geoZoneConfig.avoidAltitudeRange = 5000;
    geoZoneConfig.safeAltitudeDistance = 1000;
    geoZoneConfig.nearestSafeHomeAsInclusivZone = false;
    geoZoneConfig.copterFenceStopDistance = 15000;
    geoZoneConfig.noWayHomeAction = NO_WAY_HOME_ACTION_RTH;
}

void geoZonesConfigReset(void)
{
    for (uint8_t i = 0; i < MAX_GEOZONES_IN_CONFIG; i++) {
        memset(&geoZonesConfig[i], 0, sizeof(geoZonesConfig[i]));
        geoZonesConfig[i].shape = GEOZONE_TYPE_EXCLUSIVE;
        geoZonesConfig[i].type = GEOZONE_SHAPE_CIRCULAR;
        geoZonesConfig[i].minAltitude = 0;
        geoZonesConfig[i].maxAltitude = 0;
        geoZonesConfig[i].isSealevelRef = false;
        geoZonesConfig[i].fenceAction = GEOFENCE_ACTION_NONE;
        geoZonesConfig[i].vertexCount = 0;
    }
}

void geoZoneVerticesReset(void)
{
    for (uint8_t i = 0; i < MAX_VERTICES_IN_CONFIG; i++) {
        memset(&geoZoneVertices[i], 0, sizeof(geoZoneVertices[i]));
        geoZoneVertices[i].zoneId = -1;
        geoZoneVertices[i].idx = 0;
        geoZoneVertices[i].lat = 0;
        geoZoneVertices[i].lon = 0;
    }
}

#define DEFINE_PG_BLOCK(name, instance, blobSize)                            \
    size_t name##StorageBlob(uint8_t *out, size_t capacity)                  \
    {                                                                        \
        if (out == NULL || capacity < (blobSize)) {                          \
            return 0;                                                        \
        }                                                                    \
        memcpy(out, &(instance), (blobSize));                                \
        return (blobSize);                                                   \
    }                                                                        \
                                                                             \
    bool name##StorageLoad(const uint8_t *in, size_t length)                 \
    {                                                                        \
        if (in == NULL || length != (blobSize)) {                            \
            name##Reset();                                                   \
            return false;                                                    \
        }                                                                    \
        memcpy(&(instance), in, (blobSize));                                 \
        return true;                                                         \
    }

DEFINE_PG_BLOCK(systemConfig, systemConfig, SYSTEM_CONFIG_BLOB_SIZE)
DEFINE_PG_BLOCK(mixerProfiles, mixerProfiles, MIXER_PROFILES_BLOB_SIZE)
size_t pidProfilesStorageBlob(uint8_t *out, size_t capacity)
{
    if (out == NULL || capacity < PID_PROFILES_BLOB_SIZE) {
        return 0;
    }
    pidProfilesSyncControllerTypeFromParam();
    pidProfilesSyncLimitsFromParams();
    pidProfilesSyncGainsFromParams();
    memcpy(out, pidProfiles, PID_PROFILES_BLOB_SIZE);
    return PID_PROFILES_BLOB_SIZE;
}

bool pidProfilesStorageLoad(const uint8_t *in, size_t length)
{
    if (in == NULL || length != PID_PROFILES_BLOB_SIZE) {
        pidProfilesReset();
        return false;
    }
    memcpy(pidProfiles, in, PID_PROFILES_BLOB_SIZE);
    pidProfilesLimitsStoreToParam();
    pidProfilesGainsStoreToParam();
    pidProfilesControllerTypeStoreToParam();
    return true;
}

/*
 * PG 14 changed width in storage v26 (task 5.4): the v25 record was three
 * 56-byte profiles with pid[3][4], max_angle_inclination[2],
 * fixedWingReferenceAirspeed and pidControllerType.  Those gains were the
 * multicopter bank, so they migrate into bank_mc; bank_fw and the navigation
 * PID items did not exist and take their factory values.
 */
#define PID_PROFILE_V25_SIZE 56u

typedef struct {
    int32_t pid[3][4];
    int16_t max_angle_inclination[2];
    int16_t fixedWingReferenceAirspeed;
    uint8_t pidControllerType;
    uint8_t padding;
} pidProfileV25_t;

_Static_assert(sizeof(pidProfileV25_t) == PID_PROFILE_V25_SIZE,
               "the v25 pidProfile_t wire width must stay 56 bytes");

bool pidProfilesStorageLoadV25(const uint8_t *in, size_t length)
{
    if (in == NULL || length != PID_PROFILES_V25_BLOB_SIZE) {
        return false;
    }

    for (uint8_t i = 0; i < MAX_PID_PROFILE_COUNT; i++) {
        pidProfileV25_t legacy;
        pidProfile_t *profile = &pidProfiles[i];

        memcpy(&legacy, in + (size_t)i * PID_PROFILE_V25_SIZE,
               sizeof(legacy));
        pidProfileSetDefaults(profile);
        profile->bank_mc.pid[PID_ROLL] =
            (pidTerms_t){legacy.pid[PID_ROLL][0], legacy.pid[PID_ROLL][1],
                         legacy.pid[PID_ROLL][2], legacy.pid[PID_ROLL][3]};
        profile->bank_mc.pid[PID_PITCH] =
            (pidTerms_t){legacy.pid[PID_PITCH][0], legacy.pid[PID_PITCH][1],
                         legacy.pid[PID_PITCH][2], legacy.pid[PID_PITCH][3]};
        profile->bank_mc.pid[PID_YAW] =
            (pidTerms_t){legacy.pid[PID_YAW][0], legacy.pid[PID_YAW][1],
                         legacy.pid[PID_YAW][2], legacy.pid[PID_YAW][3]};
        profile->max_angle_inclination[0] =
            legacy.max_angle_inclination[0];
        profile->max_angle_inclination[1] =
            legacy.max_angle_inclination[1];
        profile->fixedWingReferenceAirspeed =
            legacy.fixedWingReferenceAirspeed;
        profile->pidControllerType = legacy.pidControllerType;
    }

    pidProfilesLimitsStoreToParam();
    pidProfilesGainsStoreToParam();
    pidProfilesControllerTypeStoreToParam();
    return true;
}
/*
 * PG 12 changed width in storage v20: the v19 wire record was the 20-byte
 * controlRateConfig_t without rate dynamics.  The loader accepts both widths so
 * a v19 blob keeps every rate setting and only the new bytes take their factory
 * defaults.
 */
#define CONTROL_RATE_PROFILE_LEGACY_SIZE 20u

size_t controlRateProfilesStorageBlob(uint8_t *out, size_t capacity)
{
    if (out == NULL || capacity < CONTROL_RATE_PROFILES_BLOB_SIZE) {
        return 0;
    }
    memcpy(out, controlRateProfiles, CONTROL_RATE_PROFILES_BLOB_SIZE);
    return CONTROL_RATE_PROFILES_BLOB_SIZE;
}

bool controlRateProfilesStorageLoad(const uint8_t *in, size_t length)
{
    if (in == NULL) {
        controlRateProfilesReset();
        return false;
    }
    if (length == CONTROL_RATE_PROFILES_BLOB_SIZE) {
        memcpy(controlRateProfiles, in, length);
        return true;
    }
    if (length == MAX_CONTROL_RATE_PROFILE_COUNT * CONTROL_RATE_PROFILE_LEGACY_SIZE) {
        const size_t legacyBytes = offsetof(controlRateConfig_t, rateDynamics);

        controlRateProfilesReset();
        for (uint8_t i = 0; i < MAX_CONTROL_RATE_PROFILE_COUNT; i++) {
            memcpy(&controlRateProfiles[i],
                   in + (size_t)i * CONTROL_RATE_PROFILE_LEGACY_SIZE,
                   legacyBytes);
        }
        return true;
    }
    controlRateProfilesReset();
    return false;
}
DEFINE_PG_BLOCK(batteryProfiles, batteryProfiles, BATTERY_PROFILES_BLOB_SIZE)
DEFINE_PG_BLOCK(batteryMeters, batteryMetersConfig, BATTERY_METERS_BLOB_SIZE)
DEFINE_PG_BLOCK(modeConditions, modeActivationConditions,
                MODE_CONDITIONS_BLOB_SIZE)
DEFINE_PG_BLOCK(servoParams, servoParams, SERVO_PARAMS_BLOB_SIZE)
DEFINE_PG_BLOCK(adjustmentRanges, adjustmentRanges,
                ADJUSTMENT_RANGES_BLOB_SIZE)
DEFINE_PG_BLOCK(rxInputConfig, rxInputConfig, RX_INPUT_CONFIG_BLOB_SIZE)

void pgResetAll(void)
{
    systemConfigReset();
    /* Servo travel first: the mixer migration seeds servoParams[].middle. */
    servoParamsReset();
    mixerProfilesReset();
    pidProfilesReset();
    controlRateProfilesReset();
    batteryProfilesReset();
    batteryMetersReset();
    modeConditionsReset();
    adjustmentRangesReset();
    rxInputConfigReset();
    motorProfileReset();
    boardAlignmentReset();
    compassConfigReset();
    gpsConfigReset();
    rcControlsConfigReset();
    geoZoneConfigReset();
    geoZonesConfigReset();
    geoZoneVerticesReset();
    osdLayoutsReset();
}

void pgActivateProfile(uint8_t index)
{
    if (index >= MAX_PROFILE_COUNT) {
        return;
    }
    systemConfig.current_profile_index = index;
    pidProfilesControllerTypeStoreToParam();
    pidProfilesLimitsStoreToParam();
    pidProfilesGainsStoreToParam();
}
