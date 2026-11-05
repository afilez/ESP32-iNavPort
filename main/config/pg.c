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

/* Legacy C1 mirrors that seed profile 0; profile 1/2 keep the compiled gains. */
static const struct {
    const char *name;
    uint8_t     axis;
    uint8_t     term;
} s_pidParamMap[12] = {
    {"pid_roll_p", PID_ROLL, PID_TERM_P},
    {"pid_roll_i", PID_ROLL, PID_TERM_I},
    {"pid_roll_d", PID_ROLL, PID_TERM_D},
    {"pid_roll_ff", PID_ROLL, PID_TERM_FF},
    {"pid_pitch_p", PID_PITCH, PID_TERM_P},
    {"pid_pitch_i", PID_PITCH, PID_TERM_I},
    {"pid_pitch_d", PID_PITCH, PID_TERM_D},
    {"pid_pitch_ff", PID_PITCH, PID_TERM_FF},
    {"pid_yaw_p", PID_YAW, PID_TERM_P},
    {"pid_yaw_i", PID_YAW, PID_TERM_I},
    {"pid_yaw_d", PID_YAW, PID_TERM_D},
    {"pid_yaw_ff", PID_YAW, PID_TERM_FF},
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

    profile->pid[PID_ROLL][PID_TERM_P] = CONTROL_DEFAULT_ROLL_P_Q16;
    profile->pid[PID_ROLL][PID_TERM_I] = CONTROL_DEFAULT_ROLL_I_Q16;
    profile->pid[PID_ROLL][PID_TERM_D] = CONTROL_DEFAULT_ROLL_D_Q16;
    profile->pid[PID_ROLL][PID_TERM_FF] = CONTROL_DEFAULT_ROLL_FF_Q16;
    profile->pid[PID_PITCH][PID_TERM_P] = CONTROL_DEFAULT_PITCH_P_Q16;
    profile->pid[PID_PITCH][PID_TERM_I] = CONTROL_DEFAULT_PITCH_I_Q16;
    profile->pid[PID_PITCH][PID_TERM_D] = CONTROL_DEFAULT_PITCH_D_Q16;
    profile->pid[PID_PITCH][PID_TERM_FF] = CONTROL_DEFAULT_PITCH_FF_Q16;
    profile->pid[PID_YAW][PID_TERM_P] = CONTROL_DEFAULT_YAW_P_Q16;
    profile->pid[PID_YAW][PID_TERM_I] = CONTROL_DEFAULT_YAW_I_Q16;
    profile->pid[PID_YAW][PID_TERM_D] = CONTROL_DEFAULT_YAW_D_Q16;
    profile->pid[PID_YAW][PID_TERM_FF] = CONTROL_DEFAULT_YAW_FF_Q16;

    profile->max_angle_inclination[0] =
        (int16_t)((CONTROL_DEFAULT_ROLL_LIMIT_Q16 >> 16) * 10);
    profile->max_angle_inclination[1] =
        (int16_t)((CONTROL_DEFAULT_PITCH_LIMIT_Q16 >> 16) * 10);
    profile->fixedWingReferenceAirspeed = 1500;
    profile->pidControllerType = PID_TYPE_AUTO;
}

static void pidProfileApplyLegacyParams(pidProfile_t *profile, bool onlyFirst)
{
    for (size_t i = 0; i < sizeof(s_pidParamMap) / sizeof(s_pidParamMap[0]);
         ++i) {
        int32_t value;

        if (!paramGet(s_pidParamMap[i].name, &value)) {
            continue;
        }
        if (onlyFirst) {
            pidProfiles[0].pid[s_pidParamMap[i].axis][s_pidParamMap[i].term] =
                value;
        } else {
            profile->pid[s_pidParamMap[i].axis][s_pidParamMap[i].term] = value;
        }
    }
}

static uint8_t pidActiveProfileIndex(void)
{
    uint8_t index = systemConfig.current_profile_index;

    return index < MAX_PID_PROFILE_COUNT ? index : 0;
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
    pidProfileApplyLegacyParams(NULL, true);
    pidProfilesControllerTypeStoreToParam();
    pidProfilesLimitsStoreToParam();
}

void pidProfileResetActive(uint8_t index)
{
    if (index >= MAX_PID_PROFILE_COUNT) {
        return;
    }
    pidProfileSetDefaults(&pidProfiles[index]);
    pidProfileApplyLegacyParams(&pidProfiles[index], false);
    if (index == pidActiveProfileIndex()) {
        pidProfilesControllerTypeStoreToParam();
        pidProfilesLimitsStoreToParam();
    }
}

/*
 * The compiled factory table.  Rule rate 100 over the +-500 us input domain is
 * +-500 us of travel; profile 1 is all-zero with conditionId -1, matching iNav
 * Reset_servoMixers().
 */
static void resetMixerFactory(void)
{
    mixerProfile_t *primary = &mixerProfiles[0];

    memset(mixerProfiles, 0, sizeof(mixerProfiles));

    primary->mixer_config.platformType = PLATFORM_AIRPLANE;
    primary->mixer_config.appliedMixerPreset = 0xFFFF; /* iNav default -1 */

    primary->ServoMixers[0].targetChannel = 0;
    primary->ServoMixers[0].inputSource = INPUT_STABILIZED_ROLL;
    primary->ServoMixers[0].rate = 100;
    primary->ServoMixers[1].targetChannel = 1;
    primary->ServoMixers[1].inputSource = INPUT_STABILIZED_PITCH;
    primary->ServoMixers[1].rate = 100;
    primary->ServoMixers[2].targetChannel = 2;
    primary->ServoMixers[2].inputSource = INPUT_STABILIZED_THROTTLE;
    primary->ServoMixers[2].rate = 100;
    primary->ServoMixers[3].targetChannel = 3;
    primary->ServoMixers[3].inputSource = INPUT_STABILIZED_YAW;
    primary->ServoMixers[3].rate = 100;

    /* iNav Reset_servoMixers(): -1 means "condition always true". */
    for (uint8_t i = 0; i < MAX_SERVO_RULES; i++) {
        primary->ServoMixers[i].conditionId = -1;
        mixerProfiles[1].ServoMixers[i].conditionId = -1;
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

void gpsConfigReset(void)
{
    memset(&gpsConfig, 0, sizeof(gpsConfig));
    gpsConfig.provider = 0;     /* UBLOX */
    gpsConfig.sbasMode = 6;     /* NONE */
    gpsConfig.autoConfig = 1;
    gpsConfig.autoBaud = 1;
    gpsConfig.ubloxGalileo = 0;
    gpsConfig.ubloxBeidou = 0;
    gpsConfig.ubloxGlonass = 0;
    gpsConfig.navHz = 10;
}

size_t gpsConfigStorageBlob(uint8_t *out, size_t capacity)
{
    if (out == NULL || capacity < GPS_CONFIG_BLOB_SIZE) {
        return 0;
    }
    gpsConfig.provider = (uint8_t)paramOrDefault("gps_provider", 0);
    gpsConfig.sbasMode = (uint8_t)paramOrDefault("gps_sbas_mode", 6);
    gpsConfig.autoConfig = (uint8_t)paramOrDefault("gps_auto_config", 1);
    gpsConfig.autoBaud = (uint8_t)paramOrDefault("gps_auto_baud", 1);
    gpsConfig.ubloxGalileo =
        (uint8_t)paramOrDefault("gps_ublox_use_galileo", 0);
    gpsConfig.ubloxBeidou =
        (uint8_t)paramOrDefault("gps_ublox_use_beidou", 0);
    gpsConfig.ubloxGlonass =
        (uint8_t)paramOrDefault("gps_ublox_use_glonass", 0);
    gpsConfig.navHz = (uint8_t)paramOrDefault("gps_ublox_nav_hz", 10);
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
    (void)paramSetFromStorage("gps_ublox_use_galileo",
                              gpsConfig.ubloxGalileo);
    (void)paramSetFromStorage("gps_ublox_use_beidou", gpsConfig.ubloxBeidou);
    (void)paramSetFromStorage("gps_ublox_use_glonass",
                              gpsConfig.ubloxGlonass);
    (void)paramSetFromStorage("gps_ublox_nav_hz", gpsConfig.navHz);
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
}
