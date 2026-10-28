/*
 * P0 parameter-group state instances and block storage.
 *
 * The state definitions live here so the nine blocks exist before the modules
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
#include <string.h>

#include "config/param.h"
#include "control/control.h"
#include "control/mixer.h"
#include "control/pid.h"
#include "fc/controlrate_profile.h"
#include "fc/legacy_config.h"
#include "fc/rc_adjustments.h"
#include "fc/rc_modes.h"
#include "sensors/battery.h"

systemConfig_t systemConfig;
pidProfile_t pidProfiles[MAX_PID_PROFILE_COUNT];
mixerProfile_t mixerProfiles[MAX_MIXER_PROFILE_COUNT];
controlRateConfig_t controlRateProfiles[MAX_CONTROL_RATE_PROFILE_COUNT];
batteryProfile_t batteryProfiles[MAX_BATTERY_PROFILE_COUNT];
batteryMetersConfig_t batteryMetersConfig;
servoParam_t servoParams[MAX_SUPPORTED_SERVOS];
adjustmentRange_t adjustmentRanges[MAX_ADJUSTMENT_RANGE_COUNT];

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

void pidProfilesReset(void)
{
    for (uint8_t i = 0; i < MAX_PID_PROFILE_COUNT; i++) {
        memset(&pidProfiles[i], 0, sizeof(pidProfiles[i]));

        pidProfiles[i].pid[PID_ROLL][PID_TERM_P] = CONTROL_DEFAULT_ROLL_P_Q16;
        pidProfiles[i].pid[PID_ROLL][PID_TERM_I] = CONTROL_DEFAULT_ROLL_I_Q16;
        pidProfiles[i].pid[PID_ROLL][PID_TERM_D] = CONTROL_DEFAULT_ROLL_D_Q16;
        pidProfiles[i].pid[PID_ROLL][PID_TERM_FF] = CONTROL_DEFAULT_ROLL_FF_Q16;
        pidProfiles[i].pid[PID_PITCH][PID_TERM_P] = CONTROL_DEFAULT_PITCH_P_Q16;
        pidProfiles[i].pid[PID_PITCH][PID_TERM_I] = CONTROL_DEFAULT_PITCH_I_Q16;
        pidProfiles[i].pid[PID_PITCH][PID_TERM_D] = CONTROL_DEFAULT_PITCH_D_Q16;
        pidProfiles[i].pid[PID_PITCH][PID_TERM_FF] =
            CONTROL_DEFAULT_PITCH_FF_Q16;
        pidProfiles[i].pid[PID_YAW][PID_TERM_P] = CONTROL_DEFAULT_YAW_P_Q16;
        pidProfiles[i].pid[PID_YAW][PID_TERM_I] = CONTROL_DEFAULT_YAW_I_Q16;
        pidProfiles[i].pid[PID_YAW][PID_TERM_D] = CONTROL_DEFAULT_YAW_D_Q16;
        pidProfiles[i].pid[PID_YAW][PID_TERM_FF] = CONTROL_DEFAULT_YAW_FF_Q16;

        pidProfiles[i].max_angle_inclination[0] =
            (int16_t)((CONTROL_DEFAULT_ROLL_LIMIT_Q16 >> 16) * 10);
        pidProfiles[i].max_angle_inclination[1] =
            (int16_t)((CONTROL_DEFAULT_PITCH_LIMIT_Q16 >> 16) * 10);
        pidProfiles[i].fixedWingReferenceAirspeed = 1500;
    }

    for (size_t i = 0; i < sizeof(s_pidParamMap) / sizeof(s_pidParamMap[0]);
         ++i) {
        int32_t value;

        if (paramGet(s_pidParamMap[i].name, &value)) {
            pidProfiles[0].pid[s_pidParamMap[i].axis][s_pidParamMap[i].term] =
                value;
        }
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
    primary->mixer_config.appliedMixerPreset = 24; /* MIXER_CUSTOM_AIRPLANE */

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

static int16_t clampMiddle(int32_t us)
{
    if (us < INT16_MIN) {
        return INT16_MIN;
    }
    if (us > INT16_MAX) {
        return INT16_MAX;
    }
    return (int16_t)us;
}

static bool readMixParam(uint8_t rule, const char *field, int32_t *out)
{
    char name[24];

    (void)snprintf(name, sizeof(name), "mix_%u_%s", (unsigned)rule, field);
    return paramGet(name, out);
}

/*
 * The v16 -> v17 migration point for the mixer.  The stored C1 rules are the
 * only carrier of a pre-v17 user table, so they are read here before the first
 * v17 save freezes them.  The conversion is the plan's mix_* table:
 *   src 1..4 -> INPUT_STABILIZED_{ROLL,PITCH,YAW,THROTTLE}
 *   axis rate_us -> wire ((rate_us + 2) / 5), throttle -> ((rate_us + 5) / 10)
 *   reverse negates the wire rate
 *   axis middle = neutral + offset_us, throttle middle = neutral + rate_us/2
 * Returns false without touching anything when the names are absent.
 */
static bool importMixerFromParams(void)
{
    struct {
        int32_t src;
        int32_t rate;
        int32_t offset;
        int32_t reverse;
        int32_t neutral;
        int32_t condition;
    } record[9];
    mixerProfile_t imported;

    if (!readMixParam(0, "src", &record[0].src)) {
        return false;
    }

    for (uint8_t i = 0; i < 9; i++) {
        if (!readMixParam(i, "src", &record[i].src) ||
            !readMixParam(i, "rate", &record[i].rate) ||
            !readMixParam(i, "offset", &record[i].offset) ||
            !readMixParam(i, "reverse", &record[i].reverse) ||
            !readMixParam(i, "neutral", &record[i].neutral) ||
            !readMixParam(i, "condition", &record[i].condition)) {
            return false;
        }
    }

    memset(&imported, 0, sizeof(imported));
    imported.mixer_config.platformType = PLATFORM_AIRPLANE;
    imported.mixer_config.appliedMixerPreset = 24;
    for (uint8_t i = 0; i < MAX_SERVO_RULES; i++) {
        imported.ServoMixers[i].conditionId = -1;
    }

    for (uint8_t i = 0; i < 9; i++) {
        const int32_t rateUs = record[i].rate >> 16;
        servoMixer_t *rule = &imported.ServoMixers[i];

        if (record[i].src <= 0 || record[i].src > 4) {
            continue;
        }

        rule->targetChannel = i;
        rule->inputSource = (uint8_t)(record[i].src - 1);
        rule->rate = (int16_t)(record[i].src == 4 ? ((rateUs + 5) / 10)
                                                   : ((rateUs + 2) / 5));
        if (record[i].reverse != 0) {
            rule->rate = (int16_t)-rule->rate;
        }
        rule->conditionId = (int8_t)record[i].condition;

        if (i < MAX_SUPPORTED_SERVOS) {
            const int32_t middle =
                record[i].src == 4
                    ? record[i].neutral + rateUs / 2
                    : record[i].neutral + (record[i].offset >> 16);

            servoParams[i].middle = clampMiddle(middle);
        }
    }

    mixerProfiles[0] = imported;
    return true;
}

void mixerProfilesReset(void)
{
    resetMixerFactory();
    (void)importMixerFromParams();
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
    rcModesLoadConfig();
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
DEFINE_PG_BLOCK(pidProfiles, pidProfiles, PID_PROFILES_BLOB_SIZE)
DEFINE_PG_BLOCK(controlRateProfiles, controlRateProfiles,
                CONTROL_RATE_PROFILES_BLOB_SIZE)
DEFINE_PG_BLOCK(batteryProfiles, batteryProfiles, BATTERY_PROFILES_BLOB_SIZE)
DEFINE_PG_BLOCK(batteryMeters, batteryMetersConfig, BATTERY_METERS_BLOB_SIZE)
DEFINE_PG_BLOCK(modeConditions, modeActivationConditions,
                MODE_CONDITIONS_BLOB_SIZE)
DEFINE_PG_BLOCK(servoParams, servoParams, SERVO_PARAMS_BLOB_SIZE)
DEFINE_PG_BLOCK(adjustmentRanges, adjustmentRanges,
                ADJUSTMENT_RANGES_BLOB_SIZE)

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
}

void pgActivateProfile(uint8_t index)
{
    if (index >= MAX_PROFILE_COUNT) {
        return;
    }
    systemConfig.current_profile_index = index;
}
