/*
 * Live control-rate profile, following iNav 7.1.0-RC1 fc/controlrate_profile.c.
 *
 * iNav makes currentControlRateProfile point into controlRateProfiles[].  Here
 * the control law takes a private copy so a PG write is picked up only when
 * setControlRateProfile() runs; every writer (MSP 0x2008, MSP 204, the profile
 * switch in TODO 5) therefore has to call it after updating the array.
 */
#include "fc/controlrate_profile.h"

#include "config/param.h"
#include "config/pg.h"

#include <stddef.h>
#include <string.h>

static controlRateConfig_t s_activeRateProfile;
static bool s_activeRateProfileLoaded;
static uint8_t s_activeRateProfileIndex;

void setControlRateProfile(uint8_t index)
{
    if (index >= MAX_CONTROL_RATE_PROFILE_COUNT) {
        return;
    }
    s_activeRateProfile = controlRateProfiles[index];
    s_activeRateProfileIndex = index;
    s_activeRateProfileLoaded = true;
}

uint8_t controlRateProfileIndex(void)
{
    return s_activeRateProfileIndex;
}

const controlRateConfig_t *controlRateProfileActive(void)
{
    if (!s_activeRateProfileLoaded) {
        return &controlRateProfiles[0];
    }
    return &s_activeRateProfile;
}

typedef struct {
    const char *name;
    uint8_t width;
    uint8_t dynamics;
    size_t offset;
} rateParam_t;

static const rateParam_t s_rateParams[] = {
    {"thr_mid", 1, 0, offsetof(controlRateConfig_t, throttle.rcMid8)},
    {"thr_expo", 1, 0, offsetof(controlRateConfig_t, throttle.rcExpo8)},
    {"tpa_rate", 1, 0, offsetof(controlRateConfig_t, throttle.dynPID)},
    {"tpa_breakpoint", 2, 0, offsetof(controlRateConfig_t, throttle.pa_breakpoint)},
    {"tpa_on_yaw", 1, 0, offsetof(controlRateConfig_t, throttle.dynPID_on_YAW)},
    {"fw_tpa_time_constant", 2, 0,
     offsetof(controlRateConfig_t, throttle.fixedWingTauMs)},
    {"rc_expo", 1, 0, offsetof(controlRateConfig_t, stabilized.rcExpo8)},
    {"rc_yaw_expo", 1, 0, offsetof(controlRateConfig_t, stabilized.rcYawExpo8)},
    {"roll_rate", 1, 0, offsetof(controlRateConfig_t, stabilized.rates[0])},
    {"pitch_rate", 1, 0, offsetof(controlRateConfig_t, stabilized.rates[1])},
    {"yaw_rate", 1, 0, offsetof(controlRateConfig_t, stabilized.rates[2])},
    {"manual_rc_expo", 1, 0, offsetof(controlRateConfig_t, manual.rcExpo8)},
    {"manual_rc_yaw_expo", 1, 0, offsetof(controlRateConfig_t, manual.rcYawExpo8)},
    {"manual_roll_rate", 1, 0, offsetof(controlRateConfig_t, manual.rates[0])},
    {"manual_pitch_rate", 1, 0, offsetof(controlRateConfig_t, manual.rates[1])},
    {"manual_yaw_rate", 1, 0, offsetof(controlRateConfig_t, manual.rates[2])},
    {"fpv_mix_degrees", 1, 0,
     offsetof(controlRateConfig_t, misc.fpvCamAngleDegrees)},
    {"rate_dynamics_center_sensitivity", 1, 1,
     offsetof(controlRateConfig_t, rateDynamics.sensitivityCenter)},
    {"rate_dynamics_end_sensitivity", 1, 1,
     offsetof(controlRateConfig_t, rateDynamics.sensitivityEnd)},
    {"rate_dynamics_center_correction", 1, 1,
     offsetof(controlRateConfig_t, rateDynamics.correctionCenter)},
    {"rate_dynamics_end_correction", 1, 1,
     offsetof(controlRateConfig_t, rateDynamics.correctionEnd)},
    {"rate_dynamics_center_weight", 1, 1,
     offsetof(controlRateConfig_t, rateDynamics.weightCenter)},
    {"rate_dynamics_end_weight", 1, 1,
     offsetof(controlRateConfig_t, rateDynamics.weightEnd)},
};

static const rateParam_t *rateParamFind(const char *name)
{
    if (name == NULL) {
        return NULL;
    }
    for (size_t i = 0; i < sizeof(s_rateParams) / sizeof(s_rateParams[0]); ++i) {
        if (strcmp(s_rateParams[i].name, name) == 0) {
            return &s_rateParams[i];
        }
    }
    return NULL;
}

bool controlRateProfileParamIsRate(const char *name)
{
    return rateParamFind(name) != NULL;
}

static int32_t rateFieldRead(const uint8_t *base, const rateParam_t *param)
{
    if (param->width == 1) {
        return (int32_t)base[param->offset];
    }
    {
        uint16_t value;

        memcpy(&value, base + param->offset, sizeof(value));
        return (int32_t)value;
    }
}

static void rateFieldWrite(uint8_t *base, const rateParam_t *param, int32_t value)
{
    if (param->width == 1) {
        base[param->offset] = (uint8_t)value;
        return;
    }
    {
        uint16_t narrow = (uint16_t)value;

        memcpy(base + param->offset, &narrow, sizeof(narrow));
    }
}

void controlRateProfileParamsLoad(uint8_t index)
{
    const uint8_t *base;

    if (index >= MAX_CONTROL_RATE_PROFILE_COUNT) {
        return;
    }
    base = (const uint8_t *)&controlRateProfiles[index];
    for (size_t i = 0; i < sizeof(s_rateParams) / sizeof(s_rateParams[0]); ++i) {
        (void)paramSet(s_rateParams[i].name, rateFieldRead(base, &s_rateParams[i]),
                       NULL);
    }
}

void controlRateProfileParamsStore(uint8_t index)
{
    uint8_t *base;

    if (index >= MAX_CONTROL_RATE_PROFILE_COUNT) {
        return;
    }
    base = (uint8_t *)&controlRateProfiles[index];
    for (size_t i = 0; i < sizeof(s_rateParams) / sizeof(s_rateParams[0]); ++i) {
        int32_t value;

        if (paramGet(s_rateParams[i].name, &value)) {
            rateFieldWrite(base, &s_rateParams[i], value);
        }
    }
}

void controlRateDynamicsLoad(uint8_t out[6])
{
    const controlRateConfig_t *profile = controlRateProfileActive();
    const uint8_t *base = (const uint8_t *)&profile->rateDynamics;

    memcpy(out, base, 6);
}

static uint8_t clampRange(int value, int low, int high)
{
    if (value < low) {
        return (uint8_t)low;
    }
    if (value > high) {
        return (uint8_t)high;
    }
    return (uint8_t)value;
}

void controlRateDynamicsStore(const uint8_t in[6])
{
    uint8_t index = controlRateProfileIndex();
    controlRateConfig_t *profile;

    if (index >= MAX_CONTROL_RATE_PROFILE_COUNT) {
        return;
    }
    profile = &controlRateProfiles[index];
    profile->rateDynamics.sensitivityCenter = clampRange(in[0], 25, 175);
    profile->rateDynamics.sensitivityEnd = clampRange(in[1], 25, 175);
    profile->rateDynamics.correctionCenter = clampRange(in[2], 10, 95);
    profile->rateDynamics.correctionEnd = clampRange(in[3], 10, 95);
    profile->rateDynamics.weightCenter = clampRange(in[4], 0, 95);
    profile->rateDynamics.weightEnd = clampRange(in[5], 0, 95);
    setControlRateProfile(index);
    controlRateProfileParamsLoad(index);
}
