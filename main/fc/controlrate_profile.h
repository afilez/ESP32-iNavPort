/*
 * PG_CONTROL_RATE_PROFILES payload.
 *
 * Provenance: iNav 8.0 src/main/fc/controlrate_profile_config_struct.h
 * (controlRateConfig_t), including USE_RATE_DYNAMICS.  Field order and widths
 * are the project's PG block contract; the int16 alignment rounds 19 -> 20
 * bytes and the six rate-dynamics bytes extend that to 26.
 *
 * config/pg.c owns the storage instance, reset and migration.  The live copy
 * the control law reads is owned by fc/controlrate_profile.c, which mirrors
 * iNav's currentControlRateProfile pointer without sharing the PG state.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define MAX_CONTROL_RATE_PROFILE_COUNT 3

typedef struct {
    struct {
        uint8_t rcMid8;
        uint8_t rcExpo8;
        uint8_t dynPID;
        bool dynPID_on_YAW;
        uint16_t pa_breakpoint;
        uint16_t fixedWingTauMs;
    } throttle;

    struct {
        uint8_t rcExpo8;
        uint8_t rcYawExpo8;
        uint8_t rates[3];
    } stabilized;

    struct {
        uint8_t rcExpo8;
        uint8_t rcYawExpo8;
        uint8_t rates[3];
    } manual;

    struct {
        uint8_t fpvCamAngleDegrees;
    } misc;

    struct {
        uint8_t sensitivityCenter;
        uint8_t sensitivityEnd;
        uint8_t correctionCenter;
        uint8_t correctionEnd;
        uint8_t weightCenter;
        uint8_t weightEnd;
    } rateDynamics;
} controlRateConfig_t;

_Static_assert(sizeof(controlRateConfig_t) == 26,
               "controlRateConfig_t must match the PG block width table");

extern controlRateConfig_t controlRateProfiles[MAX_CONTROL_RATE_PROFILE_COUNT];

/*
 * iNav fc/controlrate_profile.c setControlRateProfile().  Copies
 * controlRateProfiles[index] into the live control-law copy; an out-of-range
 * index is ignored, so a corrupt stored index cannot select a missing profile.
 */
void setControlRateProfile(uint8_t index);

/* Live copy read by the control law (expo and rates). Never NULL. */
const controlRateConfig_t *controlRateProfileActive(void);

/*
 * Index of the live copy: the last index accepted by setControlRateProfile().
 * A writer that mutates controlRateProfiles[idx] in place (the in-flight
 * adjustment executor) needs the index to push the change into the live copy
 * again; it is not necessarily systemConfig.current_profile_index, because MSP
 * 204 can switch the rate profile on its own.
 */
uint8_t controlRateProfileIndex(void);

/* MSP2_INAV_RATE_DYNAMICS (0x2060) source: the six rate-dynamics bytes of the
 * live profile. */
void controlRateDynamicsLoad(uint8_t out[6]);

/* MSP2_INAV_SET_RATE_DYNAMICS (0x2061) sink.  Clamps to the iNav ranges and
 * writes controlRateProfiles[controlRateProfileIndex()] before refreshing the
 * live copy. */
void controlRateDynamicsStore(const uint8_t in[6]);

/* True for a parameter name that lives in the active control-rate profile
 * (iNav_settings.yaml PG_CONTROL_RATE_PROFILES members). */
bool controlRateProfileParamIsRate(const char *name);

/* Copy the active profile between the PG copy and the parameter table. */
void controlRateProfileParamsLoad(uint8_t index);
void controlRateProfileParamsStore(uint8_t index);
