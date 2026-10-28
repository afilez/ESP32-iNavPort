/*
 * PG_CONTROL_RATE_PROFILES payload.
 *
 * Provenance: iNav 6.0 src/main/fc/controlrate_profile_config_struct.h
 * (controlRateConfig_t).  USE_RATE_DYNAMICS is not ported, so the struct ends
 * at misc.  Field order and widths are the project's PG block contract; the
 * int16 alignment rounds 19 -> 20 bytes.
 *
 * No behaviour lives here yet: TODO 2 adds math/rc_curves.c and
 * fc/controlrate_profile.c, and config/pg.c owns reset and storage.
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
} controlRateConfig_t;

_Static_assert(sizeof(controlRateConfig_t) == 20,
               "controlRateConfig_t must match the PG block width table");

extern controlRateConfig_t controlRateProfiles[MAX_CONTROL_RATE_PROFILE_COUNT];
