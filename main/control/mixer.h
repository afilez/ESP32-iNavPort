/*
 * O2 - per-channel free mixer.
 *
 * Each output channel selects one control axis and maps it through a signed
 * rate (microseconds at full deflection, Q16.16), an offset (Q16.16 us), an
 * optional reverse flag and a neutral pulse width. The result is clamped to
 * 1000..2000 us.
 *
 * The mixer holds one table. mixerInit(table, count) copies the supplied
 * table; mixerInit(NULL, count) loads the C1 parameters mix_<n>_src,
 * mix_<n>_rate, mix_<n>_offset, mix_<n>_reverse and mix_<n>_neutral, whose
 * defaults live in param_defaults.c. A missing parameter leaves that field at
 * its safe neutral value, so the C1 defaults are the only default store.
 *
 * Contract: docs/fc/components/o2-mixer.md sections 3, 4 and 5.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "fixed.h"
#include "setpoint.h"

#define MIXER_MAX_CHANNELS        9u
#define MIXER_MIN_US              1000u
#define MIXER_MAX_US              2000u
#define MIXER_DEFAULT_NEUTRAL_US  1500u

#define MIXER_ANGLE_LIMIT_DEG     60
#define MIXER_YAW_RATE_LIMIT_DPS  200

typedef enum {
    MIXER_SRC_NONE, MIXER_SRC_ROLL, MIXER_SRC_PITCH,
    MIXER_SRC_YAW, MIXER_SRC_THROTTLE
} mixerSource_t;

typedef struct {
    mixerSource_t src;
    q16_t rate;
    q16_t offset;
    bool  reverse;
    uint16_t neutral;
} mixerChannel_t;

void mixerInit(mixerChannel_t *table, uint8_t count);
void mixerApply(const controlSetpoint_t *ctl, uint16_t outUs[],
                uint8_t channelCount);

/* Source bound to output index, or MIXER_SRC_NONE when out of range. */
mixerSource_t mixerGetSource(uint8_t index);
