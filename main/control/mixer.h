/*
 * O2 - per-channel free mixer.
 *
 * Each output channel selects one control axis and maps it through a signed
 * rate (microseconds at full deflection, Q16.16), an offset (Q16.16 us), an
 * optional reverse flag and a neutral pulse width. The result is clamped to
 * 1000..2000 us.
 *
 * Provenance: iNav 6.0 src/main/flight/servos.h servoMixer_t carries one
 * inputSource and rate per rule, and src/main/flight/servos.c
 * loadCustomServoMixer() copies the parameter group into the runtime array
 * currentServoMixer/servoRuleCount that the mixer reads. This project keeps
 * that runtime shape (mixerTable_t) and adds offset, reverse and neutral
 * because every rule targets its own PWM channel instead of accumulating into
 * a shared servo.
 *
 * The mixer holds one table. mixerInit(table, count) copies the supplied
 * table; mixerInit(NULL, count) loads the C1 parameters mix_<n>_src,
 * mix_<n>_rate, mix_<n>_offset, mix_<n>_reverse and mix_<n>_neutral, whose
 * defaults live in param_defaults.c. mixerReload() re-reads them after a
 * runtime parameter change. A missing parameter leaves that field at its safe
 * neutral value, so the C1 defaults are the only default store.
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

/* One rule; field order follows the mix_<n>_* parameter order. */
typedef struct {
    mixerSource_t src;
    q16_t rate;
    q16_t offset;
    bool  reverse;
    uint16_t neutral;
} mixerRule_t;

/* Previous name of one stored rule; kept for existing callers. */
typedef mixerRule_t mixerChannel_t;

/* Runtime copy of the rules, loaded once instead of per mixerApply() call. */
typedef struct {
    mixerRule_t rules[MIXER_MAX_CHANNELS];
    uint8_t     count;
} mixerTable_t;

/* Copy the parameter-backed rules into out and return the installed count. */
uint8_t mixerLoadTable(mixerTable_t *out);

void mixerInit(mixerRule_t *table, uint8_t count);

/* Re-read the parameter-backed rules, keeping the current channel count. */
void mixerReload(void);

void mixerApply(const controlSetpoint_t *ctl, uint16_t outUs[],
                uint8_t channelCount);

/* Source bound to output index, or MIXER_SRC_NONE when out of range. */
mixerSource_t mixerGetSource(uint8_t index);

uint8_t mixerGetChannelCount(void);

/* Read or write one rule; the write goes through to the C1 parameters. */
bool mixerRuleGet(uint8_t index, mixerRule_t *out);
bool mixerRuleSet(uint8_t index, const mixerRule_t *rule);

/* "NONE", "ROLL", "PITCH", "YAW" or "THROTTLE"; unknown ids render "NONE". */
const char *mixerSourceName(mixerSource_t src);
