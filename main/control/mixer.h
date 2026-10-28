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

/*
 * Usable PWM outputs.  The value follows the runtime pin-resource pool: the
 * output layer installs it with mixerSetUsableOutputs(); until then the
 * build-time declaration is used, and 0 keeps the legacy nine-slot report.
 *
 * MIXER_MAX_CHANNELS is the rule-table size, not an output count: nine C1
 * rules back the MSP servo-configuration handlers, which index that table
 * with this count, so a larger PWM pool is reported clamped here.
 */
uint8_t mixerUsableOutputs(uint8_t declaredChannels);
void mixerSetUsableOutputs(uint8_t channels);
#define MIXER_USABLE_OUTPUTS(pwmChannels) mixerUsableOutputs(pwmChannels)

#define MIXER_ANGLE_LIMIT_DEG     60
#define MIXER_YAW_RATE_LIMIT_DPS  200

/*
 * MSP2_INAV_SERVO_MIXER wire rate. iNav's servo mixer applies
 * (input * rate) / 100, where an input swing of 500 us is one full
 * deflection, so rate 100 is exactly the 500 us half-range. The wire range
 * is -1000..1000; the sign carries the direction.
 */
#define MIXER_FULL_DEFLECTION_US  500
#define MIXER_WIRE_RATE_FULL      100
#define MIXER_WIRE_RATE_MAX       1000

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
    int8_t conditionId;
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

/* Q16.16 microseconds -> non-negative iNav wire magnitude, clamped to 1000. */
int16_t mixerRateToWire(q16_t rate);

/* Non-negative iNav wire magnitude 0..1000 -> Q16.16 microseconds. */
bool mixerRateFromWire(int16_t wire, q16_t *rate);

/* "NONE", "ROLL", "PITCH", "YAW" or "THROTTLE"; unknown ids render "NONE". */
const char *mixerSourceName(mixerSource_t src);

/*
 * PG_MIXER_PROFILE payload.  Provenance: iNav 6.0
 * src/main/flight/servos.h:107-131 (servoMixer_t, servoParam_t,
 * MAX_SUPPORTED_SERVOS, MAX_SERVO_RULES) and src/main/flight/mixer_profile.h
 * (mixerConfig_t, mixerProfile_t).  iNav stores the motor mixers alongside the
 * servo rules; this firmware drives servos only, so mixerProfile_t keeps just
 * the servo section.  The field order and widths are the project's PG block
 * contract.
 */
#define MAX_SUPPORTED_SERVOS 16
#define MAX_SERVO_RULES      (2 * MAX_SUPPORTED_SERVOS)
#define MAX_MIXER_PROFILE_COUNT 2

/* iNav flight/mixer.h:37-45; the stored platform value is this enum index. */
typedef enum {
    PLATFORM_MULTIROTOR = 0,
    PLATFORM_AIRPLANE   = 1,
    PLATFORM_HELICOPTER = 2,
    PLATFORM_TRICOPTER  = 3,
    PLATFORM_ROVER      = 4,
    PLATFORM_BOAT       = 5,
    PLATFORM_OTHER      = 6
} flyingPlatformType_e;

/* iNav inputSource_e (flight/servos.h:26-67); values are the stored index. */
typedef enum {
    INPUT_STABILIZED_ROLL      = 0,
    INPUT_STABILIZED_PITCH     = 1,
    INPUT_STABILIZED_YAW       = 2,
    INPUT_STABILIZED_THROTTLE  = 3,
    INPUT_RC_ROLL              = 4,
    INPUT_RC_PITCH             = 5,
    INPUT_RC_YAW               = 6,
    INPUT_RC_THROTTLE          = 7,
    INPUT_RC_CH5               = 8,
    INPUT_RC_CH6               = 9,
    INPUT_RC_CH7               = 10,
    INPUT_RC_CH8               = 11,
    INPUT_GIMBAL_PITCH         = 12,
    INPUT_GIMBAL_ROLL          = 13,
    INPUT_FEATURE_FLAPS        = 14,
    INPUT_RC_CH9               = 15,
    INPUT_RC_CH10              = 16,
    INPUT_RC_CH11              = 17,
    INPUT_RC_CH12              = 18,
    INPUT_RC_CH13              = 19,
    INPUT_RC_CH14              = 20,
    INPUT_RC_CH15              = 21,
    INPUT_RC_CH16              = 22,
    INPUT_STABILIZED_ROLL_PLUS = 23,
    INPUT_STABILIZED_ROLL_MINUS = 24,
    INPUT_STABILIZED_PITCH_PLUS = 25,
    INPUT_STABILIZED_PITCH_MINUS = 26,
    INPUT_STABILIZED_YAW_PLUS  = 27,
    INPUT_STABILIZED_YAW_MINUS = 28,
    INPUT_MAX                  = 29,
    INPUT_GVAR_0               = 30,
    INPUT_GVAR_1               = 31,
    INPUT_GVAR_2               = 32,
    INPUT_GVAR_3               = 33,
    INPUT_GVAR_4               = 34,
    INPUT_GVAR_5               = 35,
    INPUT_GVAR_6               = 36,
    INPUT_GVAR_7               = 37,
    INPUT_MIXER_TRANSITION     = 38,
    INPUT_SOURCE_COUNT
} inputSource_e;

typedef struct {
    uint8_t targetChannel;
    uint8_t inputSource;
    int16_t rate;
    uint8_t speed;
    int8_t conditionId;
} servoMixer_t;

typedef struct {
    int16_t min;
    int16_t max;
    int16_t middle;
    int8_t rate;
} servoParam_t;

typedef struct {
    uint8_t platformType;
    uint8_t hasFlaps;
    uint8_t PIDProfileLinking;
    uint8_t reserved; /* explicit pad: the PG wire layout is 8 bytes */
    uint16_t appliedMixerPreset;
    uint16_t switchTransitionTimer;
} mixerConfig_t;

typedef struct {
    mixerConfig_t mixer_config;
    servoMixer_t ServoMixers[MAX_SERVO_RULES];
} mixerProfile_t;

/* int16 alignment rounds 7 -> 8; the PG wire layout is that padded size. */
_Static_assert(sizeof(servoParam_t) == 8,
               "servoParam_t must match the PG block width table");
_Static_assert(sizeof(servoMixer_t) == 6,
               "servoMixer_t must match the PG block width table");
_Static_assert(sizeof(mixerConfig_t) == 8,
               "mixerConfig_t must match the PG block width table");
_Static_assert(sizeof(mixerProfile_t) == 200,
               "mixerProfile_t must match the PG block width table");

extern mixerProfile_t mixerProfiles[MAX_MIXER_PROFILE_COUNT];
extern servoParam_t servoParams[MAX_SUPPORTED_SERVOS];
