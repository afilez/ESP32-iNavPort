/*
 * O2 - iNav servo mixer.
 *
 * Provenance: iNav 7.1.0-RC1 src/main/flight/servos.c:385-410 (accumulate every rule
 * into servo[targetChannel], then scale the sum per output through
 * servoParams[]), servos.c:206-220 (rule iteration stops at the first rate ==
 * 0), servos.c:142-143 (scaleMax/scaleMin = travel / 500) and
 * src/main/common/filter.c:183-194 (rateLimitFilterApply4, the per-rule speed
 * limiter).
 *
 * The rules live in mixerProfiles[systemConfig.current_mixer_profile_index],
 * seeded by main/config/pg.c; servoParams[] owns min/max/middle/rate per output
 * (TARGET_PWM_MIN_US..TARGET_PWM_MAX_US, middle 1500). Rules read the shared
 * input table built by main/fc/input_table.c, whose units are the iNav mixer
 * units: +-500 for the stabilized and RC slots, +-1000 for GVAR.
 *
 * Contract: docs/fc/components/o2-mixer.md sections 3, 4 and 5.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "control/motor_mixer.h"
#include "control/setpoint.h"
#include "math/fixed.h"
#include "rc/rc_channels.h"

#define MIXER_MIN_US              1000u
#define MIXER_MAX_US              2000u
#define MIXER_DEFAULT_NEUTRAL_US  1500u

/*
 * Usable PWM outputs.  The value follows the runtime pin-resource pool: the
 * output layer installs it with mixerSetUsableOutputs(); until then the
 * build-time declaration is used.  0 means "no usable output".
 *
 * MAX_SUPPORTED_SERVOS (16) is the logical ceiling: every rule targetChannel
 * and every servoParams[] slot lives below it.  MAX_SERVO_RULES (32) is the
 * rule-table size only.
 */
uint8_t mixerUsableOutputs(uint8_t declaredChannels);
void mixerSetUsableOutputs(uint8_t channels);
#define MIXER_USABLE_OUTPUTS(pwmChannels) mixerUsableOutputs(pwmChannels)

/* Rate 100 is one full 500 us deflection; the wire range is -1000..1000. */
#define MIXER_FULL_DEFLECTION_US  500
#define MIXER_WIRE_RATE_FULL      100
#define MIXER_WIRE_RATE_MAX       1000

/*
 * Provenance: iNav 7.1.0-RC1 src/main/flight/servos.h:107-131 (servoMixer_t,
 * servoParam_t, MAX_SUPPORTED_SERVOS, MAX_SERVO_RULES) and
 * src/main/flight/mixer_profile.h (mixerConfig_t, mixerProfile_t).  iNav stores
 * the motor mixers alongside the servo rules; this firmware drives servos
 * only, so mixerProfile_t keeps just the servo section.  The field order and
 * widths are the project's PG block contract.
 */
#define MAX_SUPPORTED_SERVOS 16
#define MAX_SERVO_RULES      (2 * MAX_SUPPORTED_SERVOS)
#define MAX_MIXER_PROFILE_COUNT 2

_Static_assert(MAX_SERVO_RULES == 2 * MAX_SUPPORTED_SERVOS,
               "MAX_SERVO_RULES is two rules per output");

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
    uint8_t motorstopOnLow; /* iNav mixer_profile.h:17; 0 or 1 */
    int8_t motorDirectionInverted; /* iNav mixer_profile.h:13; 0 or 1 */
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

/* Copy the `motor_direction_inverted` parameter into the active mixer
 * profile.  The parameter is authoritative; MSP 0x2011 writes both. */
void mixerConfigParamsStore(void);

/*
 * Derive the platform runtime states from the active mixer profile:
 * iNav flight/mixer.c:160-185, restricted to the states this firmware
 * declares.  PLATFORM_AIRPLANE sets FIXED_WING_LEGACY and AIRPLANE;
 * PLATFORM_MULTIROTOR sets MULTIROTOR; every other platform clears all three.
 */
void mixerUpdateStateFlags(void);
extern servoParam_t servoParams[MAX_SUPPORTED_SERVOS];

/*
 * Effective rule count of the active profile: the index of the first rule with
 * rate == 0, i.e. the iNav servoRuleCount equivalent (servos.c:206-220).
 */
uint8_t mixerLoadTable(void);

/* Active mixer demand, not the target's candidate slot count.  Motor count is
 * the effective motor rules; servo count is the highest configured target
 * channel plus one.  The pin plan requests only these outputs. */
uint8_t mixerGetRequiredMotorOutputs(void);
uint8_t mixerGetRequiredServoOutputs(void);

/* Effective motor rule count of the active motor profile: the index of the
 * first rule with throttle == 0 (iNav's mmix terminal test).  The PWM output
 * count is motors + servos, clamped to the target's slot pool; the pool is a
 * capacity, not a channel count. */
uint8_t motorMixerRuleCount(void);

/* Reset the per-rule speed limiter state (iNav loadCustomServoMixer). */
void loadCustomServoMixer(void);

/* One rule of the active profile; false when ruleIndex >= MAX_SERVO_RULES. */
bool servoMixerGet(uint8_t ruleIndex, servoMixer_t *out);

/*
 * Write one rule of the active profile.  Rejects ruleIndex >= MAX_SERVO_RULES
 * and targetChannel >= MAX_SUPPORTED_SERVOS (16, the logical servo ceiling).
 */
bool servoMixerSet(uint8_t ruleIndex, const servoMixer_t *in);

/* True when an effective rule drives target from inputSource. */
bool servoMixerTargetHasInput(uint8_t target, uint8_t inputSource);

/*
 * Motor mixer accessors, mirroring servoMixerGet/Set.  The table is
 * motorProfile.mixer[] (Q16.16 coefficients); the index range is
 * MAX_SUPPORTED_MOTORS (12), not MAX_SUPPORTED_SERVOS.
 */
bool motorMixerGet(uint8_t index, motorMixer_t *out);
bool motorMixerSet(uint8_t index, const motorMixer_t *in);

/* -1 is "always true"; otherwise logic condition conditionId must be set. */
bool servoConditionAllows(int8_t conditionId);

/* Name of one inputSource_e value; unknown ids render "NONE". */
const char *inputSourceName(uint8_t inputSource);

/*
 * First target channel fed by INPUT_RC_THROTTLE or INPUT_STABILIZED_THROTTLE,
 * or -1 when the active profile has no throttle rule.
 */
int8_t rcOutputThrottleIndex(void);

/*
 * Accumulate every effective rule into a 16-slot servo[] sum, scale each slot
 * through servoParams[] and write the first count pulses.  inputTableBuild() is
 * called internally, so rc and ctl follow its NULL semantics.  dtUs drives the
 * per-rule speed limiter (0 keeps the previous limited value).
 */
void mixerApply(const rcChannels_t *rc, const controlSetpoint_t *ctl,
                uint16_t outUs[], uint8_t count, uint32_t dtUs);

/*
 * Cached servo pulses written by the same mixerApply() pass that drives the
 * servo slots: one entry per MAX_SUPPORTED_SERVOS slot, unused slots already
 * scaled to servoParams[i].middle.  Returns the number of cached entries
 * (<= maxSlots).  Never re-runs the scaling, so the per-rule speed limiter
 * state advances only once per control pass.
 */
uint8_t mixerGetServoOutputs(uint16_t *out, uint8_t maxSlots);

/*
 * Multirotor motor mixer (iNav 7.1.0-RC1 flight/mixer.c:600-655, integer port).
 * Reads input[INPUT_STABILIZED_THROTTLE/ROLL/PITCH/YAW] and
 * motorProfile.mixer[]; writes one microsecond command per motor index.
 * failsafeActive is supplied by the caller (controlSlot).  The function has
 * no per-call state: repeated calls with the same inputs give the same
 * outputs.
 */
void mmixApply(bool failsafeActive, uint16_t *motorUs, uint8_t maxMotors);

/*
 * iNav motor_disarmed[]: one microsecond value per motor index, applied
 * while disarmed and reset to min_command on the armed branch.  The CLI and
 * MSP write through motorDisarmedMutable(); NULL when index >= 12.
 */
int32_t *motorDisarmedMutable(uint8_t index);
void mixerResetDisarmedMotors(void);
void mixerApplyDisarmedOverride(bool armed, uint16_t *motorUs,
                                uint8_t maxMotors);

/*
 * Disarmed output policy, the single description of what each output domain
 * emits while disarmed.  rcOutputProcess() and controlMotorOutputs() read this
 * table at runtime and the host tests assert it directly, so the behaviour
 * cannot drift from the documented rows.
 *
 * Provenance (official iNav 8.0.0, /home/felix/Downloads/inav):
 *   - motor slots: flight/mixer.c:262-265 seeds motor_disarmed[] from the motor
 *     zero command; flight/mixer.c:505-516 (mixTable) writes motor_disarmed[]
 *     while disarmed.  Project: TARGET_THROTTLE_ZERO_US for the target's slot
 *     zero, then mixerApplyDisarmedOverride() (the motor_disarmed[] port).
 *   - servo slots: flight/servos.c:243-244 constrains each servo to
 *     servoParams min/max only; there is no global zeroing of servo outputs.
 *     Project: a normal mixerApply() pass with the throttle axis forced to 0.
 *   - throttle-mixed servo: flight/servos.c:459-471 (servoMixer), "When not
 *     armed, apply servo low position to all outputs that include a throttle
 *     or stabilized throttle in the mix" -> servo[target] = mincommand.
 *     Project: the target fed by INPUT_RC/STABILIZED_THROTTLE is written to
 *     the min_command parameter (mixerMinCommandUs()).
 */
typedef enum {
    DISARMED_OUTPUT_MOTOR_SLOT = 0,       /* motor slot: zero pulse, then override */
    DISARMED_OUTPUT_SERVO_SLOT,           /* servo slot: mixer output, throttle 0 */
    DISARMED_OUTPUT_THROTTLE_MIXED_SERVO, /* servo fed by throttle: min_command */
    DISARMED_OUTPUT_DOMAIN_COUNT
} disarmedOutputDomain_e;

typedef enum {
    DISARMED_OUTPUT_THROTTLE_ZERO = 0, /* TARGET_THROTTLE_ZERO_US */
    DISARMED_OUTPUT_MIXER_THROTTLE_AXIS_ZERO, /* mixerApply() with axis[3] = 0 */
    DISARMED_OUTPUT_MIN_COMMAND,       /* min_command parameter */
} disarmedOutputAction_e;

typedef struct {
    disarmedOutputDomain_e domain;
    disarmedOutputAction_e action;
    bool applyDisarmedOverride; /* motor slots: run the disarmed override table */
} disarmedOutputPolicy_t;

/* NULL when domain >= DISARMED_OUTPUT_DOMAIN_COUNT. */
const disarmedOutputPolicy_t *disarmedOutputPolicy(disarmedOutputDomain_e domain);

/* min_command parameter in microseconds, i.e. official motorConfig()->mincommand. */
uint16_t mixerMinCommandUs(void);

/*
 * Cached motor commands written by the same control pass that drives the
 * motor slots.  Returns the number of cached entries (<= maxSlots).
 */
uint8_t mixerGetMotorOutputs(uint16_t *out, uint8_t maxSlots);
void mixerSetMotorOutputs(const uint16_t *motorUs, uint8_t count);

/* Q16.16 microseconds -> non-negative iNav wire magnitude, clamped to 1000. */
int16_t mixerRateToWire(q16_t rate);

/* Non-negative iNav wire magnitude 0..1000 -> Q16.16 microseconds. */
bool mixerRateFromWire(int16_t wire, q16_t *rate);
