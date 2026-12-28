/*
 * O1 - Q16.16 PID in iNav's shape.
 *
 * Provenance:
 *   pidIndex_e  tools/reference/inav-7.1.0-rc1/src/main/flight/pid.h:58-72
 *   pidTerms_t  tools/reference/inav-7.1.0-rc1/src/main/flight/pid.h:82-87   (pid8_t, uint16_t -> q16_t)
 *   pidBank_t   tools/reference/inav-7.1.0-rc1/src/main/flight/pid.h:89-91   (pidBank_t)
 *   pidState_t  tools/reference/inav-7.1.0-rc1/src/main/flight/pid.c:63-108  (pidState_t, floats -> q16_t)
 *   wire scale  tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:716-727  (MSP2_PID, u8, clamped)
 *
 * A pidBank_t is the configuration: one pidTerms_t per pidIndex_e item. The
 * three implemented axes (roll, pitch, yaw) fill PID_ROLL, PID_PITCH and
 * PID_YAW; every other item stays zero until its controller exists.
 *
 * A pidState_t is the runtime state of one axis. It carries no gains: the
 * gains come from the caller's pidTerms_t on every update. The output and
 * integrator limit defaults to the module-wide PID_MIXER_FULL_AUTHORITY_Q16
 * (500 mixer units), which plays the role of iNav's pidSumLimit; every axis now
 * runs in that same +-500 mixer domain, so the limit is the full authority the
 * mixer applies and conditional integration stops where the surface saturates.
 * A zero limit means the module default.
 *
 * All arithmetic goes through F1 (`q16Mul`); no floating point and no local
 * fixed-point primitives. The caller passes the measured rate in deg/s, so the
 * derivative acts on the measurement and a setpoint step does not kick D.
 *
 * Contract: docs/fc/components/o1-pid.md.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "fixed.h"
#include "mixer.h"

/*
 * iNav flight/pid.h:75-80 pidType_e.  The stored value is the enum index; the
 * pid_type parameter uses the same order.
 */
typedef enum {
    PID_TYPE_NONE = 0,
    PID_TYPE_PID,
    PID_TYPE_PIFF,
    PID_TYPE_AUTO,
} pidControllerType_e;

/* iNav pidIndex_e, same items in the same order. */
typedef enum {
    PID_ROLL,
    PID_PITCH,
    PID_YAW,
    PID_POS_Z,
    PID_POS_XY,
    PID_VEL_XY,
    PID_SURFACE,
    PID_LEVEL,
    PID_HEADING,
    PID_VEL_Z,
    PID_POS_HEADING,
    PID_ITEM_COUNT
} pidIndex_e;

/* iNav pid8_t with the uint16 wire range widened to Q16.16. */
typedef struct {
    q16_t P, I, D, FF;
} pidTerms_t;

/* iNav flight/pid.c:96-101 attenuation_t, Q16.16 factors. */
typedef struct {
    q16_t aI;
    q16_t aP;
    q16_t aD;
    uint32_t targetOverThresholdTimeMs; /* |rateTarget| last above 20 % */
} pidAttenuation_t;

/* One axis of runtime state. Reset before first use. */
typedef struct {
    q16_t integ;           /* I accumulator */
    q16_t prevError;       /* last error, Q16.16 loop unit */
    q16_t prevMeasurement; /* last measured rate, deg/s, Q16.16 */
    q16_t prevDterm;       /* last applied D term, loop unit, Q16.16 */
    q16_t limit;           /* per-axis clamp, Q16.16 mixer units; 0 = default */
    q16_t integLimit;      /* frozen |integ| while itermLimitActive */
    pidAttenuation_t attenuation; /* iNav pid.c:96-101, PIFF only */
    bool  itermLimitActive;/* iNav itermLimitActive (pid.c:1087-1096) */
    bool  itermFreezeActive;/* iNav itermFreezeActive (pid.c:113, 1098-1112) */
    bool  initialised;     /* pidStateReset() has run */
} pidState_t;

/* iNav pidBank_t: configuration for every pidIndex_e item. */
typedef struct {
    pidTerms_t pid[PID_ITEM_COUNT];
} pidBank_t;

/*
 * iNav's mixer input domain: every stabilized slot is +-500, and a PID output
 * at that magnitude is full surface authority (flight/servos.c:278-297,
 * main/fc/input_table.c). PID_MIN/MAX in iNav are the same numbers.
 */
#define PID_MIXER_FULL_AUTHORITY 500

/*
 * Module-wide output and integrator limit, Q16.16, in the mixer domain above.
 * Bounds the D term, the I accumulator and the returned sum, like iNav's
 * pidSumLimit. Every fixed-wing axis runs at this full authority, so no axis
 * loses range. PID_TERM_LIMIT_Q16 is kept as the historical name for the same
 * value; both mean 500 << 16, never 100 << 16.
 */
#define PID_MIXER_FULL_AUTHORITY_Q16 \
    ((q16_t)((int32_t)PID_MIXER_FULL_AUTHORITY << 16))
#define PID_TERM_LIMIT_Q16 PID_MIXER_FULL_AUTHORITY_Q16

/* MSP2_PID wire scale: wire = clamp(round(gain * 1000 / 65536), 0, 255). */
#define PID_WIRE_MAX   255
#define PID_WIRE_SCALE 1000

void pidStateReset(pidState_t *state);

/*
 * Set the output and integrator clamp for one axis. The value is Q16.16 mixer
 * units and is accepted only in (0, PID_MIXER_FULL_AUTHORITY_Q16]; anything
 * else restores the module default. pidStateReset() keeps the configured limit
 * so a mode change does not silently widen the axis authority.
 */
void pidStateSetLimit(pidState_t *state, q16_t limit);

/*
 * iNav flight/pid.c:1087-1096 checkItermLimitingActive().  The mixer
 * saturation term does not exist in this firmware, so the caller passes the
 * anti-windup state bit.  The flag is consumed by pidUpdate().
 */
void pidStateSetItermLimitActive(pidState_t *state, bool active);

/*
 * iNav flight/pid.c:1098-1112 checkItermFreezingActive(): the freeze flag
 * stops the integrator from accumulating, independent of the anti-windup
 * limit.  The caller evaluates the bank-angle gate (yaw axis only, PIFF only)
 * and sets it once per tick before the rate controller, as pid.c:1270-1272.
 */
void pidStateSetItermFreezeActive(pidState_t *state, bool active);

/*
 * One update. error is the loop-unit error (deg or deg/s) and rate the measured
 * rate, both Q16.16. dtUs is clamped to 1..100000 us; dtUs == 0 leaves the
 * state untouched and returns the P + I part of the output.
 */
q16_t pidUpdate(pidState_t *state, const pidTerms_t *terms, q16_t error,
                q16_t rate, uint32_t dtUs);

/*
 * iNav flight/pid.c:444-470 calculateFixedWingTPAFactor().  Inputs are the
 * pilot throttle in microseconds, the active control-rate profile's
 * tpa_rate/tpa_breakpoint and getThrottleIdleValue() in microseconds.  The
 * result is Q16.16: 1.0 when TPA is disabled, disarmed or in AUTO TUNE.
 */
typedef struct {
    uint16_t tpaRate;        /* tpa_rate, percent 0..100 */
    uint16_t tpaBreakpoint;  /* tpa_breakpoint, us */
    uint16_t throttleIdle;   /* getThrottleIdleValue(), us */
    bool armed;
    bool autoTune;
} pidFixedWingTpaConfig_t;

q16_t pidFixedWingTPAFactor(const pidFixedWingTpaConfig_t *config,
                            uint16_t throttle);

/*
 * iNav flight/pid.c:531-541 PIFF gain cache.  The pidTerms_t bank byte is the
 * iNav wire gain (0.001 per unit, see pidGainFromWire); the fixed-point
 * multipliers are applied here and the result is normalized by `limit`, the
 * loop's full authority.  Callers pass PID_MIXER_FULL_AUTHORITY_Q16, so the
 * gains are iNav's wire gain divided only by the multiplier.
 */
typedef struct {
    q16_t kP;
    q16_t kI;
    q16_t kD;
    q16_t kFF;
} pidFixedWingGains_t;

void pidFixedWingGainsUpdate(pidFixedWingGains_t *gains,
                             const pidTerms_t *terms, q16_t limit,
                             q16_t tpaFactor);

/*
 * iNav flight/pid.c:753-790 fwRateAttenuation() and :791-819
 * pidApplyFixedWingRateController().
 *
 * maxRate is stabilized.rates[axis] * 10 in deg/s, Q16.16.  The three
 * fw_iterm_lock_* fields are the settings of the same names
 * (settings.yaml:2478-2493); itermLimitPercent is pid_iterm_limit_percent
 * (settings.yaml:2197-2200).  nowMs feeds the stick-deflection window.
 *
 * The D term acts on the measurement (state->prevMeasurement), so a setpoint
 * step does not kick it.  The integrator is held while state->itermLimitActive
 * (the 3.3 anti-windup freeze) is set.
 */
typedef struct {
    q16_t maxRate;
    uint16_t itermLockTimeMaxMs;
    uint8_t itermLockRateLimit;
    uint8_t itermLockEngageThreshold;
    uint16_t itermLimitPercent;
} pidFixedWingRateConfig_t;

q16_t pidApplyFixedWingRateController(pidState_t *state,
                                      const pidFixedWingGains_t *gains,
                                      q16_t rateTarget, q16_t rate,
                                      uint32_t dtUs, uint32_t nowMs,
                                      const pidFixedWingRateConfig_t *config);

/* Same controller with the P+FF sum exposed for the AUTO TUNE hook, in this
 * loop's units clamped to the axis authority.  iNav passes the same sum to
 * autotuneFixedWingUpdate() (flight/pid.c:828-830). */
q16_t pidApplyFixedWingRateControllerEx(pidState_t *state,
                                        const pidFixedWingGains_t *gains,
                                        q16_t rateTarget, q16_t rate,
                                        uint32_t dtUs, uint32_t nowMs,
                                        const pidFixedWingRateConfig_t *config,
                                        q16_t *pffOut);

/*
 * pidState_t.integ and pidState_t.limit now live in the same +-500 mixer
 * domain as iNav's errorGyroIf/getAxisIterm() (flight/pid.c:410-413, 807-819),
 * so the two conversions below are the identity when limit is the full
 * authority.  They stay as the named seam because callers may still pass a
 * narrower per-axis limit, and keeping one conversion point makes a 5-unit
 * autotrim step mean the same fraction of authority either way.
 */

/* loop units -> iNav mixer units (+-500 full authority). 0 when limit <= 0. */
q16_t pidItermToMixerUnits(q16_t integ, q16_t limit);

/* iNav mixer units -> loop units. 0 when limit <= 0. */
q16_t pidMixerUnitsToIterm(q16_t units, q16_t limit);

/*
 * iNav flight/pid.c:399-403 pidReduceErrorAccumulators(): subtract the applied
 * mixer-unit step from the accumulator and from its freeze limit.  No clamp,
 * matching iNav.
 */
void pidReduceErrorAccumulator(pidState_t *state, int16_t deltaMixerUnits);

/* Q16.16 gain <-> MSP2_PID uint8 wire value; round-trips for every 0..255. */
uint8_t pidGainToWire(q16_t gain);
q16_t pidGainFromWire(uint8_t wire);

/*
 * iNav pidRcCommandToAngle() (tools/reference/inav-7.1.0-rc1/src/main/flight/pid.c:405-409) as an
 * integer map: stick is +-500, maxInclination is decidegrees, the result is
 * decidegrees. The single expression truncates toward zero, which is what the
 * plan fixes for maxIncl=500/stick=1 -> 1 and maxIncl=450/stick=+-1 -> 0.
 */
int16_t pidRcCommandToAngle(int16_t stick, int16_t maxInclination);

/*
 * iNav pidRcCommandToRate(): stick +-500 -> rate in deg/s.  The stored rate
 * is in tens of deg/s, so full stick is rate * 10.  This is a different unit
 * from pidRcCommandToAngle(); HORIZON must use this one.
 */
q16_t pidRcCommandToRate(int16_t stick, uint8_t rate);

/*
 * iNav flight/pid.h:46 FP_PID_LEVEL_P_MULTIPLIER = 1 / 6.56 = 25 / 164.  The
 * exact ratio is applied in one integer expression so the result matches the
 * iNav float within one Q16.16 LSB; a pre-rounded Q16 gain would lose up to
 * 15 LSB at a 30 deg error.
 */
#define PID_FW_LEVEL_P_MULTIPLIER_NUM 25
#define PID_FW_LEVEL_P_MULTIPLIER_DEN 164

/*
 * iNav flight/pid.c:596-636 computePidLevelTarget(): stick (+-500) -> angle
 * target in decidegrees through pidRcCommandToAngle(), minus the fixed-wing
 * pitch trim on the pitch axis.  The target and the project pitch are iNav
 * positive nose-down; fixedWingLevelTrim is positive nose-up, so iNav
 * subtracts it (pid.c:629) and so does this port.  iNav does not clamp the
 * result after the trim, so neither does this port; the caller's rate target
 * clamp still bounds the loop.
 */
int16_t pidLevelComputeTarget(int16_t stick, int16_t maxInclination,
                              bool pitchAxis, int32_t pitchTrimDecidegrees);

/*
 * iNav flight/pid.c:604-612 automatic pitch down in ANGLE mode:
 *
 *   angleTarget += scaleRange(MAX(0, cruise_throttle - rcCommand[THROTTLE]),
 *                             0, cruise_throttle - PWM_RANGE_MIN,
 *                             0, fw.minThrottleDownPitchAngle);
 *
 * Returns the pitch-target addition in decidegrees, iNav's positive
 * nose-down frame, and 0 at or above cruise throttle or when the parameter
 * is 0.  scaleRange() (common/maths.c:222-226) uses integer division, so the
 * proportional part truncates toward zero here as well.
 *
 * iNav does not guard cruise_throttle == PWM_RANGE_MIN, where its srcMax is 0
 * and scaleRange() divides by zero; the parameter minimum is 1000 us, so that
 * corner is reachable.  This port returns 0 there, the limit of the mapping
 * as the source span collapses.
 */
#define PID_THROTTLE_RANGE_MIN 1000
int16_t pidLevelThrottlePitchDown(int16_t throttleUs, int16_t cruiseThrottleUs,
                                  int16_t minThrottleDownPitchDecideg);

/*
 * iNav flight/pid.c:564-584 calcHorizonRateMagnitude(), Q16.16 0..1.
 *
 * The most deflected roll/pitch stick (|stick|, clamped to 0..500) is scaled
 * by 1/500 and compared with fw_d_level/100: below the transition point the
 * blend grows linearly from 0, at and above it the blend is 1 (pure rate).
 *
 * iNav divides by the transition point even when it is 0, which yields NaN
 * there; this port returns 1 for any deflection and 0 for centred sticks so
 * fw_d_level = 0 selects the rate path without a division by zero.
 */
q16_t pidHorizonRateMagnitude(int16_t rollStick, int16_t pitchStick,
                              uint8_t dLevel);

/* PT1 state of the level rate target, deg/s Q16.16. */
typedef struct {
    q16_t state;
    bool initialised;
} pidLevelFilter_t;

void pidLevelFilterReset(pidLevelFilter_t *filter);

/*
 * iNav flight/pid.c:636-682 pidLevel(): angle error in degrees -> rate target
 * in deg/s, angleError * (pLevel * FP_PID_LEVEL_P_MULTIPLIER), clamped to
 * +-maxRateDps.  A non-zero iLevelHz runs the PT1 low-pass of the same lines
 * (RC = 1 / (2*pi*f), alpha = dt / (RC + dt), clamped to 0..1); fw_i_level = 0
 * disables the filter, as an unset iNav I8[PID_LEVEL] does.
 */
q16_t pidLevelRateTarget(pidLevelFilter_t *filter, q16_t angleErrorDeg,
                         uint8_t pLevel, uint8_t iLevelHz, q16_t maxRateDps,
                         uint32_t dtUs);

/* iNav pidLevel() HORIZON blend: (1 - h) * angle + h * raw, h in Q16.16 0..1. */
q16_t pidLevelHorizonBlend(q16_t angleRateTarget, q16_t rawRateTarget,
                           q16_t horizonRateMagnitude);

/*
 * PG_PID_PROFILE payload: iNav pidProfile_t.bank_mc/bank_fw plus the attitude
 * and fixed-wing limits this firmware ports.  The bank layout is iNav's
 * (pidBank_t = one pidTerms_t per pidIndex_e item); a term is Q16.16 here, so
 * pidGainFromWire()/pidGainToWire() are the only MSP2_PID scale.
 *
 *   bank_mc / bank_fw           iNav pidProfile_t.bank_mc / bank_fw.
 *   max_angle_inclination       roll and pitch, decidegrees.
 *   fixedWingReferenceAirspeed  cm/s.
 *   pidControllerType           iNav pidProfile_t.pidControllerType.
 *
 * iNav pidBank() (flight/pid.c:1377-1383) selects bank_fw for PID_TYPE_PIFF
 * and bank_mc otherwise, using the resolved controller type (AUTO already
 * evaluated by pidControllerTypeSelect()).
 */
#define MAX_PID_PROFILE_COUNT 3

typedef struct {
    pidBank_t bank_mc;
    pidBank_t bank_fw;
    int16_t max_angle_inclination[2];
    int16_t fixedWingReferenceAirspeed;
    uint8_t pidControllerType; /* iNav pidProfile_t.pidControllerType */
} pidProfile_t;

/* iNav pidBank()/pidBankMutable(); resolvedType is never PID_TYPE_AUTO. */
const pidBank_t *pidProfileBank(const pidProfile_t *profile,
                                pidControllerType_e resolvedType);
pidBank_t *pidProfileBankMutable(pidProfile_t *profile,
                                 pidControllerType_e resolvedType);

/* pidTerms_t field selector (P/I/D/FF = 0..3, the pidIndex_e term order). */
q16_t *pidBankTerm(pidBank_t *bank, uint8_t axis, uint8_t term);
const q16_t *pidBankTermConst(const pidBank_t *bank, uint8_t axis,
                              uint8_t term);

/* int32 alignment rounds 359 -> 360; the PG wire layout is that padded size. */
_Static_assert(sizeof(pidProfile_t) == 360,
               "pidProfile_t must match the PG block width table");

/*
 * iNav flight/pid.c:1338-1348: AUTO picks PIFF on AIRPLANE/BOAT/ROVER and PID
 * on every other platform; an explicit value is used unchanged.
 */
pidControllerType_e pidControllerTypeSelect(pidControllerType_e configured,
                                            flyingPlatformType_e platform);

extern pidProfile_t pidProfiles[MAX_PID_PROFILE_COUNT];
