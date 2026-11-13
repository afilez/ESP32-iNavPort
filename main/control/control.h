/*
 * O5 - control service.
 *
 * Runs the 100 Hz mode dispatch, the STAB angle/rate cascade and the rate PID
 * instances, then hands one setpoint (or NULL in MANUAL) to the output layer.
 * It never writes PWM; rc_output.c remains the only output writer.
 *
 * Contract: docs/fc/components/o5-control-service.md sections 3, 4 and 5.
 *
 * The 100 Hz slot supplies the RC frame and the M4 attitude snapshot through
 * controlProcess(rc, attitude, dtUs).  The O4 service is consulted through its
 * public phase/control queries.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "attitude/attitude.h"
#include "pid.h"
#include "rc/failsafe.h"
#include "rc/rc_channels.h"
#include "setpoint.h"

/*
 * Reset defaults shared by the control service and config/pg.c, which uses them
 * as the pidProfiles factory values.  Q16.16, matching pidTerms_t and the axis
 * authority the mixer applies.
 */
#define CONTROL_DEFAULT_ANGLE_KP_Q16   ((q16_t)(4L << 16))
/* iNav 8.0 settings.yaml max_angle_inclination_rll/pit default 450 each. */
#define CONTROL_DEFAULT_ROLL_LIMIT_Q16 ((q16_t)(45L << 16))
#define CONTROL_DEFAULT_PITCH_LIMIT_Q16 ((q16_t)(45L << 16))
#define CONTROL_DEFAULT_YAW_LIMIT_Q16  ((q16_t)(100L << 16))
#define CONTROL_DEFAULT_RATE_LIMIT_Q16 ((q16_t)(200L << 16))

#define CONTROL_DEFAULT_ROLL_P_Q16     ((q16_t)3277)
#define CONTROL_DEFAULT_ROLL_I_Q16     ((q16_t)6554)
#define CONTROL_DEFAULT_ROLL_D_Q16     ((q16_t)0)
#define CONTROL_DEFAULT_ROLL_FF_Q16    ((q16_t)0)
#define CONTROL_DEFAULT_PITCH_P_Q16    ((q16_t)3277)
#define CONTROL_DEFAULT_PITCH_I_Q16    ((q16_t)6554)
#define CONTROL_DEFAULT_PITCH_D_Q16    ((q16_t)0)
#define CONTROL_DEFAULT_PITCH_FF_Q16   ((q16_t)0)
#define CONTROL_DEFAULT_YAW_P_Q16      ((q16_t)19661)
#define CONTROL_DEFAULT_YAW_I_Q16      ((q16_t)6554)
#define CONTROL_DEFAULT_YAW_D_Q16      ((q16_t)0)
#define CONTROL_DEFAULT_YAW_FF_Q16     ((q16_t)0)

bool controlInit(void);

/*
 * iNav setConfigProfile(): activate the PID profile, switch the live control
 * rate profile to the same index and reload the control-law gain cache.
 * Out-of-range indexes are ignored so a corrupt stored index cannot select a
 * profile that does not exist.
 *
 * main/fc/controlrate_profile.c keeps a private copy of the rate profile, so
 * the rate switch has to happen here even though both arrays are PG blocks.
 */
void setConfigProfile(uint8_t index);

/*
 * The single PG -> gain-cache converter.  Copies pidProfiles[active] into a
 * pidBank_t and applies it through controlSetPidBank().  controlSetPidBank()
 * never reads the PG itself, so every writer of pidProfiles[] must call this
 * afterwards: setConfigProfile(), mspFcStorePidBank() and (TODO 9)
 * processRcAdjustments().
 */
void controlLoadPidProfile(void);

/*
 * Auto Tune gain mirror: copy the active PG bank into the live term cache
 * without resetting the PID state.  iNav's schedulePidGainsUpdate() only
 * recomputes coefficients; controlLoadPidProfile() is the resetting profile
 * switch path.
 */
void controlReloadPidGains(void);

/* MSP_SET_RESET_CURR_PID (219): reset the active PID profile only, then reload
 * the live gains. */
void controlResetPidProfile(void);

/*
 * The controller the active profile and mixer platform resolve to.  AUTO picks
 * PIFF on AIRPLANE/BOAT/ROVER and PID elsewhere; an explicit pid_type wins.
 * iNav flight/pid.c:1338-1348.
 */
pidControllerType_e controlPidControllerType(void);

/*
 * Attitude and yaw-rate authority in Q16.16: roll/pitch in degrees, yaw in
 * degrees per second.  Read from the active pidProfile and control-rate
 * profile.  A NULL out parameter is ignored.
 */
void controlGetLimits(q16_t *rollDeg, q16_t *pitchDeg, q16_t *yawRateDps);

/*
 * Live runtime snapshot of one rate PID axis, Q16.16.  rateSp and rateMeasured
 * are deg/s, output is the PID sum clamped downstream by the axis authority and
 * integ is the I accumulator carried in pidState_t.  Read-only: the CLI uses it
 * to watch integral wind-up on the bench.
 */
typedef struct {
    q16_t rateSp;
    q16_t rateMeasured;
    q16_t output;
    q16_t integ;
} controlPidAxisDebug_t;

typedef struct {
    controlPidAxisDebug_t roll;
    controlPidAxisDebug_t pitch;
    controlPidAxisDebug_t yaw;
    bool valid; /* controlRunAttitudeLoop() has run since the last reset */
} controlPidDebug_t;

/* Returns false for a NULL out or before controlInit(); *out is only written
 * when out is non-NULL. */
bool controlGetPidDebug(controlPidDebug_t *out);

/*
 * P4 continuous servo autotrim source.  The three rate setpoints and the three
 * integrators are the quantities iNav reads through getTotalRateTarget()
 * (flight/pid.c:405-408) and getAxisIterm() (flight/pid.c:410-413); `limit` is
 * the matching pidState_t.limit so the caller can convert the integrator into
 * iNav's +-500 mixer domain with pidItermToMixerUnits().  Q16.16 throughout.
 * valid mirrors controlPidDebug_t.valid: false before the attitude loop ran.
 */
typedef struct {
    q16_t rateSp[3];
    q16_t iterm[3];
    q16_t limit[3];
    bool  valid;
} controlAutotrimState_t;

bool controlGetAutotrimState(controlAutotrimState_t *out);

/*
 * iNav flight/pid.c:399-403 pidReduceErrorAccumulators() for one axis: the
 * mixer-unit delta is converted back to this project's loop units and
 * subtracted from the accumulator and its freeze limit.
 */
void controlReducePidAccumulator(pidIndex_e axis, int16_t deltaMixerUnits);

/*
 * Hand the N5 navigation setpoint to the control service. The 10 Hz nav slot
 * calls this after every navUpdate. The setpoint is used only in NAV mode;
 * rollDeg/pitchDeg are desired angles, yawRateDps is a desired rate and the
 * throttle is axis[3] in Q15.
 *
 * A NULL or invalid setpoint, or one not refreshed within
 * CONTROL_NAV_TIMEOUT_MS, makes NAV fall back to MANUAL. NAV runs the same
 * angle/rate PID path as STAB and then calls the output layer.
 */
#define CONTROL_NAV_TIMEOUT_MS 250U
void controlSetNavSetpoint(const controlSetpoint_t *setpoint);

/* iNav rcCommand capture: RPY -500..+500, throttle 1000..2000 us. */
void controlComputeRcCommand(const rcChannels_t *rc, outputMode_t mode,
                             failsafeRcCommand_t *out);

/* One 100 Hz step. rc or attitude may be NULL. dtUs is the elapsed time from
 * the scheduler and is passed unchanged to the PID instances. */
void controlProcess(const rcChannels_t *rc,
                    const attitudeSnapshot_t *attitude,
                    uint32_t dtUs);

void controlSetMode(outputMode_t mode);
outputMode_t controlGetMode(void);

/* Last RC command throttle in microseconds (iNav getThrottlePercent source). */
uint16_t controlGetThrottleUs(void);

/* Active PID profile's fixed-wing reference airspeed, cm/s. */
int16_t controlGetFixedWingReferenceAirspeed(void);

/*
 * iNav flight/pid.c:390-398 pidResetErrorAccumulators() over roll, pitch and
 * yaw.  The anti-windup state machine calls it on the paths where iNav resets
 * the integrators.
 */
void controlResetPidAccumulators(void);

/*
 * iNav flight/pid.c:1087-1096 checkItermLimitingActive(), without the mixer
 * saturation term.  Called once per control tick before controlProcess() so
 * the freeze applies to the attitude loop of the same tick.
 */
void controlSetItermLimitActive(bool active);

/*
 * Copy the live gain bank for MSP2_PID. The whole PID_ITEM_COUNT array is
 * written: PID_ROLL, PID_PITCH and PID_YAW carry the gains in use, every other
 * pidIndex_e item stays zero because the service has no controller for it.
 * Returns false before controlInit().
 */
bool controlGetPidBank(pidBank_t *out);

/*
 * Replace the live gains from `bank`. Only PID_ROLL, PID_PITCH and PID_YAW are
 * used; the remaining pidIndex_e items are ignored, so a full-bank write from
 * MSP2_SET_PID cannot enable an axis the service does not run.
 *
 * The values are Q16.16 and are applied as-is: the caller converts the
 * MSP2_SET_PID wire byte through pidGainFromWire(), so no second gain scale is
 * invented here. An axis whose terms differ from the live values is
 * reconfigured through the same path as controlInit(), which resets that axis'
 * runtime state: a stale integral term must not contradict the new gains. An
 * axis whose terms are unchanged keeps its runtime state, so rewriting the same
 * bank does not disturb the running loop.
 *
 * Returns false for a NULL bank or before controlInit(), and leaves the live
 * bank untouched.
 */
bool controlSetPidBank(const pidBank_t *bank);

/*
 * MSP2_PID projection of pidProfiles[active].  Snapshot copies the three
 * implemented axes out of the active profile; store writes only those axes of
 * the active profile and never touches pidProfiles[0] unless it is active.
 * Neither function changes the live gain cache: store callers follow up with
 * controlLoadPidProfile().
 */
bool controlSnapshotPidProfile(pidBank_t *out);
bool controlStorePidProfile(const pidBank_t *bank);
