/*
 * O4 - failsafe service.
 *
 * Aggregates RC link, IMU and navigation health into one request that the
 * output layer (O3) uses as an override. It never writes PWM and never arms
 * anything.
 *
 * Contract: docs/fc/components/o4-failsafe.md sections 3, 4 and 5.
 * The component document names main/control/failsafe.h; this build keeps the
 * module next to the RC/output layer as required by the integration task, so
 * the public interface below is unchanged.
 *
 * Configuration shape follows iNav 6.0 src/main/flight/failsafe.h
 * (failsafeConfig_t, lines 32-46; failsafeProcedure_e, lines 119-123). The
 * implementation is project-local: the parameter store replaces iNav's
 * PG_REGISTER binding.  The four configured procedures are latched and exposed
 * to the output layer; the minimum-distance alternate uses the GPS context the
 * caller supplies through failsafeSetGpsContext().
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "rc_channels.h"
#include "target_config.h"

#ifndef TARGET_RC_FAILSAFE_MS
#define TARGET_RC_FAILSAFE_MS 100u
#endif

/* Documented IMU age limit, ms (o4-failsafe.md section 3.1). */
#define FAILSAFE_IMU_TIMEOUT_MS 200u

/* iNav stores its failsafe delays in tenths of a second. */
#define FAILSAFE_MS_PER_DECISECOND 100u

/*
 * iNav 6.0 flight/failsafe.h:32-46 field order and names. The project keeps
 * the same layout so a future Configurator-facing parameter list stays
 * recognisable. Fields not consumed by this implementation are still stored
 * and persisted.
 */
typedef struct {
    uint16_t failsafe_throttle_low_delay;       /* tenths of a second */
    uint8_t failsafe_delay;                     /* tenths of a second */
    uint8_t failsafe_recovery_delay;            /* tenths of a second */
    uint8_t failsafe_off_delay;                 /* tenths of a second */
    uint8_t failsafe_procedure;                 /* failsafeProcedure_e */
    int16_t failsafe_fw_roll_angle;             /* deci-degrees */
    int16_t failsafe_fw_pitch_angle;            /* deci-degrees */
    int16_t failsafe_fw_yaw_rate;               /* degrees per second */
    uint16_t failsafe_stick_motion_threshold;   /* RC stick motion delta */
    uint16_t failsafe_min_distance;             /* centimetres; 0 = off */
    uint8_t failsafe_min_distance_procedure;    /* failsafeProcedure_e */
    int16_t failsafe_mission_delay;             /* seconds; -1 = never */
} failsafeConfig_t;

/* iNav 6.0 flight/failsafe.h:119-123. */
typedef enum {
    FAILSAFE_PROCEDURE_AUTO_LANDING = 0,
    FAILSAFE_PROCEDURE_DROP_IT,
    FAILSAFE_PROCEDURE_RTH,
    FAILSAFE_PROCEDURE_NONE
} failsafeProcedure_e;

/*
 * Live failsafe configuration. failsafeInit() refreshes it from the parameter
 * store; the built-in values match main/config/param_defaults.c and are used
 * by reduced host targets that link this module without the store.
 */
extern failsafeConfig_t s_failsafeConfig;

/* RC loss is latched by TARGET_RC_FAILSAFE_MS (documented by B1).  LINK_LOST
 * holds safe output while the condition is confirmed; FAILSAFE is the same
 * safe output after the confirmation window, and RECOVERING holds safe output
 * until one fresh valid frame has been seen for the recovery window.  Both
 * windows come from s_failsafeConfig; the macros below name the boot values
 * used by the existing tests and documentation. */
#define FAILSAFE_CONFIRM_MS  TARGET_RC_FAILSAFE_MS
#define FAILSAFE_RECOVERY_MS TARGET_RC_FAILSAFE_MS

typedef struct {
    bool rcLost;
    bool imuUnhealthy;  /* advisory only; never requests failsafe */
    bool navFault;
} failsafeRequest_t;

/* iNav flight/failsafe.c:363-367 GPS inputs for the minimum-distance
 * alternate procedure.  The navigation layer supplies them; this module never
 * reads GNSS or position itself. */
typedef struct {
    bool gpsFix;            /* SENSOR_GPS && GPS_FIX */
    bool homeSet;           /* GPS_FIX_HOME */
    uint32_t distanceToHomeCm;
} failsafeGpsContext_t;

typedef enum {
    FAILSAFE_STATE_OK = 0,
    FAILSAFE_STATE_LINK_LOST,
    FAILSAFE_STATE_RECOVERING,
    FAILSAFE_STATE_FAILSAFE
} failsafeState_t;

typedef struct {
    failsafeRequest_t request;
    failsafeState_t state;
} failsafeVerdict_t;

/*
 * Pure evaluation of the documented inputs. NULL inputs are unhealthy.
 * Zero or backwards time produces an age of 0, so it never trips the timeout.
 * The RC-loss age limit is s_failsafeConfig.failsafe_delay tenths of a second.
 */
failsafeRequest_t failsafeEvaluate(const rcChannels_t *rc,
                                   uint32_t nowMs,
                                   bool imuValid,
                                   uint32_t imuTimestampMs);

/* Stateful service used by the 100 Hz control slot. No side effects outside
 * its own state. */
void failsafeInit(void);

/* GPS context consumed when the failsafe procedure is latched.  A NULL
 * pointer clears it; failsafeInit() resets it as well. */
void failsafeSetGpsContext(const failsafeGpsContext_t *ctx);

failsafeVerdict_t failsafeUpdate(const rcChannels_t *rc,
                                 uint32_t nowMs,
                                 bool imuValid,
                                 uint32_t imuTimestampMs,
                                 bool navFault);

/* Last state latched by failsafeUpdate(); OK before the first update. */
failsafeState_t failsafeGetState(void);

/*
 * Read-only procedure the service is executing.  Before the confirmation
 * window latches FAILSAFE this is the configured failsafe_procedure; at
 * LINK_LOST->FAILSAFE the value is latched exactly like iNav
 * failsafeSetActiveProcedure() (flight/failsafe.c:234-236), so a later
 * parameter write cannot silently change the active procedure.
 */
failsafeProcedure_e failsafeGetActiveProcedure(void);

/*
 * True only when the confirmation window has latched FAILSAFE and the active
 * procedure is the requested one.  LINK_LOST/RECOVERING/OK and every other
 * procedure stay false.
 */
bool failsafeProcedureActive(failsafeProcedure_e procedure);

/*
 * iNav flight/failsafe.c:191-195 failsafeMayRequireNavigationMode() reduced to
 * the confirmed state.  The active procedure is the one latched from the
 * configured or minimum-distance selection, so only a latched RTH procedure
 * requests navigation.  LINK_LOST/RECOVERING/OK and every non-RTH procedure
 * stay false.
 */
bool failsafeNavigationActive(void);

/*
 * NAV owner for the two independent RTH requesters.  A confirmed failsafe
 * procedure that needs navigation (RTH or AUTO_LANDING) takes precedence over
 * the pilot's BOXNAVRTH selection; DROP_IT never owns NAV; NONE leaves the
 * selection untouched because iNav's do-nothing procedure does not take
 * control.  This is the recorded requester, not a procedure selector.
 */
typedef enum {
    FAILSAFE_NAV_OWNER_NONE = 0,
    FAILSAFE_NAV_OWNER_RC_MODE,
    FAILSAFE_NAV_OWNER_FAILSAFE
} failsafeNavOwner_t;

failsafeNavOwner_t failsafeResolveNavOwner(bool rcModeRthActive);

/*
 * iNav flight/failsafe.c:327-341 failsafeCheckStickMotion().  NULL or missing
 * roll/pitch/yaw channels read as no motion.  A zero threshold disables the
 * check (always moving), exactly like iNav.
 */
bool failsafeSticksMoving(const rcChannels_t *rc);

/* True when the request asks the output layer to fail safe: RC lost or a
 * navigation fault. IMU health is advisory only. */
bool failsafeRequestActive(const failsafeRequest_t *request);
