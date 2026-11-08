/*
 * N6 - altitude hold.
 *
 * Contract: docs/fc/components/n6-altitude-hold.md sections 3, 4 and 5.
 *
 * Units follow the session contract: altitude is int32 centimetres, positive
 * up and relative to home; the climb command is Q16.16 centimetres per second.
 * All arithmetic is integer; no float or double is used.
 *
 * The component produces a climb command and a throttle value.  It never
 * writes PWM and never changes attitude.  The integration layer may convert
 * climbCmd into a pitch target; an N5 pitch command keeps priority.
 *
 * The three leading fields are the documented section 3 layout.  The fields
 * after them are the state this component must keep for the task and are
 * appended so the documented order is unchanged.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "fixed.h"
#include "sensors/bmp180.h"

/* A target smaller than any real altitude means "capture the current altitude
 * on the first valid sample" (section 5: target not set). */
#define ALT_HOLD_TARGET_UNSET INT32_MIN

#define ALT_HOLD_TIMEOUT_MS        2000U
#define ALT_HOLD_MAX_CLIMB_CMS     300
#define ALT_HOLD_MAX_ERROR_CM      50000
#define ALT_HOLD_DEADBAND_CM       50
#define ALT_HOLD_BASE_THROTTLE_Q16 ((q16_t)32768)

typedef struct {
    int32_t targetAltCm;     /* target altitude above home, cm */
    q16_t   climbCmd;        /* climb command, Q16.16 cm/s */
    int32_t homeAltCm;       /* home altitude, cm */

    /* Extensions: appended after the documented section 3 fields. */
    q16_t    baseThrottle;   /* throttle used when the loop is disabled, Q16.16 */
    int32_t  filteredAltCm;  /* low-pass filtered altitude, cm */
    q16_t    verticalSpeed;  /* low-pass filtered vertical speed, Q16.16 cm/s */
    int64_t  integralCmMs;   /* PI integrator, cm * ms */
    uint32_t lastSampleMs;   /* timestamp of the last accepted sample */
    bool     haveAltitude;   /* filter state is valid */
    bool     haveTimestamp;  /* lastSampleMs is valid */
    bool     homeSet;        /* homeAltCm has been captured */
    bool     targetSet;      /* targetAltCm holds a real target */
    int32_t  lastTargetCm;   /* target seen on the previous update */
} altitudeHold_t;

void altitudeInit(altitudeHold_t *a, int32_t targetAltCm);
void altitudeSetHome(altitudeHold_t *a, int32_t homeAltCm);
/* Select a new hold target (cm above home).  The next update resets the
 * integrator, matching iNav's target-change behavior. */
void altitudeSetTarget(altitudeHold_t *a, int32_t targetAltCm);
void altitudeUpdate(altitudeHold_t *a, const baroSample_t *baro,
                    q16_t *throttleOut);

/*
 * iNav getEstimatedActualVelocity(Z) equivalent: a low-pass filtered baro
 * climb that does not depend on the altitude-hold target or home.  valid is
 * false until the first sample and after ALT_HOLD_TIMEOUT_MS without one.
 */
void altBaroClimbReset(void);
void altBaroClimbUpdate(const baroSample_t *baro);
q16_t altBaroClimbCms(void);
bool altBaroClimbValid(void);
