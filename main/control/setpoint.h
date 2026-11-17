/*
 * L0 control setpoint shared by the control, mixer and output layers.
 * Contract: docs/fc/v4-control.md section 3.1 (setpoint) and 3.2 (mode).
 *
 * One domain for axis[] (control P2, plan fc-control-config-geozone-remediation
 * Task C2):
 *
 *   Field        Type           Unit/range                       Producer
 *   ----------------------------------------------------------------------
 *   axis[0] roll q15_t storage   signed iNav command domain,     controlComputeRcCommand()
 *                                +-500                           or PID
 *   axis[1] pitch q15_t          +-500                           same
 *   axis[2] yaw   q15_t          +-500, already negated at       same
 *                                controlComputeRcCommand()
 *   axis[3] throttle q15_t       Q15 0..1 (controlCommandThrottleQ15())  same
 *   axesValid    bool            true when axis[0..2] are valid  manual (and STAB
 *                                                                from Task C3)
 *   valid        bool            whole setpoint usable           caller
 *
 * No module may re-derive axis[0..2] from the sticks or rescale them: the only
 * sticks-to-command conversion is controlComputeRcCommand(), which applies
 * iNav's yaw negation (fc_core.c:392) exactly once.  STAB/NAV callers that
 * still express the command as angles/rates fill rollDeg/pitchDeg/yawRateDps
 * in Q16.16 degrees or degrees per second and leave axesValid false.
 * Throttle is always taken from axis[3].
 */
#pragma once

#include <stdbool.h>

#include "fixed.h"

typedef struct {
    /* 0..2: signed iNav rcCommand, -500..+500 (yaw already negated);
     * 3: throttle, Q15 0..1. */
    q15_t axis[4];
    q16_t rollDeg;      /* desired roll, degrees, Q16.16; STAB/NAV */
    q16_t pitchDeg;     /* desired pitch, degrees, Q16.16; iNav nose-down + */
    q16_t yawRateDps;   /* desired yaw rate, deg/s, Q16.16 */
    bool  axesValid;    /* true: axis[0..2] hold the command domain */
    bool  valid;
} controlSetpoint_t;

typedef enum {
    OUTPUT_MODE_MANUAL,
    OUTPUT_MODE_STAB,
    OUTPUT_MODE_NAV
} outputMode_t;
