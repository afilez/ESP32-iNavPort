/*
 * L0 control setpoint shared by the control, mixer and output layers.
 * Contract: docs/fc/v4-control.md section 3.1 (setpoint) and 3.2 (mode).
 *
 * MANUAL callers fill axis[] in Q15 normalized units. STAB/NAV callers fill
 * the angle/rate fields in Q16.16 degrees or degrees per second and leave
 * axesValid false. Throttle is always taken from axis[3].
 */
#pragma once

#include <stdbool.h>

#include "fixed.h"

typedef struct {
    q15_t axis[4];      /* roll, pitch, yaw, throttle; MANUAL path */
    q16_t rollDeg;      /* desired roll, degrees, Q16.16; STAB/NAV */
    q16_t pitchDeg;     /* desired pitch, degrees, Q16.16; iNav nose-down + */
    q16_t yawRateDps;   /* desired yaw rate, deg/s, Q16.16 */
    bool  axesValid;    /* true: use axis[]; false: use the angle fields */
    bool  valid;
} controlSetpoint_t;

typedef enum {
    OUTPUT_MODE_MANUAL,
    OUTPUT_MODE_STAB,
    OUTPUT_MODE_NAV
} outputMode_t;
