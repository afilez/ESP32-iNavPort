/* SPDX-License-Identifier: GPL-3.0 */

/*
 * Rate dynamics (control P4).
 *
 * Provenance: iNav 8.0.0 src/main/flight/rate_dynamics.c — calculateK()
 * (lines 29-47) and applyRateDynamics() (lines 49-84).  The exact symbol range
 * is verified in tools/reference/inav-8.0.0-locations.md ("flight/
 * rate_dynamics.c" table: applyRateDynamics 49-84).  The call site follows iNav
 * fc/core.c:401-419 (the plan's 401-409 is a sub-range: the three ROLL/PITCH/
 * YAW applyRateDynamics() calls are at 408, 412, 416 and the else-block closes
 * at 419): after the sticks-to-command conversion and only outside MANUAL_MODE.
 *
 * The official float pipeline is
 *
 *   pct   = |rc| / 500                                    (0 at center, 1 at end)
 *   pterm = (1-pct)*rc*sensCenter/100 + pct*rc*sensEnd/100
 *   error = rc - (pterm + iterm)
 *   iterm += (1-pct)*error*K(correctionCenter, dT)
 *          + pct*error*K(correctionEnd, dT)
 *   rc    = pterm + iterm
 *   dterm = (1-pct)*(last-rc)*K(weightCenter, dT)
 *         + pct*(last-rc)*K(weightEnd, dT)
 *   rc   += dterm;  last = rc
 *
 * This port evaluates the same expression in integers.  K(c, dT) is an exact
 * rational: with k = c/100 and dT = dtUs/1e6 s,
 *
 *   calculateK(k, dT) = k / (62.5*dT*(1-k) + k)
 *                     = 2000000*c / (125*dtUs*(100-c) + 2000000*c)
 *
 * (multiply numerator and denominator by 2 to clear the 62.5).  Both that
 * rational and the pterm rational over 500*100 are evaluated in Q32.32
 * (2^-32 command units) with round-to-nearest, and the per-axis iterm/last
 * state is kept at the same Q32.32 resolution, so the tick-to-tick error is
 * far below one Q16 LSB.
 *
 * Rounding rule:
 *   - Q32.32 ratios (K, pterm, weighted terms) round half away from zero.
 *   - the Q32.32 -> Q16.16 return value rounds half away from zero;
 *   - control.c converts Q16.16 -> int16 by truncating toward zero, which is
 *     the official `(int)` cast at the return of applyRateDynamics().
 *
 * State: per-axis `iterm` and `lastRcCommandData`, exactly the official FASTRAM
 * arrays.  With the shipped defaults (100/100/10/10/0/0) the official guard is
 * false, so the function is a bit-exact identity and mutates no state.
 */
#pragma once

#include <stdint.h>

#include "math/fixed.h"

/* Official ROLL/PITCH/YAW indexes; the arrays are [3]. */
#define RATE_DYNAMICS_AXIS_COUNT 3

/*
 * One applyRateDynamics() call.  rcCommand is iNav's command domain
 * (-500..+500 by construction; the official code does not clamp it either),
 * dtUs is the control tick in microseconds and axis is ROLL/PITCH/YAW.
 * Returns the recalculated command in Q16.16.  An out-of-range axis is
 * returned as the identity in Q16.16 without touching any state.
 */
q16_t rateDynamicsApply(int32_t rcCommand, uint8_t axis, uint32_t dtUs);

/* Clear the per-axis iterm/last state.  iNav never resets it; the control
 * service and the tests call this explicitly on a cold start. */
void rateDynamicsReset(void);

/* Test/debug introspection: the live per-axis state in Q16.16. */
q16_t rateDynamicsGetIterm(uint8_t axis);
q16_t rateDynamicsGetLastCommand(uint8_t axis);
