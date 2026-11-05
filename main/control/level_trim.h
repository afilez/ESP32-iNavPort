/*
 * P6 - AUTO LEVEL TRIM.
 *
 * Provenance: iNav 8.0 src/main/flight/pid.c:1383-1386 (constants),
 * :1387-1453 (isFixedWingLevelTrimActive, updateFixedWingLevelTrim,
 * getFixedWingLevelTrim) and :1364-1376 (pidInit: the live trim starts at the
 * profile value and the controller is an integrator with kI = gain/200).
 *
 * The trim is a slow pitch bias for self-leveling flight.  A vertical-velocity
 * bias (the baro climb from N6, P6 6.1) drives an integrator; its output is
 * added to the configured fw_level_pitch_trim with the 1/50 multiplier.  The
 * live value is Q16.16 degrees; the control loop consumes decidegrees.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/* iNav flight/pid.c:174-177. */
#define LEVEL_TRIM_MAX_ANGLE        10
#define LEVEL_TRIM_DIVIDER          50
#define LEVEL_TRIM_MULTIPLIER_DIV   LEVEL_TRIM_DIVIDER
#define LEVEL_TRIM_CONTROLLER_LIMIT (LEVEL_TRIM_DIVIDER * LEVEL_TRIM_MAX_ANGLE)

/* Load fw_level_pitch_trim / fw_level_pitch_gain and reset the controller. */
void levelTrimInit(void);

/* One updateFixedWingLevelTrim() step.  dtUs is the caller's tick interval. */
void levelTrimUpdate(uint32_t dtUs);

/* iNav isFixedWingLevelTrimActive(): box priority, centred sticks, STAB mode. */
bool levelTrimIsActive(void);

/* getFixedWingLevelTrim() in decidegrees, for pidLevelComputeTarget().  Zero
 * outside PLATFORM_AIRPLANE, as iNav returns 0 when !STATE(AIRPLANE). */
int32_t levelTrimGetDecidegrees(void);
