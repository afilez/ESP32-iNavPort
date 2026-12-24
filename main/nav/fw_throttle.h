/*
 * P8 - fixed-wing throttle controller.
 *
 * Provenance: iNav 8.0 navigation/navigation_fixedwing.c:545-585
 * (applyFixedWingMinSpeedController), :588-608
 * (fixedWingPitchToThrottleCorrection) and :617-660 (the throttle
 * composition).  Pitch and roll/yaw outputs are tasks 8.1/8.3.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "nav/fw_autoland.h"

/* Project mirror of iNav navigationFSMStateFlags_t bits used here. */
#define FW_NAV_CTL_POS  (1u << 0)
#define FW_NAV_CTL_ALT  (1u << 1)
#define FW_NAV_CTL_LAND (1u << 2)

void fwThrottleReset(void);

/* Compose the navigation throttle from the pitch correction (decidegrees,
 * positive climb), the active navigation control flags and the autoland
 * sub-state (FINAL_APPROACH scales the pitch->throttle ratio, GLIDE/FLARE
 * bypass the composition and idle the motor). */
void fwApplyThrottle(int16_t pitchCorrectionDdeg, uint16_t navFlags,
                     fwAutolandState_t autolandState, uint32_t nowUs);

/* iNav NAV_MOTOR_STOP_OR_IDLE: force the idle pulse without composing. */
void fwThrottleForceIdle(void);

/* Corrected throttle pulse in microseconds (1000..2000). */
uint16_t fwThrottleUs(void);

uint16_t fwThrottleCruiseThrUs(void);

/* Live nav_fw_land_final_approach_pitch2throttle_mod owner value. */
uint16_t fwThrottleFinalApproachPitch2ThrottleMod(void);
