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

/* Project mirror of iNav navigationFSMStateFlags_t bits used here. */
#define FW_NAV_CTL_POS  (1u << 0)
#define FW_NAV_CTL_ALT  (1u << 1)
#define FW_NAV_CTL_LAND (1u << 2)

void fwThrottleReset(void);

/* Compose the navigation throttle from the pitch correction (decidegrees,
 * positive climb) and the active navigation control flags. */
void fwApplyThrottle(int16_t pitchCorrectionDdeg, uint16_t navFlags,
                     uint32_t nowUs);

/* Corrected throttle pulse in microseconds (1000..2000). */
uint16_t fwThrottleUs(void);
