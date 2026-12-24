/*
 * P8 - fixed-wing altitude controller (pitch side).
 *
 * Provenance: iNav 8.0 navigation/navigation.c:3415-3490
 * (getDesiredClimbRate / updateClimbRateToAltitudeController) and
 * navigation/navigation_fixedwing.c:140-161
 * (updateAltitudeVelocityAndPitchController_FW: the fw_alt PID, the smoothness
 * PT1 and the dive/climb limits).  Throttle is task 8.2 and is not touched.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "fixed.h"

typedef enum {
    FW_ALT_TARGET,   /* ROC_TO_ALT_TARGET: constant rate until the target */
    FW_ALT_CURRENT,  /* ROC_TO_ALT_CURRENT: hold the current altitude */
    FW_ALT_CONSTANT  /* ROC_TO_ALT_CONSTANT: use the demand rate */
} fwAltMode_e;

void fwAltitudeReset(void);

uint16_t fwAltitudeEmergencyLandingSpeedCms(void);
uint8_t fwAltitudeControlSmoothness(void);

/*
 * iNav getDesiredClimbRate() emergency-landing branch: the auto climb limit
 * becomes nav_emerg_landing_speed and, within 50 cm of the target, the demand
 * is -100 cm/s.  Set by the P10 emergency controller only.
 */
void fwAltitudeSetEmergencyActive(bool active);

/* Same inputs as updateClimbRateToAltitudeController().  desiredClimbCms is
 * signed (positive climb), targetAltCm is plain centimetres. */
void fwAltitudeSetClimbRate(int32_t desiredClimbCms, int32_t targetAltCm,
                            fwAltMode_e mode);

/* Last desired climb rate from fwAltitudeUpdate(), Q16.16 cm/s. */
q16_t fwAltitudeDesiredClimbCms(void);

/* One updateAltitudeVelocityAndPitchController_FW() step.  Returns the pitch
 * adjustment in decidegrees (positive climb), clamped to the configured dive
 * and climb angles.  dtUs is the position-update interval. */
int16_t fwAltitudeUpdate(uint32_t dtUs, int32_t currentAltCm,
                         q16_t currentClimbCms);
