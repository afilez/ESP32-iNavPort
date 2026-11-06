/*
 * P10 - fixed-wing emergency landing detector.
 *
 * Provenance: iNav 8.0 navigation/navigation_fixedwing.c:720-775
 * (isFixedWingLandingDetected).  The controller itself is applied through the
 * 8.1 altitude and 8.3 position primitives from nav.c, exactly like iNav's
 * applyFixedWingEmergencyLandingController().
 *
 * The detector's function-static variables become fwLandingDetector_t so the
 * host tests can drive one threshold at a time.  The caller supplies the
 * project's altitude/vertical-speed sources:
 *   - vertical speed: altBaroClimbCms()  (iNav actual vel.z)
 *   - horizontal speed: position_t.groundSpeedCms (iNav actualState.velXY)
 *   - attitude: attitudeSnapshot roll/pitch (iNav attitude.values)
 *   - gyro: average absolute body rate (iNav averageAbsGyroRates)
 * All arithmetic is integer; the iNav float sensitivity is compared with the
 * equivalent integer cross-product.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool fixAxisCheck;
    uint32_t timerStartMs;
    int16_t rollDatumDdeg;   /* 0.1 deg, iNav attitude.values.roll */
    int16_t pitchDatumDdeg;  /* 0.1 deg, iNav attitude.values.pitch */
} fwLandingDetector_t;

typedef struct {
    /* iNav startCondition terms. */
    bool controlLand;                 /* NAV_CTL_LAND */
    bool controlEmerg;                /* NAV_CTL_EMERG */
    bool failsafeMode;                /* FLIGHT_MODE(FAILSAFE_MODE) */
    bool navFwAutoland;               /* FLIGHT_MODE(NAV_FW_AUTOLAND) */
    bool navigationControllingThrottle;
    bool throttleStickLow;

    /* iNav posControl.flags.resetLandingDetector. */
    bool reset;

    /* iNav estAltStatus == EST_NONE || estVelStatus == EST_NONE. */
    bool altVelInvalid;

    int32_t velDownCms;    /* actual vertical velocity, sign ignored */
    int32_t velXyCms;      /* actual horizontal velocity */
    int32_t gyroRateDps;   /* average absolute gyro rate */
    int32_t rollDdeg;      /* 0.1 deg */
    int32_t pitchDdeg;     /* 0.1 deg */

    /* PG_NAV_CONFIG general.land_detect_sensitivity, 1..15. */
    uint8_t detectSensitivity;
    /* PG_NAV_CONFIG general.auto_disarm_delay, milliseconds. */
    uint16_t autoDisarmDelayMs;

    uint32_t nowMs;
} fwLandingDetectorInput_t;

void fwLandingDetectorReset(fwLandingDetector_t *det);

/*
 * One iNav isFixedWingLandingDetected() call.  Returns true only after the
 * same conditions iNav requires: the start condition, low vertical and
 * horizontal speed, low angular rate, static roll/pitch datums, and the
 * 1000 ms (5000 ms when the altitude/velocity estimate is invalid) safety
 * time plus nav_auto_disarm_delay.
 */
bool fwLandingDetectorUpdate(fwLandingDetector_t *det,
                             const fwLandingDetectorInput_t *in);
