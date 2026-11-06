/*
 * T3 - minimal fixed-wing plant, test-only.
 *
 * This module is compiled into the SIL harness and the plant unit test, never
 * into a firmware image.  It closes the loop for a `closed_loop` scenario:
 * the production fcMain() consumes the IMU, baro and GNSS samples this plant
 * synthesises instead of replaying CSV rows.
 *
 * Model and constants (all deliberately simple, and test-only):
 *   - roll and pitch are first-order responses to the NAV/STAB angle
 *     setpoint.  SIL_PLANT_ROLL_TAU_MS / PITCH_TAU_MS are in the same order
 *     as iNav's fixed-wing attitude response; they are not measured airframe
 *     constants and must not be copied into firmware.
 *   - airspeed follows the throttle demand with SIL_PLANT_SPEED_TAU_MS;
 *     ground speed is airspeed * cos(pitch), climb is airspeed * sin(pitch).
 *   - yaw is a coordinated turn: g * tan(roll) / airspeed, clamped.
 *   - position integrates ground velocity and climb.
 *   - IMU counts match the scenario generator: 2048 counts per g and
 *     16 counts per deg/s (the MPU6050 +/-16 g and +/-2000 deg/s scales the
 *     harness already uses).
 *   - baro pressure uses the BMP180 forward model and calibration table from
 *     test/sil/gen_scenarios.py, so the production driver sees the same
 *     pressure at the truth altitude.
 *
 * NMEA cannot carry velNED: silPlantFillGnss() fills only the fields the NMEA
 * renderer can transport (lat/lon/alt/speed/course).  The gnssFix_t velocity
 * vectors stay a data model for a driver that can carry them.
 */
#pragma once

#include <stdint.h>

#include "sil_input.h"

#define SIL_PLANT_ACCEL_COUNTS_PER_G 2048
#define SIL_PLANT_GYRO_COUNTS_PER_DPS 16

#define SIL_PLANT_ROLL_TAU_MS  300U
#define SIL_PLANT_PITCH_TAU_MS 400U
#define SIL_PLANT_SPEED_TAU_MS 500U

#define SIL_PLANT_SPEED_MIN_CMS 400
#define SIL_PLANT_SPEED_MAX_CMS 2800

/*
 * Unpowered sink below the powered level-flight throttle.  iNav's GLIDE/FLARE
 * force motor idle, so a pitch-only climb model cannot descend at
 * glidePitch == 0; this adds the thrust/gravity coupling the audit (F1)
 * requires.  The reference is the 1400 us nav cruise command (400 permille),
 * so en-route/approach flight is unchanged and only idle flight sinks.
 * Test-only.
 */
#define SIL_PLANT_SINK_REF_PERMILLE 400
#define SIL_PLANT_IDLE_SINK_CMS 80

/*
 * Trimmed cruise.  A fixed-wing cannot start at the minimum airspeed with the
 * throttle at idle, so a closed-loop scenario starts from this equilibrium.
 * Starting anywhere else would inject the first throttle command's whole
 * speed change into the accelerometer as a non-physical specific force.
 */
#define SIL_PLANT_CRUISE_PERMILLE 500
#define SIL_PLANT_CRUISE_CMS                                                  \
    (SIL_PLANT_SPEED_MIN_CMS +                                                \
     (SIL_PLANT_CRUISE_PERMILLE *                                             \
      (SIL_PLANT_SPEED_MAX_CMS - SIL_PLANT_SPEED_MIN_CMS)) /                  \
         1000)

#define SIL_PLANT_MAX_YAW_RATE_CDEG_S 9000

typedef struct {
    int32_t rollCdeg;
    int32_t pitchCdeg;
    int32_t yawCdeg;
    int32_t northCm;
    int32_t eastCm;
    int32_t altCm;
    int32_t speedCms; /* ground speed along the current heading */
    int32_t climbCms;

    /* High-resolution integration state; the fields above are its snapshot. */
    float rollF;
    float pitchF;
    float yawF;
    float northF;
    float eastF;
    float altF;
    float airspeedF;
    int32_t airspeedCms;
    int32_t rollRateCdegS;
    int32_t pitchRateCdegS;
    int32_t yawRateCdegS;
    int32_t forwardAccelCms2;
    /* Test-only ground contact: once set, attitude and speed are frozen so a
     * landing detector can observe a stationary aircraft. */
    bool onGround;
} silPlantState_t;

void silPlantInit(silPlantState_t *plant, int32_t latE7, int32_t lonE7,
                  int32_t altMm);

/* Put the plant on the steady-state airspeed of one throttle demand. */
void silPlantTrim(silPlantState_t *plant, int16_t throttlePermille);

/* One control period. rollSp/pitchSp in centidegrees, throttle 0..1000. */
void silPlantStep(silPlantState_t *plant, int16_t rollSpCdeg,
                  int16_t pitchSpCdeg, int16_t throttlePermille,
                  uint32_t dtMs);

void silPlantFillImu(const silPlantState_t *plant, uint32_t nowMs,
                     silImuRow_t *row);
void silPlantFillBaro(const silPlantState_t *plant, uint32_t nowMs,
                      silImuRow_t *row);
void silPlantFillGnss(const silPlantState_t *plant, uint32_t nowMs,
                      silGnssRow_t *row);
