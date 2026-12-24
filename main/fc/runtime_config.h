/*
 * Runtime platform state and flight-mode flags.
 *
 * Provenance: iNav 8.0 src/main/fc/runtime_config.h:115-150 (the
 * stateFlags_t bit table and the DISABLE_STATE/ENABLE_STATE/STATE macros),
 * src/main/fc/runtime_config.h:88-115 (flightModeFlags_e and the
 * DISABLE_FLIGHT_MODE/ENABLE_FLIGHT_MODE/FLIGHT_MODE macros) and
 * src/main/fc/runtime_config.c:29-30 (both flag words).
 *
 * Only the states this firmware consumes are declared; later items add their
 * own bits at the exact iNav positions.  FIXED_WING_LEGACY (bit 4) is the
 * wind-estimator gate.  AIRPLANE (bit 17) and MULTIROTOR (bit 18) are derived
 * from the active mixer profile's platform type (flight/mixer.c:160-185).
 * AIRMODE_ACTIVE (bit 15) is derived by processAirmode() in the rc_modes
 * update (fc/rc_modes.c:62-118).  ANTI_WINDUP (bit 5) and
 * ANTI_WINDUP_DEACTIVATED (bit 25) are derived by processAntiWindup()
 * (fc_core.c:754-812).  FIXED_WING_LEGACY and AIRPLANE are deliberately kept
 * separate, as iNav does.
 *
 * AUTO_TUNE lives in flightModeFlags bit 10 (fc/runtime_config.h:100), not in
 * stateFlags, so GPS_ESTIMATED_FIX keeps its iNav state bit 10
 * (fc/runtime_config.h:128-130).  N3 position publishes GPS_FIX_HOME when the
 * origin is captured; the GNSS solution pipeline publishes GPS_FIX and
 * GPS_ESTIMATED_FIX.
 */
#pragma once

#include <stdint.h>

typedef enum {
    FAILSAFE_MODE = (1 << 9),
    AUTO_TUNE     = (1 << 10),
} flightModeFlags_e;

#define DISABLE_FLIGHT_MODE(mask) (flightModeFlags &= ~(mask))
#define ENABLE_FLIGHT_MODE(mask)  (flightModeFlags |= (mask))
#define FLIGHT_MODE(mask)         (flightModeFlags & (mask))

extern uint32_t flightModeFlags;

typedef enum {
    GPS_FIX_HOME            = (1 << 0),
    GPS_FIX                 = (1 << 1),
    SMALL_ANGLE             = (1 << 3),
    FIXED_WING_LEGACY       = (1 << 4),
    ANTI_WINDUP             = (1 << 5),
    COMPASS_CALIBRATED      = (1 << 8),
    ACCELEROMETER_CALIBRATED = (1 << 9),
    GPS_ESTIMATED_FIX       = (1 << 10),
    AIRMODE_ACTIVE          = (1 << 15),
    AIRPLANE                = (1 << 17),
    MULTIROTOR              = (1 << 18),
    /* iNav 8.0 fc/runtime_config.h:143; one-shot arming forward request. */
    SET_REVERSIBLE_MOTORS_FORWARD = (1 << 23),
    ANTI_WINDUP_DEACTIVATED = (1 << 25),
    LANDING_DETECTED        = (1 << 26),
} stateFlags_t;

#define DISABLE_STATE(mask) (stateFlags &= ~(mask))
#define ENABLE_STATE(mask)  (stateFlags |= (mask))
#define STATE(mask)         (stateFlags & (mask))

extern uint32_t stateFlags;

/*
 * iNav 8.0.0 fc/runtime_config.h:21-40 armingFlag_e.  Only the bits this
 * firmware can produce are declared, at their exact iNav positions; the
 * output layer owns the DISABLED bits in rcOutputArmingDisableFlags()
 * (fc_core.c:208-300 updateArmingStatus) and the MSP/CLI/OSD surfaces
 * consume them.  ARMED is bit 2, as iNav's runtime_config.h:23.
 */
typedef enum {
    ARMED                                   = (1 << 2),
    WAS_EVER_ARMED                          = (1 << 3),
    SIMULATOR_MODE_HITL                     = (1 << 4),
    SIMULATOR_MODE_SITL                     = (1 << 5),
    ARMING_DISABLED_FAILSAFE_SYSTEM         = (1 << 7),
    ARMING_DISABLED_NOT_LEVEL               = (1 << 8),
    ARMING_DISABLED_SENSORS_CALIBRATING     = (1 << 9),
    ARMING_DISABLED_SYSTEM_OVERLOADED       = (1 << 10),
    ARMING_DISABLED_NAVIGATION_UNSAFE       = (1 << 11),
    ARMING_DISABLED_COMPASS_NOT_CALIBRATED  = (1 << 12),
    ARMING_DISABLED_ACCELEROMETER_NOT_CALIBRATED = (1 << 13),
    ARMING_DISABLED_ARM_SWITCH              = (1 << 14),
    ARMING_DISABLED_HARDWARE_FAILURE        = (1 << 15),
    ARMING_DISABLED_BOXFAILSAFE             = (1 << 16),
    ARMING_DISABLED_RC_LINK                 = (1 << 18),
    ARMING_DISABLED_THROTTLE                = (1 << 19),
    ARMING_DISABLED_CLI                     = (1 << 20),
    ARMING_DISABLED_CMS_MENU                = (1 << 21),
    ARMING_DISABLED_OSD_MENU                = (1 << 22),
    ARMING_DISABLED_ROLLPITCH_NOT_CENTERED  = (1 << 23),
    ARMING_DISABLED_SERVO_AUTOTRIM           = (1 << 24),
    ARMING_DISABLED_OOM                     = (1 << 25),
    ARMING_DISABLED_INVALID_SETTING         = (1 << 26),
    ARMING_DISABLED_PWM_OUTPUT_ERROR        = (1 << 27),
    ARMING_DISABLED_NO_PREARM               = (1 << 28),
    ARMING_DISABLED_DSHOT_BEEPER            = (1 << 29),
    ARMING_DISABLED_LANDING_DETECTED        = (1 << 30),
    ARMING_DISABLED_ALL_FLAGS =
        (ARMING_DISABLED_FAILSAFE_SYSTEM | ARMING_DISABLED_NOT_LEVEL |
         ARMING_DISABLED_SENSORS_CALIBRATING |
         ARMING_DISABLED_SYSTEM_OVERLOADED |
         ARMING_DISABLED_NAVIGATION_UNSAFE |
         ARMING_DISABLED_COMPASS_NOT_CALIBRATED |
         ARMING_DISABLED_ACCELEROMETER_NOT_CALIBRATED |
         ARMING_DISABLED_ARM_SWITCH | ARMING_DISABLED_HARDWARE_FAILURE |
         ARMING_DISABLED_BOXFAILSAFE | ARMING_DISABLED_RC_LINK |
         ARMING_DISABLED_THROTTLE | ARMING_DISABLED_CLI |
         ARMING_DISABLED_CMS_MENU | ARMING_DISABLED_OSD_MENU |
         ARMING_DISABLED_ROLLPITCH_NOT_CENTERED |
         ARMING_DISABLED_SERVO_AUTOTRIM | ARMING_DISABLED_OOM |
         ARMING_DISABLED_INVALID_SETTING | ARMING_DISABLED_PWM_OUTPUT_ERROR |
         ARMING_DISABLED_NO_PREARM | ARMING_DISABLED_DSHOT_BEEPER |
         ARMING_DISABLED_LANDING_DETECTED),
    ARMING_DISABLED_EMERGENCY_OVERRIDE =
        (ARMING_DISABLED_NOT_LEVEL | ARMING_DISABLED_NAVIGATION_UNSAFE |
         ARMING_DISABLED_COMPASS_NOT_CALIBRATED |
         ARMING_DISABLED_ACCELEROMETER_NOT_CALIBRATED |
         ARMING_DISABLED_ARM_SWITCH | ARMING_DISABLED_HARDWARE_FAILURE),
} armingFlag_e;

/*
 * MSP_SIMULATOR flags word (HITL).  Bit values are iNav 8.0
 * runtime_config.h:185-197; only the bits this tree consumes are listed.
 * HITL_GPS_TIMEOUT is bit 8, so the extended-flags byte has to be present.
 */
#define HIL_FLAG_ENABLE            (1u << 0)  /* HITL_ENABLE */
#define HIL_FLAG_SIMULATE_BATTERY  (1u << 1)  /* HITL_SIMULATE_BATTERY */
#define HIL_FLAG_USE_IMU           (1u << 3)  /* HITL_USE_IMU */
#define HIL_FLAG_HAS_NEW_GPS_DATA  (1u << 4)  /* HITL_HAS_NEW_GPS_DATA */
#define HIL_FLAG_EXT_BATTERY_VOLTAGE (1u << 5) /* HITL_EXT_BATTERY_VOLTAGE */
#define HIL_FLAG_AIRSPEED          (1u << 6)  /* HITL_AIRSPEED */
#define HIL_FLAG_EXTENDED_FLAGS    (1u << 7)  /* HITL_EXTENDED_FLAGS */
#define HIL_FLAG_GPS_TIMEOUT       (1u << 8)  /* HITL_GPS_TIMEOUT */
