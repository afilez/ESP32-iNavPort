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
    FIXED_WING_LEGACY       = (1 << 4),
    ANTI_WINDUP             = (1 << 5),
    GPS_ESTIMATED_FIX       = (1 << 10),
    AIRMODE_ACTIVE          = (1 << 15),
    AIRPLANE                = (1 << 17),
    MULTIROTOR              = (1 << 18),
    ANTI_WINDUP_DEACTIVATED = (1 << 25),
    LANDING_DETECTED        = (1 << 26),
} stateFlags_t;

#define DISABLE_STATE(mask) (stateFlags &= ~(mask))
#define ENABLE_STATE(mask)  (stateFlags |= (mask))
#define STATE(mask)         (stateFlags & (mask))

extern uint32_t stateFlags;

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
