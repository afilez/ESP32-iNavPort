/*
 * Runtime platform state flags.
 *
 * Provenance: iNav 8.0 src/main/fc/runtime_config.h:115-150 (the
 * stateFlags_t bit table and the DISABLE_STATE/ENABLE_STATE/STATE macros) and
 * src/main/fc/runtime_config.c:29 (the stateFlags definition).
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
 */
#pragma once

#include <stdint.h>

typedef enum {
    FIXED_WING_LEGACY       = (1 << 4),
    ANTI_WINDUP             = (1 << 5),
    AUTO_TUNE               = (1 << 10),
    AIRMODE_ACTIVE          = (1 << 15),
    AIRPLANE                = (1 << 17),
    MULTIROTOR              = (1 << 18),
    ANTI_WINDUP_DEACTIVATED = (1 << 25),
} stateFlags_t;

#define DISABLE_STATE(mask) (stateFlags &= ~(mask))
#define ENABLE_STATE(mask)  (stateFlags |= (mask))
#define STATE(mask)         (stateFlags & (mask))

extern uint32_t stateFlags;
