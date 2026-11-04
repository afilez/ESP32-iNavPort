/*
 * Runtime platform state flags.
 *
 * Provenance: iNav 8.0 src/main/fc/runtime_config.h:115-150 (the
 * stateFlags_t bit table and the DISABLE_STATE/ENABLE_STATE/STATE macros) and
 * src/main/fc/runtime_config.c:29 (the stateFlags definition).
 *
 * Only the two states this firmware consumes are declared; later items add
 * their own bits at the exact iNav positions.  FIXED_WING_LEGACY (bit 4) is
 * the wind-estimator gate; AIRPLANE (bit 17) is derived from the active
 * mixer profile's platform type.  They are deliberately kept separate, as
 * iNav does.
 */
#pragma once

#include <stdint.h>

typedef enum {
    FIXED_WING_LEGACY = (1 << 4),
    AIRPLANE          = (1 << 17),
} stateFlags_t;

#define DISABLE_STATE(mask) (stateFlags &= ~(mask))
#define ENABLE_STATE(mask)  (stateFlags |= (mask))
#define STATE(mask)         (stateFlags & (mask))

extern uint32_t stateFlags;
