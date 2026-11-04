/*
 * Runtime platform state flags.
 *
 * Provenance: iNav 8.0 src/main/fc/runtime_config.c:29.  The bits are owned by
 * their producers: mixerUpdateStateFlags() derives the platform states from
 * the active mixer profile.
 */
#include "fc/runtime_config.h"

uint32_t stateFlags;
