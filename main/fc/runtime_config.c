/*
 * Runtime platform state and flight-mode flags.
 *
 * Provenance: iNav 8.0 src/main/fc/runtime_config.c:29-30.  The bits are owned
 * by their producers: mixerUpdateStateFlags() derives the platform states from
 * the active mixer profile, pid_autotune.c owns AUTO_TUNE and the failsafe
 * service owns FAILSAFE_MODE.
 */
#include "fc/runtime_config.h"

uint32_t stateFlags;
uint32_t flightModeFlags;
