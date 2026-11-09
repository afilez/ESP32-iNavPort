/*
 * RC stick commands.
 *
 * Provenance: iNav 8.0 src/main/fc/rc_controls.c:188-345
 * processRcStickPositions() and :338 the save-config combination
 * THR_LO + YAW_LO + PIT_LO + ROL_HI.
 *
 * Only the save-config command is implemented.  Arming, gyro/accel/mag
 * calibration and profile selection stay on their existing project paths.
 */
#pragma once

#include <stdint.h>

#include "rc/rc_channels.h"

/* One 50 Hz evaluation step.  A command fires once after 20 identical
 * positions 20 ms apart (400 ms hold), matching iNav's rcDelayCommand == 20.
 * Armed and CLI sessions suppress the action. */
void stickCommandsProcess(const rcChannels_t *rc, uint32_t nowMs);

/* Clear the debounce state.  Test hook; also used when a new link starts. */
void stickCommandsReset(void);
