/*
 * P7 - fixed-wing AUTO TUNE.
 *
 * Provenance: iNav 8.0 src/main/flight/pid_autotune.c (constants :52-58,
 * autotuneUpdateGains :118, autotuneStart :134, autotuneUpdateState :171,
 * autotuneFixedWingUpdate :187-278), the fc_core.c:819 hook and
 * fc_msp_box.c:279-281 box gate.
 *
 * The gain and rate state is Q16.16: gainFF is in MSP wire units (0..255) and
 * rate is in degrees/second, exactly iNav's `rates[axis] * 10`.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "fixed.h"

/* iNav fc/fc_core.c:819: one state-machine step per control tick. */
void autotuneUpdateState(void);

/* iNav pid_autotune.c:187: one rate-controller sample.  axis is 0/1/2
 * (roll/pitch/yaw); rates are deg/s Q16.16 and pidOutput is the P+FF sum in
 * the +-500 mixer domain, Q16.16. */
void autotuneFixedWingUpdate(int axis, q16_t desiredRateDps,
                             q16_t reachedRateDps, q16_t pidOutputMixer);

/* True while the AUTO_TUNE flight mode is engaged. */
bool autotuneActive(void);

/* Accepted 20 ms samples for one axis (0/1/2), the value the 250-sample gate
 * and the updateCount bitmask use.  Project diagnostic readout; no iNav
 * counterpart because iNav logs it through DEBUG_AUTOTUNE. */
uint32_t autotuneUpdateCount(uint8_t axis);
