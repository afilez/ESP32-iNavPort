/*
 * iNav-shaped input table (S2).
 *
 * Provenance: iNav 7.1.0-RC1 src/main/flight/servos.c:276-341 (servoMixer input[]
 * build) and src/main/flight/servos.h:26-67 (inputSource_e, declared in
 * control/mixer.h here).
 *
 * The table has one slot per inputSource_e value (39).  MANUAL sources the
 * stabilized axes from the normalized stick setpoint (Q15); STAB/NAV sources
 * them from the PID output expressed as angles/rates (Q16.16), scaled to +-500
 * with the limits reported by controlGetLimits().  The RC slots are filled from
 * the received microsecond frame in this tree's AETR order, never from the
 * iNav RPYT index order.
 *
 * inputTableBuild() is called by mixerApply() at the start of every frame; no
 * caller pre-fills the table.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "control/mixer.h"
#include "control/setpoint.h"
#include "rc/rc_channels.h"

/* Range is [-500:+500] for the stabilized/RC slots, [-1000:+1000] for GVAR. */
extern int16_t input[INPUT_SOURCE_COUNT];

/*
 * Rebuild the whole table.  rc == NULL zeroes every slot; ctl == NULL zeroes
 * the four INPUT_STABILIZED_* slots but still fills the RC and GVAR slots from
 * rc (the documented rcOutputProcess(rc, NULL, ...) call).
 */
void inputTableBuild(const rcChannels_t *rc, const controlSetpoint_t *ctl);

/* Copy one slot.  Returns false for a NULL out or source >= INPUT_SOURCE_COUNT.
 * Weak so reduced host builds that do not link input_table.c can still call it
 * after a NULL check (the HIL reply reads the stabilized slots). */
bool inputTableGet(uint8_t source, int16_t *out) __attribute__((weak));
