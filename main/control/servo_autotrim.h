/*
 * P4 - iNav discrete servo autotrim.
 *
 * Provenance: iNav 8.0 src/main/flight/servos.c:484-568
 * (processServoAutotrimMode, SERVO_AUTOTRIM_TIMER_MS), servos.c:566-580
 * (restore on deactivation) and servos.c:663-667 (HITL early return and the
 * AIRPLANE gate).  Call order mirrors src/main/fc/fc_core.c:948-957.
 */
#pragma once

#include <stdint.h>

/* Power-on state: IDLE with empty backups and accumulators. */
void servoAutotrimInit(void);

/*
 * One control-tick step.  dtMs is the elapsed time since the previous call and
 * advances the 2000 ms collection window.  The pulses accumulated are the
 * cached post-mix servo outputs of the mixer pass that ran earlier in the same
 * tick.
 */
void processServoAutotrimDiscrete(uint32_t dtMs);
