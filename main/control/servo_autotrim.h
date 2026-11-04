/*
 * P4 - iNav servo autotrim.
 *
 * Provenance: iNav 8.0 src/main/flight/servos.c:484-568
 * (processServoAutotrimMode, SERVO_AUTOTRIM_TIMER_MS), servos.c:566-580
 * (restore on deactivation), servos.c:583-648
 * (processContinuousServoAutotrim) and servos.c:663-679
 * (processServoAutotrim: HITL/AIRPLANE gates and the feature selector).
 * Call order mirrors src/main/fc/fc_core.c:948-957.
 */
#pragma once

#include <stdint.h>

/* Power-on state: IDLE with empty backups and accumulators. */
void servoAutotrimInit(void);

/*
 * iNav's processServoAutotrim(): HITL early return, AIRPLANE gate, then
 * FEATURE_FW_AUTOTRIM -> continuous, else the discrete box-driven variant.
 */
void processServoAutotrim(uint32_t dtMs);

/*
 * One control-tick step of the discrete variant.  dtMs is the elapsed time
 * since the previous call and advances the 2000 ms collection window.  The
 * pulses accumulated are the cached post-mix servo outputs of the mixer pass
 * that ran earlier in the same tick.
 */
void processServoAutotrimDiscrete(uint32_t dtMs);

/*
 * One control-tick step of the continuous variant (servos.c:583-648).  Runs on
 * a 500 ms cadence and steps the servo midpoints by 1 % of the axis authority
 * each time the aircraft is straight, level, sticks centred and GPS heading is
 * valid.  dtMs drives the two 1 Hz PT1 filters; the cadence uses platformMillis().
 */
void processContinuousServoAutotrim(uint32_t dtMs);
