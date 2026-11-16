/*
 * O2 - motor mixer table (PG block 4, storage v19).
 *
 * Provenance: iNav 7.1.0-RC1 src/main/flight/mixer.h:25-27 (MAX_SUPPORTED_MOTORS)
 * and :60-65 (motorMixer_t).  iNav stores the four throws as float; this tree
 * stores Q16.16 int32 so the PG wire layout is fixed-width and
 * tools/check_fixed.sh keeps main/control float-free.  Unit chain: the value
 * is a fraction of full throttle in Q16.16 (65536 == 1.0).
 *
 * motorProfile_t is the PG payload for storage id 4.  iNav defines
 * PG_MOTOR_MIXER 4 but never registers it (it keeps the motor mixers inside
 * PG_MIXER_PROFILE 20); local id 20 is already the servo-only mixer profile
 * block, so id 4 is used here.  See docs/fc/inav-cli-compat.md.
 *
 * The header is deliberately dependency-free (<stdint.h> only): pg.h is
 * included by every host target and must not gain a transitive dependency.
 */
#pragma once

#include <stdint.h>

#define MAX_SUPPORTED_MOTORS 12

typedef struct {
    int32_t throttle; /* Q16.16 */
    int32_t roll;     /* Q16.16 */
    int32_t pitch;    /* Q16.16 */
    int32_t yaw;      /* Q16.16 */
} motorMixer_t;

typedef struct {
    motorMixer_t mixer[MAX_SUPPORTED_MOTORS];
} motorProfile_t;

_Static_assert(sizeof(motorMixer_t) == 16,
               "motorMixer_t must match the PG block width table");
_Static_assert(sizeof(motorProfile_t) == 192,
               "motorProfile_t must match the PG block width table");
