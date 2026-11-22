/*
 * Canonical RC channel representation shared by protocol sources and the PWM
 * output policy.  Source drivers convert their wire format to microseconds;
 * the output layer never sees CRSF/IBUS encoding details.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#define RC_CHANNEL_COUNT   16
#define RC_CHANNEL_MIN_US  1000
#define RC_CHANNEL_MAX_US  2000
#define RC_CHANNEL_CENTER_US 1500

/*
 * Canonical RC order, same as iNav: A, E, R, T
 * (src/main/rx/rx.c:72 rcChannelLetters[] = "AERT";
 * src/main/fc/rc_controls.h:24-31 ROLL=0, PITCH=1, YAW=2, THROTTLE=3).
 * Auxiliary channel N starts at NON_AUX_CHANNEL_COUNT (4).
 */
#define RC_CHANNEL_ROLL     0u
#define RC_CHANNEL_PITCH    1u
#define RC_CHANNEL_YAW      2u
#define RC_CHANNEL_THROTTLE 3u

/*
 * iNav 8.0 rcChannel_t (src/main/rx/rx.h:393-396): raw is the mapped pulse of
 * the latest frame, data is the committed control value, expiresAt bounds how
 * long an invalid pulse may hold the previous data.
 */
typedef struct {
    uint16_t raw;
    uint16_t data;
    uint32_t expiresAt;
} rcChannel_t;

typedef struct {
    rcChannel_t channel[RC_CHANNEL_COUNT];
    uint8_t count;
    bool valid;
    uint32_t lastUpdateMs;
    uint8_t linkQuality;
} rcChannels_t;
