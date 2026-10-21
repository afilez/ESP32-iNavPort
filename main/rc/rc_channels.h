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

typedef struct {
    uint16_t us[RC_CHANNEL_COUNT];
    uint8_t count;
    bool valid;
    uint32_t lastUpdateMs;
    uint8_t linkQuality;
} rcChannels_t;
