/*
 * Virtual rangefinder bridge.
 *
 * Port of iNav 8.0 drivers/rangefinder/rangefinder_virtual.h:29-39.  A
 * high-level reader (MSP frame stream, fake/SIL source) publishes through this
 * vtable and gets the standard device timing, range and cone.
 */
#pragma once

#include <stdbool.h>

#include "sensors/rangefinder_dev.h"

/* iNav drivers/rangefinder/rangefinder_virtual.h:29-31. */
#define RANGEFINDER_VIRTUAL_MAX_RANGE_CM                250
#define RANGEFINDER_VIRTUAL_DETECTION_CONE_DECIDEGREES  900
#define RANGEFINDER_VIRTUAL_TASK_PERIOD_MS  30

/* iNav drivers/rangefinder/rangefinder_virtual.h:33-38. */
typedef struct virtualRangefinderVTable_s {
    bool (*detect)(void);
    void (*init)(void);
    void (*update)(void);
    int32_t (*read)(void);
} virtualRangefinderVTable_t;

/* iNav drivers/rangefinder/rangefinder_virtual.c:61-79. */
bool virtualRangefinderDetect(rangefinderDev_t *dev,
                              const virtualRangefinderVTable_t *vtable);