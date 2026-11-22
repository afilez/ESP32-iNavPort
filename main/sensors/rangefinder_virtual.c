/*
 * Virtual rangefinder bridge.
 *
 * Port of iNav 8.0 drivers/rangefinder/rangefinder_virtual.c:41-79.
 */
#include "sensors/rangefinder_virtual.h"

#include <stddef.h>

/* iNav rangefinder_virtual.c:41. */
static const virtualRangefinderVTable_t *s_highLevelDeviceVTable = NULL;

/* iNav rangefinder_virtual.c:43-47. */
static void virtualRangefinderInit(rangefinderDev_t *dev)
{
    (void)dev;
    s_highLevelDeviceVTable->init();
}

/* iNav rangefinder_virtual.c:49-53. */
static void virtualRangefinderUpdate(rangefinderDev_t *dev)
{
    (void)dev;
    s_highLevelDeviceVTable->update();
}

/* iNav rangefinder_virtual.c:55-59. */
static int32_t virtualRangefinderGetDistance(rangefinderDev_t *dev)
{
    (void)dev;
    return s_highLevelDeviceVTable->read();
}

/* iNav rangefinder_virtual.c:61-79. */
bool virtualRangefinderDetect(rangefinderDev_t *dev,
                              const virtualRangefinderVTable_t *vtable)
{
    if (vtable != NULL && vtable->detect()) {
        s_highLevelDeviceVTable = vtable;

        dev->delayMs = RANGEFINDER_VIRTUAL_TASK_PERIOD_MS;
        dev->maxRangeCm = RANGEFINDER_VIRTUAL_MAX_RANGE_CM;
        dev->detectionConeDeciDegrees =
            RANGEFINDER_VIRTUAL_DETECTION_CONE_DECIDEGREES;
        dev->detectionConeExtendedDeciDegrees =
            RANGEFINDER_VIRTUAL_DETECTION_CONE_DECIDEGREES;

        dev->init = &virtualRangefinderInit;
        dev->update = &virtualRangefinderUpdate;
        dev->read = &virtualRangefinderGetDistance;

        return true;
    }

    return false;
}