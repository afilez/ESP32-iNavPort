/*
 * Rangefinder device abstraction.
 *
 * Port of iNav 8.0 drivers/rangefinder/rangefinder.h:24-48.  Names, sentinel
 * values and field order are unchanged.  `busDevice_t *busDev` is omitted
 * because no bus-attached driver is ported: SRF10, VL53L0X, VL53L1X, US42,
 * TOF10120, TERARANGER_EVO, BENEWAKE, USD1_V0 and NANORADAR are all absent
 * from this tree, exactly as an iNav build without their USE_RANGEFINDER_*
 * symbols.  Their enum values still exist and fail detection; see
 * rangefinder.c.
 */
#pragma once

#include <stdint.h>

/* iNav drivers/rangefinder/rangefinder.h:24-26. */
#define RANGEFINDER_OUT_OF_RANGE        (-1)
#define RANGEFINDER_HARDWARE_FAILURE    (-2)
#define RANGEFINDER_NO_NEW_DATA         (-3)

struct rangefinderDev_s;

/* iNav drivers/rangefinder/rangefinder.h:30-32. */
typedef void (*rangefinderOpInitFuncPtr)(struct rangefinderDev_s *dev);
typedef void (*rangefinderOpStartFuncPtr)(struct rangefinderDev_s *dev);
typedef int32_t (*rangefinderOpReadFuncPtr)(struct rangefinderDev_s *dev);

/* iNav drivers/rangefinder/rangefinder.h:34-48 without busDev. */
typedef struct rangefinderDev_s {
    uint32_t delayMs;               /* iNav timeMs_t */
    int16_t maxRangeCm;

    /* Full detection cone angles; maximum tilt is half of this. */
    int16_t detectionConeDeciDegrees;
    int16_t detectionConeExtendedDeciDegrees;

    rangefinderOpInitFuncPtr init;
    rangefinderOpStartFuncPtr update;
    rangefinderOpReadFuncPtr read;
} rangefinderDev_t;