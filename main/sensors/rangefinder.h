/*
 * Rangefinder service.
 *
 * Port of iNav 8.0 sensors/rangefinder.h:24-63 and sensors/rangefinder.c.
 * Names, enum order, sentinel values, timing and filtering are unchanged.
 * Only RANGEFINDER_MSP and RANGEFINDER_FAKE have a driver in this tree; every
 * other enum value falls through to "not detected", exactly like an iNav build
 * without the corresponding USE_RANGEFINDER_* symbol.
 *
 * `maxTiltCos` is q16 rather than iNav's float; the corrected altitude and
 * the cosine are fixed point as required by this tree.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "math/fixed.h"
#include "sensors/rangefinder_dev.h"
#include "sensors/rangefinder_virtual.h"

/* iNav sensors/rangefinder.h:24-37. */
typedef enum {
    RANGEFINDER_NONE                = 0,
    RANGEFINDER_SRF10               = 1,
    RANGEFINDER_VL53L0X             = 2,
    RANGEFINDER_MSP                 = 3,
    RANGEFINDER_BENEWAKE            = 4,
    RANGEFINDER_VL53L1X             = 5,
    RANGEFINDER_US42                = 6,
    RANGEFINDER_TOF10102I2C         = 7,
    RANGEFINDER_FAKE                = 8,
    RANGEFINDER_TERARANGER_EVO      = 9,
    RANGEFINDER_USD1_V0             = 10,
    RANGEFINDER_NANORADAR           = 11,
} rangefinderType_e;

/* iNav sensors/rangefinder.h:39-42. */
typedef struct rangefinderConfig_s {
    uint8_t rangefinder_hardware;
    uint8_t use_median_filtering;
} rangefinderConfig_t;

extern rangefinderConfig_t rangefinderConfig;

/* iNav sensors/rangefinder.h:46-52, maxTiltCos narrowed to q16. */
typedef struct rangefinder_s {
    rangefinderDev_t dev;
    q16_t maxTiltCos;
    int32_t rawAltitude;
    int32_t calculatedAltitude;
    uint32_t lastValidResponseTimeMs;
} rangefinder_t;

extern rangefinder_t rangefinder;

/* iNav sensors/rangefinder.c:192-205. */
bool rangefinderInit(void);

/* iNav sensors/rangefinder.c:228-235; this tree consumes milliseconds. */
int32_t rangefinderUpdate(void);
/* iNav sensors/rangefinder.c:240-285 with a q16 cosine. */
bool rangefinderProcess(q16_t cosTiltAngle);
/* iNav sensors/rangefinder.c:291-303. */
int32_t rangefinderGetLatestAltitude(void);
int32_t rangefinderGetLatestRawAltitude(void);
bool rangefinderIsHealthy(void);

/* Requested/detected state that iNav keeps in requestedSensors[] and
 * detectedSensors[] (sensors/rangefinder.c:80,187). */
uint8_t rangefinderGetRequestedHardware(void);
uint8_t rangefinderGetDetectedHardware(void);
bool rangefinderIsDetected(void);

/* iNav io/rangefinder.h:32-39 declarations used by the ported drivers. */
extern virtualRangefinderVTable_t rangefinderMSPVtable;
extern virtualRangefinderVTable_t rangefinderFakeVtable;
void mspRangefinderReceiveNewData(uint8_t *bufferPtr);
void fakeRangefindersSetData(int32_t data);