/*
 * Rangefinder service.
 *
 * Port of iNav 8.0 sensors/rangefinder.c:59-303.  The five-sample median
 * filter is iNav common/maths.c:319-328 (quickMedianFilter5).  All arithmetic
 * on the hot path is fixed point: the tilt cosine and the corrected altitude
 * are q16.
 */
#include "sensors/rangefinder.h"

#include <stddef.h>
#include <string.h>

#include "config/param.h"
#include "math/fixed.h"
#include "platform.h"

rangefinder_t rangefinder;

/* iNav sensors/rangefinder.c:61. */
#define RANGEFINDER_HARDWARE_TIMEOUT_MS         500

/* iNav sensors/rangefinder.c:63-64 declares two constants that its own file
 * never reads and no other module references, so they are not ported. */

/* iNav requestedSensors[SENSOR_INDEX_RANGEFINDER] and
 * detectedSensors[SENSOR_INDEX_RANGEFINDER] (sensors/rangefinder.c:80,187). */
static uint8_t s_requestedHardware = RANGEFINDER_NONE;
static uint8_t s_detectedHardware = RANGEFINDER_NONE;

/* iNav sensors/rangefinder.c:77-190.  Every driver except MSP and FAKE is
 * absent, so its case body is the empty body of an iNav build without the
 * matching USE_RANGEFINDER_* symbol. */
static bool rangefinderDetect(rangefinderDev_t *dev,
                              uint8_t rangefinderHardwareToUse)
{
    rangefinderType_e rangefinderHardware = RANGEFINDER_NONE;

    s_requestedHardware = rangefinderHardwareToUse;

    switch (rangefinderHardwareToUse) {
    case RANGEFINDER_SRF10:             /* iNav :83-90, no USE_RANGEFINDER_SRF10 */
        break;
    case RANGEFINDER_TERARANGER_EVO:    /* iNav :92-99, no TERARANGER_EVO */
        break;
    case RANGEFINDER_VL53L0X:           /* iNav :100-107, no VL53L0X */
        break;
    case RANGEFINDER_VL53L1X:           /* iNav :109-116, no VL53L1X */
        break;

    case RANGEFINDER_MSP:
        /* iNav sensors/rangefinder.c:118-125. */
        if (virtualRangefinderDetect(dev, &rangefinderMSPVtable)) {
            rangefinderHardware = RANGEFINDER_MSP;
        }
        break;

    case RANGEFINDER_BENEWAKE:          /* iNav :127-134, no BENEWAKE */
        break;
    case RANGEFINDER_USD1_V0:           /* iNav :135-142, no USD1_V0 */
        break;
    case RANGEFINDER_NANORADAR:         /* iNav :143-150, no NANORADAR */
        break;
    case RANGEFINDER_US42:              /* iNav :152-159, no US42 */
        break;
    case RANGEFINDER_TOF10102I2C:       /* iNav :161-168, no TOF10120 */
        break;

    case RANGEFINDER_FAKE:
        /* iNav sensors/rangefinder.c:169-176. */
        if (virtualRangefinderDetect(dev, &rangefinderFakeVtable)) {
            rangefinderHardware = RANGEFINDER_FAKE;
        }
        break;

    case RANGEFINDER_NONE:
        /* iNav sensors/rangefinder.c:177-179. */
        rangefinderHardware = RANGEFINDER_NONE;
        break;
    }

    s_detectedHardware = (uint8_t)rangefinderHardware;

    if (rangefinderHardware == RANGEFINDER_NONE) {
        return false;
    }

    return true;
}

/* iNav rangefinder.c:201 cos_approx(DECIDEGREES_TO_RADIANS(cone / 2)), with
 * the result narrowed to q16.  ddeg -> cdeg is *10 and the half angle is /2,
 * so the single factor is *5. */
static q16_t coneCosQ16(int16_t coneDeciDegrees)
{
    int32_t sinQ30;
    int32_t cosQ30;

    radSinCosQ30(cdegToRad((int32_t)coneDeciDegrees * 5),
                 &sinQ30, &cosQ30);
    return (q16_t)(((int64_t)cosQ30 * 65536 + (1LL << 29)) >> 30);
}

/* iNav sensors/rangefinder.c:192-205. */
bool rangefinderInit(void)
{
    /* The sentinels precede detection so a build with no serialised rangefinder
     * still reports OUT_OF_RANGE instead of the zero-initialised altitude. */
    rangefinder.rawAltitude = RANGEFINDER_OUT_OF_RANGE;
    rangefinder.calculatedAltitude = RANGEFINDER_OUT_OF_RANGE;

    if (!rangefinderDetect(&rangefinder.dev,
                           rangefinderConfig.rangefinder_hardware)) {
        return false;
    }

    rangefinder.dev.init(&rangefinder.dev);
    rangefinder.maxTiltCos =
        coneCosQ16(rangefinder.dev.detectionConeExtendedDeciDegrees);
    rangefinder.lastValidResponseTimeMs = platformMillis();

    return true;
}

/* iNav common/maths.c:295-299 and 319-328. */
#define QMF_SORT(type, a, b) { if ((a) > (b)) QMF_SWAP(type, (a), (b)); }
#define QMF_SWAP(type, a, b) { type temp = (a); (a) = (b); (b) = temp; }

static int32_t quickMedianFilter5(int32_t *v)
{
    int32_t p[5];

    memcpy(p, v, sizeof(p));

    QMF_SORT(int32_t, p[0], p[1]); QMF_SORT(int32_t, p[3], p[4]);
    QMF_SORT(int32_t, p[0], p[3]); QMF_SORT(int32_t, p[1], p[4]);
    QMF_SORT(int32_t, p[1], p[2]); QMF_SORT(int32_t, p[2], p[3]);
    QMF_SORT(int32_t, p[1], p[2]);
    return p[2];
}

/* iNav sensors/rangefinder.c:207-223. */
static int32_t applyMedianFilter(int32_t newReading)
{
    #define DISTANCE_SAMPLES_MEDIAN 5
    static int32_t filterSamples[DISTANCE_SAMPLES_MEDIAN];
    static int filterSampleIndex = 0;
    static bool medianFilterReady = false;

    if (newReading > RANGEFINDER_OUT_OF_RANGE) {
        filterSamples[filterSampleIndex] = newReading;
        ++filterSampleIndex;
        if (filterSampleIndex == DISTANCE_SAMPLES_MEDIAN) {
            filterSampleIndex = 0;
            medianFilterReady = true;
        }
    }
    return medianFilterReady ? quickMedianFilter5(filterSamples) : newReading;
}

/* iNav sensors/rangefinder.c:228-235.  iNav returns MS2US(delayMs) so the
 * scheduler can reschedule; this tree's fixed scheduler consumes milliseconds,
 * so the same driver delay is returned in ms. */
int32_t rangefinderUpdate(void)
{
    if (rangefinder.dev.update) {
        rangefinder.dev.update(&rangefinder.dev);
    }

    return (int32_t)rangefinder.dev.delayMs;
}

/* iNav sensors/rangefinder.c:240-285. */
bool rangefinderProcess(q16_t cosTiltAngle)
{
    if (rangefinder.dev.read) {
        const int32_t distance = rangefinder.dev.read(&rangefinder.dev);

        /* iNav :245-248. */
        if (distance == RANGEFINDER_NO_NEW_DATA) {
            return false;
        }

        if (distance >= 0) {
            /* iNav :250-257. */
            rangefinder.lastValidResponseTimeMs = platformMillis();
            rangefinder.rawAltitude = distance;

            if (rangefinderConfig.use_median_filtering) {
                rangefinder.rawAltitude =
                    applyMedianFilter(rangefinder.rawAltitude);
            }
        } else if (distance == RANGEFINDER_OUT_OF_RANGE) {
            /* iNav :258-261. */
            rangefinder.lastValidResponseTimeMs = platformMillis();
            rangefinder.rawAltitude = RANGEFINDER_OUT_OF_RANGE;
        } else {
            /* iNav :262-265. */
            rangefinder.rawAltitude = RANGEFINDER_HARDWARE_FAILURE;
        }
    } else {
        /* iNav :267-270. */
        rangefinder.rawAltitude = RANGEFINDER_OUT_OF_RANGE;
    }

    /* iNav :272-282, altitude * cosine in q16. */
    if (cosTiltAngle < rangefinder.maxTiltCos ||
        rangefinder.rawAltitude < 0) {
        rangefinder.calculatedAltitude = RANGEFINDER_OUT_OF_RANGE;
    } else {
        rangefinder.calculatedAltitude =
            (int32_t)(((int64_t)rangefinder.rawAltitude * cosTiltAngle) >> 16);
    }

    return true;
}

/* iNav sensors/rangefinder.c:291-294. */
int32_t rangefinderGetLatestAltitude(void)
{
    return rangefinder.calculatedAltitude;
}

/* iNav sensors/rangefinder.c:296-298. */
int32_t rangefinderGetLatestRawAltitude(void)
{
    return rangefinder.rawAltitude;
}

/* iNav sensors/rangefinder.c:300-303. */
bool rangefinderIsHealthy(void)
{
    return (platformMillis() - rangefinder.lastValidResponseTimeMs) <
           RANGEFINDER_HARDWARE_TIMEOUT_MS;
}

uint8_t rangefinderGetRequestedHardware(void)
{
    return s_requestedHardware;
}

uint8_t rangefinderGetDetectedHardware(void)
{
    return s_detectedHardware;
}

bool rangefinderIsDetected(void)
{
    return s_detectedHardware != RANGEFINDER_NONE;
}