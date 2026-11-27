/*
 * MSP GPS provider decoder.
 *
 * Reference: iNav 8.0 src/main/io/gps_msp.c:71-109.
 */

#include "nav/gps_msp.h"

#include "math/fixed.h"
#include "nav/gnss_solution.h"

#include <string.h>

#define MSP_GPS_PAYLOAD_LEN 52U

static uint16_t getU16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t getU32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int32_t getI32(const uint8_t *p)
{
    return (int32_t)getU32(p);
}

static uint8_t mapFixType(uint8_t mspFixType)
{
    if (mspFixType == 2U) {
        return 1U;
    }
    if (mspFixType >= 3U) {
        return 2U;
    }
    return 0U;
}

static uint16_t clampPrecision(uint32_t value)
{
    return value > 9999U ? 9999U : (uint16_t)value;
}

bool gpsMspProcessMessage(const uint8_t *payload, size_t len)
{
    gnssFix_t fix;
    uint8_t wireFixType;
    int32_t velN;
    int32_t velE;
    uint16_t hdop;

    if (payload == NULL || len != MSP_GPS_PAYLOAD_LEN) {
        return false;
    }

    memset(&fix, 0, sizeof(fix));
    wireFixType = payload[7];
    fix.fixType = mapFixType(wireFixType);
    fix.satellites = payload[8];
    fix.lonE7 = getI32(&payload[17]);
    fix.latE7 = getI32(&payload[21]);
    fix.altMm = getI32(&payload[25]) * 10; /* cm -> mm */
    velN = getI32(&payload[29]);
    velE = getI32(&payload[33]);
    fix.velNE_cms[0] = velN;
    fix.velNE_cms[1] = velE;
    fix.velD_cms = getI32(&payload[37]);
    /* |vel| is a cm/s ground vector; the squared sum fits int64 for any
     * int32 components.  sqrtI64 replaces the soft-float sqrtf. */
    fix.speedCms = sqrtI64((int64_t)velN * velN + (int64_t)velE * velE);
    fix.courseCdeg = getU16(&payload[41]);
    fix.ephCm = clampPrecision(getU16(&payload[9]) / 10U);
    fix.epvCm = clampPrecision(getU16(&payload[11]) / 10U);
    hdop = getU16(&payload[15]);
    fix.hdop = hdop > 9999U ? 9999U : hdop;
    fix.validVelNE = true;
    fix.validVelD = true;
    fix.validEPE = true;

    fix.year = getU16(&payload[45]);
    fix.month = payload[47];
    fix.day = payload[48];
    fix.hour = payload[49];
    fix.minute = payload[50];
    fix.second = payload[51];
    fix.millis = 0U;
    fix.validTime = wireFixType >= 3U;

    gnssSolutionWriteDriver(&fix);
    gnssSolutionPublish(false);
    return true;
}
