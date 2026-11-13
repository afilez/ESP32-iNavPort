/*
 * FAKE GNSS provider injection.
 *
 * Reference: iNav 8.0 src/main/io/gps_fake.c:53-97.
 */

#include "nav/gps_fake.h"

#include <string.h>

void gpsFakeSet(uint8_t fixType, uint8_t numSat, int32_t latE7, int32_t lonE7,
                int32_t altMm, int16_t speedCms, int16_t courseCdeg,
                int16_t velN, int16_t velE, int16_t velD,
                const gnssDateTime_t *time)
{
    gnssFix_t fix;
    gnssFix_t published;

    memset(&fix, 0, sizeof(fix));
    memset(&published, 0, sizeof(published));
    (void)gnssGetFix(&published);

    fix.fixType = fixType;
    fix.satellites = numSat;
    fix.latE7 = latE7;
    fix.lonE7 = lonE7;
    fix.altMm = altMm;
    fix.speedCms = speedCms;
    fix.courseCdeg = courseCdeg;
    fix.velNE_cms[0] = velN;
    fix.velNE_cms[1] = velE;
    fix.velD_cms = velD;
    fix.hdop = published.fixType == 0U ? 9999U : 100U;
    fix.ephCm = 100U;
    fix.epvCm = 100U;
    fix.validVelNE = true;
    fix.validVelD = true;
    fix.validEPE = true;
    fix.validTime = published.validTime;

    if (time != NULL) {
        fix.year = time->year;
        fix.month = time->month;
        fix.day = time->day;
        fix.hour = time->hour;
        fix.minute = time->minute;
        fix.second = time->second;
        fix.millis = time->millis;
        fix.validTime = published.fixType >= 3U;
    }

    gnssSolutionWriteDriver(&fix);
    gnssSolutionPublish(false);
}
