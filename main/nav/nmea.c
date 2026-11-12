/*
 * NMEA 0183 parser (N1).
 *
 * Contract: docs/fc/components/n1-nmea-parser.md sections 3, 4 and 5.
 * Reference: iNav 8.0 src/main/io/gps_nmea.c:118-250 (GGA/RMC decoding).
 */

#include "nav/nmea.h"

#include "nav/gnss_solution.h"
#include "nav/gnss_uart.h"
#include "platform.h"

#include <stddef.h>
#include <string.h>

#define NMEA_MAX_FIELDS 20U
#define NMEA_FRACTION_DIGITS 7
#define NMEA_COORD_SCALE 10000000LL
/* iNav gps.c:514-522 caps hdop and EPE at 9999. */
#define NMEA_PRECISION_UNKNOWN 9999U
/* iNav gps_private.h:24 GPS_HDOP_TO_EPH_MULTIPLIER. */
#define NMEA_HDOP_TO_EPH_MULTIPLIER 2U

typedef struct {
    const char *ptr;
    uint16_t len;
} nmeaField_t;

typedef struct {
    char text[NMEA_MAX_SENTENCE];
    uint16_t len;
    bool collecting;
    bool overflow;
} nmeaRx_t;

static nmeaRx_t s_rx;
static gnssFix_t s_fix;

static int32_t saturateInt32(int64_t value)
{
    if (value > INT32_MAX) {
        return INT32_MAX;
    }
    if (value < INT32_MIN) {
        return INT32_MIN;
    }
    return (int32_t)value;
}

static int hexDigit(char c)
{
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'A' && c <= 'F') {
        return c - 'A' + 10;
    }
    if (c >= 'a' && c <= 'f') {
        return c - 'a' + 10;
    }
    return -1;
}

static bool isDigit(char c)
{
    return c >= '0' && c <= '9';
}

static bool parseUnsigned(const char *s, uint16_t len, uint32_t max,
                          uint32_t *out)
{
    uint32_t value = 0;
    uint16_t i;

    if (len == 0) {
        return false;
    }
    for (i = 0; i < len; i++) {
        uint32_t digit;

        if (!isDigit(s[i])) {
            return false;
        }
        digit = (uint32_t)(s[i] - '0');
        if (digit > max || value > (max - digit) / 10U) {
            return false;
        }
        value = value * 10U + digit;
    }
    *out = value;
    return true;
}

static int32_t decimalPlaces(int32_t scale)
{
    switch (scale) {
    case 1:
        return 0;
    case 10:
        return 1;
    case 100:
        return 2;
    case 1000:
        return 3;
    default:
        return -1;
    }
}

static bool parseDecimalScale(const char *s, uint16_t len, int32_t scale,
                              int64_t *out)
{
    int32_t need = decimalPlaces(scale);
    int32_t got = 0;
    uint16_t i = 0;
    int64_t whole = 0;
    int64_t frac = 0;
    bool negative = false;
    bool roundUp = false;

    if (need < 0 || len == 0) {
        return false;
    }
    if (s[i] == '-' || s[i] == '+') {
        negative = (s[i] == '-');
        i++;
    }
    if (i >= len || !isDigit(s[i])) {
        return false;
    }
    while (i < len && isDigit(s[i])) {
        if (whole > (INT64_MAX - 9) / 10) {
            return false;
        }
        whole = whole * 10 + (int64_t)(s[i] - '0');
        i++;
    }
    if (i < len && s[i] == '.') {
        i++;
        if (i >= len) {
            return false;
        }
        while (i < len) {
            if (!isDigit(s[i])) {
                return false;
            }
            if (got < need) {
                frac = frac * 10 + (int64_t)(s[i] - '0');
                got++;
            } else if (got == need) {
                if (s[i] >= '5') {
                    roundUp = true;
                }
                got++;
            }
            i++;
        }
    } else if (i < len) {
        return false;
    }
    while (got < need) {
        frac *= 10;
        got++;
    }
    if (roundUp) {
        frac++;
    }
    if (whole > (INT64_MAX - frac) / scale) {
        return false;
    }
    whole = whole * scale + frac;
    *out = negative ? -whole : whole;
    return true;
}

static bool parseUtc(const char *s, uint16_t len, uint32_t *outMs)
{
    uint32_t hh;
    uint32_t mm;
    uint32_t ss;
    uint32_t ms = 0;
    uint16_t i;
    bool roundUp = false;
    int32_t got = 0;

    if (len < 6) {
        return false;
    }
    if (!parseUnsigned(s, 2, 23, &hh) ||
        !parseUnsigned(s + 2, 2, 59, &mm) ||
        !parseUnsigned(s + 4, 2, 60, &ss)) {
        return false;
    }
    if (len > 6) {
        if (s[6] != '.') {
            return false;
        }
        for (i = 7; i < len; i++) {
            if (!isDigit(s[i])) {
                return false;
            }
            if (got < 3) {
                ms = ms * 10U + (uint32_t)(s[i] - '0');
                got++;
            } else if (got == 3) {
                if (s[i] >= '5') {
                    roundUp = true;
                }
                got++;
            }
        }
        if (got == 0) {
            return false;
        }
        while (got < 3) {
            ms *= 10U;
            got++;
        }
        if (roundUp) {
            ms++;
            if (ms >= 1000U) {
                ms -= 1000U;
                ss++;
                if (ss == 60U) {
                    ss = 0;
                    mm++;
                    if (mm == 60U) {
                        mm = 0;
                        hh++;
                    }
                }
            }
        }
    }
    *outMs = ((hh * 3600U + mm * 60U + ss) * 1000U) + ms;
    return true;
}

static bool parseCoordinate(const char *s, uint16_t len, bool latitude,
                            int32_t *outE7)
{
    uint16_t dot = len;
    uint32_t raw = 0;
    uint32_t degrees;
    uint32_t minutes;
    int64_t frac = 0;
    int32_t got = 0;
    bool roundUp = false;
    uint16_t i;
    int64_t e7;

    for (i = 0; i < len; i++) {
        if (s[i] == '.') {
            dot = i;
            break;
        }
    }
    if (dot != (uint16_t)(latitude ? 4 : 5)) {
        return false;
    }
    for (i = 0; i < dot; i++) {
        if (!isDigit(s[i])) {
            return false;
        }
        raw = raw * 10U + (uint32_t)(s[i] - '0');
    }
    degrees = raw / 100U;
    minutes = raw % 100U;
    if (minutes >= 60U) {
        return false;
    }
    if (dot < len) {
        if (dot + 1U >= len) {
            return false;
        }
        for (i = dot + 1U; i < len; i++) {
            if (!isDigit(s[i])) {
                return false;
            }
            if (got < NMEA_FRACTION_DIGITS) {
                frac = frac * 10 + (int64_t)(s[i] - '0');
                got++;
            } else if (got == NMEA_FRACTION_DIGITS) {
                if (s[i] >= '5') {
                    roundUp = true;
                }
                got++;
            }
        }
    }
    while (got < NMEA_FRACTION_DIGITS) {
        frac *= 10;
        got++;
    }
    if (roundUp) {
        frac++;
        if (frac == NMEA_COORD_SCALE) {
            frac = 0;
            minutes++;
            if (minutes == 60U) {
                minutes = 0;
                degrees++;
            }
        }
    }
    if (degrees > (latitude ? 90U : 180U)) {
        return false;
    }
    e7 = (int64_t)degrees * NMEA_COORD_SCALE +
         ((int64_t)minutes * NMEA_COORD_SCALE + frac + 30) / 60;
    if (e7 > (latitude ? 900000000LL : 1800000000LL)) {
        return false;
    }
    *outE7 = (int32_t)e7;
    return true;
}

static uint16_t splitFields(const char *body, uint16_t len,
                            nmeaField_t *fields, uint16_t maxFields)
{
    uint16_t count = 0;
    uint16_t start = 0;
    uint16_t i;

    for (i = 0; i <= len; i++) {
        if (i == len || body[i] == ',') {
            if (count >= maxFields) {
                return 0;
            }
            fields[count].ptr = body + start;
            fields[count].len = (uint16_t)(i - start);
            count++;
            start = (uint16_t)(i + 1U);
        }
    }
    return count;
}

/*
 * iNav gps_nmea.c:67-84 grab_fields(): keep `mult` fractional digits
 * (mult == 0 keeps the integer part only); the 16th character aborts.
 */
static uint32_t grabFields(const nmeaField_t *field, uint8_t mult)
{
    uint16_t limit = field->len;
    uint16_t i;
    uint32_t value = 0;

    for (i = 0; i < limit; i++) {
        if (field->ptr[i] == '.') {
            i++;
            if (mult == 0U) {
                break;
            }
            limit = (uint16_t)(i + mult);
            if (limit > field->len) {
                limit = field->len;
            }
        }
        if (i >= limit) {
            break;
        }
        value *= 10U;
        if (field->ptr[i] >= '0' && field->ptr[i] <= '9') {
            value += (uint32_t)(field->ptr[i] - '0');
        }
        if (i >= 15U) {
            return 0U;
        }
    }
    return value;
}

/* iNav gps_nmea.c:123-128: only GP/GN GGA and RMC are decoded. */
static bool sentenceIs(const nmeaField_t *field, const char *sentence)
{
    return field->len == 5U && memcmp(field->ptr, sentence, 5U) == 0;
}

static bool applyGga(const nmeaField_t *f, uint16_t count)
{
    uint32_t utc = s_fix.utcMsOfDay;
    bool haveUtc = false;
    bool fix;
    int32_t latE7;
    int32_t lonE7;
    int32_t altMm;
    uint32_t hdop;
    uint32_t epe;
    int64_t scaled;

    if (count < 10U) {
        return false;
    }

    /* Local compatibility: GGA time is still parsed.  iNav leaves the GGA
       time case disabled (gps_nmea.c:134-135); RMC owns date/time. */
    if (f[1].len > 0U) {
        if (!parseUtc(f[1].ptr, f[1].len, &utc)) {
            return false;
        }
        haveUtc = true;
    }

    /* iNav gps_nmea.c:150-156: fix means field 6 starts above '0'. */
    fix = f[6].len > 0U && f[6].ptr[0] > '0';

    /* iNav gps_nmea.c:157-159,203: numSat is always copied from field 7. */
    s_fix.satellites = (uint8_t)grabFields(&f[7], 0U);

    if (!fix) {
        /* iNav gps_nmea.c:217-219: only fixType changes; hdop/eph/epv/llh and
           the last position stay untouched. */
        s_fix.fixType = 0U;
        /* iNav gps_nmea.c:221-223. */
        s_fix.validVelNE = false;
        s_fix.validVelD = false;
        if (haveUtc) {
            s_fix.utcMsOfDay = utc;
        }
        return true;
    }

    if (f[2].len == 0U || f[3].len == 0U || f[4].len == 0U ||
        f[5].len == 0U || f[9].len == 0U) {
        return false;
    }
    if (!parseCoordinate(f[2].ptr, f[2].len, true, &latE7) ||
        (f[3].ptr[0] != 'N' && f[3].ptr[0] != 'S') ||
        !parseCoordinate(f[4].ptr, f[4].len, false, &lonE7) ||
        (f[5].ptr[0] != 'E' && f[5].ptr[0] != 'W')) {
        return false;
    }
    if (f[3].ptr[0] == 'S') {
        latE7 = -latE7;
    }
    if (f[5].ptr[0] == 'W') {
        lonE7 = -lonE7;
    }
    if (!parseDecimalScale(f[9].ptr, f[9].len, 1000, &scaled)) {
        return false;
    }
    altMm = saturateInt32(scaled);

    /* iNav gps_nmea.c:160-161 with gps.c:519-522. */
    hdop = grabFields(&f[8], 1U) * 10U;
    if (hdop > NMEA_PRECISION_UNKNOWN) {
        hdop = NMEA_PRECISION_UNKNOWN;
    }
    epe = hdop * NMEA_HDOP_TO_EPH_MULTIPLIER;
    if (epe > NMEA_PRECISION_UNKNOWN) {
        epe = NMEA_PRECISION_UNKNOWN;
    }

    s_fix.latE7 = latE7;
    s_fix.lonE7 = lonE7;
    s_fix.altMm = altMm;
    s_fix.fixType = 2U; /* iNav gps_nmea.c:205 GPS_FIX_3D */
    s_fix.hdop = (uint16_t)hdop;
    s_fix.ephCm = (uint16_t)epe;
    s_fix.epvCm = (uint16_t)epe;
    s_fix.validEPE = false;   /* iNav gps_nmea.c:215 */
    s_fix.validVelNE = false; /* iNav gps_nmea.c:221-223 */
    s_fix.validVelD = false;
    if (haveUtc) {
        s_fix.utcMsOfDay = utc;
    }
    return true;
}

static bool applyRmc(const nmeaField_t *f, uint16_t count)
{
    uint32_t date;
    uint32_t time;

    if (count < 10U) {
        return false;
    }

    /* iNav gps_nmea.c:171-172. */
    time = grabFields(&f[1], 2U);
    /* iNav gps_nmea.c:174-175. */
    s_fix.speedCms = (int32_t)((grabFields(&f[7], 1U) * 5144U) / 1000U);
    /* iNav gps_nmea.c:177-178: ground course is degrees * 10. */
    s_fix.courseCdeg = (int32_t)(grabFields(&f[8], 1U) * 10U);
    /* iNav gps_nmea.c:180-181. */
    date = grabFields(&f[9], 0U);

    /* iNav never reads the RMC status field (gps_nmea.c:168-183), so an RMC
       "V" sentence does not change fixType.  Position fields 3-6 are not
       parsed either; GGA owns lat/lon/alt. */

    if (time != 0U) {
        s_fix.hour = (uint8_t)((time / 1000000U) % 100U);
        s_fix.minute = (uint8_t)((time / 10000U) % 100U);
        s_fix.second = (uint8_t)((time / 100U) % 100U);
        /* iNav gps_nmea.c:237: (time & 100) * 10, bitwise AND kept as is. */
        s_fix.millis = (uint16_t)((time & 100U) * 10U);
        s_fix.utcMsOfDay =
            ((uint32_t)s_fix.hour * 3600U + (uint32_t)s_fix.minute * 60U +
             (uint32_t)s_fix.second) * 1000U + (uint32_t)s_fix.millis;
    }

    /* iNav gps_nmea.c:229-242. */
    if (date != 0U && time != 0U) {
        s_fix.year = (uint16_t)((date % 100U) + 2000U);
        s_fix.month = (uint8_t)((date / 100U) % 100U);
        s_fix.day = (uint8_t)((date / 10000U) % 100U);
        s_fix.validTime = true;
    } else {
        s_fix.validTime = false;
    }
    return true;
}

static void finishSentence(uint16_t len)
{
    nmeaField_t fields[NMEA_MAX_FIELDS];
    uint16_t count;
    uint16_t star = 0;
    uint16_t i;
    uint8_t checksum = 0;
    uint8_t expected;
    int high;
    int low;

    if (len >= 2U && s_rx.text[len - 1U] == '\r') {
        len--;
    }
    if (len < 3U || s_rx.text[0] != '$') {
        return;
    }
    for (i = 1; i < len; i++) {
        if (s_rx.text[i] == '*') {
            star = i;
            break;
        }
    }
    if (star < 2U || (uint32_t)len != (uint32_t)star + 3U) {
        return;
    }
    high = hexDigit(s_rx.text[star + 1U]);
    low = hexDigit(s_rx.text[star + 2U]);
    if (high < 0 || low < 0) {
        gnssStatsError();
        return;
    }
    for (i = 1; i < star; i++) {
        checksum ^= (uint8_t)s_rx.text[i];
    }
    expected = (uint8_t)(((uint8_t)high << 4) | (uint8_t)low);
    if (checksum != expected) {
        gnssStatsError();
        return;
    }
    count = splitFields(s_rx.text + 1, (uint16_t)(star - 1U), fields,
                        NMEA_MAX_FIELDS);
    if (count == 0) {
        return;
    }
    if (sentenceIs(&fields[0], "GPGGA") ||
        sentenceIs(&fields[0], "GNGGA")) {
        gnssStatsPacket();
        if (!applyGga(fields, count)) {
            return;
        }
    } else if (sentenceIs(&fields[0], "GPRMC") ||
               sentenceIs(&fields[0], "GNRMC")) {
        gnssStatsPacket();
        if (!applyRmc(fields, count)) {
            return;
        }
    } else {
        return;
    }
    gnssSolutionWriteDriver(&s_fix);
    gnssSolutionPublish(false);
}

bool gnssInit(void)
{
    memset(&s_rx, 0, sizeof(s_rx));
    memset(&s_fix, 0, sizeof(s_fix));
    /* iNav gps.c:415-428 gpsResetSolution(): accuracy starts at 9999. */
    s_fix.hdop = NMEA_PRECISION_UNKNOWN;
    s_fix.ephCm = NMEA_PRECISION_UNKNOWN;
    s_fix.epvCm = NMEA_PRECISION_UNKNOWN;
    gnssSolutionReset();
    return true;
}

int gnssFeedBytes(const uint8_t *data, int len)
{
    int i;

    if (data == NULL || len <= 0) {
        return 0;
    }
    for (i = 0; i < len; i++) {
        char c = (char)data[i];

        if (c == '\n') {
            if (s_rx.collecting && !s_rx.overflow) {
                finishSentence(s_rx.len);
            }
            s_rx.collecting = false;
            s_rx.overflow = false;
            s_rx.len = 0;
            continue;
        }
        if (c == '$') {
            s_rx.collecting = true;
            s_rx.overflow = false;
            s_rx.len = 0;
            s_rx.text[s_rx.len] = c;
            s_rx.len++;
            continue;
        }
        if (!s_rx.collecting) {
            continue;
        }
        if (s_rx.len < NMEA_MAX_SENTENCE) {
            s_rx.text[s_rx.len] = c;
            s_rx.len++;
        } else {
            s_rx.overflow = true;
        }
    }
    return len;
}

void gnssProcess(void)
{
    uint8_t buf[64];
    int count;

    do {
        count = uartReadGNSS(buf, (int)sizeof(buf), 0);
        if (count > 0) {
            (void)gnssFeedBytes(buf, count);
        }
    } while (count > 0);
}

uint32_t gnssChecksumErrors(void)
{
    return gnssStatsSnapshot().errors;
}

void gnssInjectFix(const gnssFix_t *fix)
{
    if (fix == NULL) {
        return;
    }
    gnssSolutionWriteDriver(fix);
    gnssSolutionPublish(false);
}

#if defined(TEST_MODE)
void gnssSetFixForTest(const gnssFix_t *fix)
{
    gnssInjectFix(fix);
}
#endif
