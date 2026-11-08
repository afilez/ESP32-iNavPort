/*
 * NMEA 0183 parser (N1).
 *
 * Contract: docs/fc/components/n1-nmea-parser.md sections 3, 4 and 5.
 * Reference: iNav 6.0 GNSS/NMEA handling; NMEA 0183 GGA/RMC/VTG field order.
 */

#include "nav/nmea.h"

#include "nav/gnss_uart.h"
#include "platform.h"

#include <stddef.h>

#define NMEA_MAX_FIELDS 20U
#define NMEA_FRACTION_DIGITS 7
#define NMEA_CDEG_WRAP 36000LL
#define NMEA_COORD_SCALE 10000000LL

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
static uint32_t s_lastUpdateMs;
static uint32_t s_checksumErrors;
static bool s_haveFix;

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

static bool isUpper(char c)
{
    return c >= 'A' && c <= 'Z';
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

static bool parseCourse(const char *s, uint16_t len, int32_t *outCdeg)
{
    int64_t value;

    if (!parseDecimalScale(s, len, 100, &value) || value < 0) {
        return false;
    }
    value %= NMEA_CDEG_WRAP;
    *outCdeg = (int32_t)value;
    return true;
}

static bool knotsToCms(int64_t milliKnots, int32_t *outCms)
{
    int64_t value;

    if (milliKnots > INT64_MAX / 463) {
        *outCms = INT32_MAX;
        return true;
    }
    if (milliKnots < INT64_MIN / 463) {
        *outCms = INT32_MIN;
        return true;
    }
    value = milliKnots * 463;
    if (value >= 0) {
        value = (value + 4500) / 9000;
    } else {
        value = (value - 4500) / 9000;
    }
    *outCms = saturateInt32(value);
    return true;
}

static bool kmhToCms(int64_t milliKmh, int32_t *outCms)
{
    int64_t value = milliKmh;

    if (value >= 0) {
        value = (value + 18) / 36;
    } else {
        value = (value - 18) / 36;
    }
    *outCms = saturateInt32(value);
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

static bool sentenceType(const nmeaField_t *field, const char *type)
{
    return field->len == 5 &&
           isUpper(field->ptr[0]) &&
           isUpper(field->ptr[1]) &&
           field->ptr[2] == type[0] &&
           field->ptr[3] == type[1] &&
           field->ptr[4] == type[2];
}

static bool applyGga(const nmeaField_t *f, uint16_t count)
{
    uint32_t value;
    uint8_t fixType;
    uint8_t satellites = 0;
    uint16_t hdop = s_fix.hdop;
    uint32_t utc = s_fix.utcMsOfDay;
    int32_t latE7;
    int32_t lonE7;
    int32_t altMm;
    int64_t scaled;
    bool haveUtc = false;

    if (count < 10U) {
        return false;
    }
    if (!parseUnsigned(f[6].ptr, f[6].len, 255U, &value)) {
        return false;
    }
    fixType = (uint8_t)value;

    if (f[7].len > 0) {
        if (!parseUnsigned(f[7].ptr, f[7].len, 255U, &value)) {
            return false;
        }
        satellites = (uint8_t)value;
    }
    if (f[8].len > 0) {
        if (!parseDecimalScale(f[8].ptr, f[8].len, 100, &scaled) ||
            scaled < 0) {
            return false;
        }
        if (scaled > 65535) {
            scaled = 65535;
        }
        hdop = (uint16_t)scaled;
    }
    if (f[1].len > 0) {
        if (!parseUtc(f[1].ptr, f[1].len, &utc)) {
            return false;
        }
        haveUtc = true;
    }

    if (fixType >= 2U) {
        if (f[1].len == 0 || f[2].len == 0 || f[3].len == 0 ||
            f[4].len == 0 || f[5].len == 0 || f[9].len == 0) {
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

        s_fix.latE7 = latE7;
        s_fix.lonE7 = lonE7;
        s_fix.altMm = altMm;
    }
    s_fix.fixType = fixType;
    s_fix.satellites = satellites;
    s_fix.hdop = hdop;
    if (haveUtc) {
        s_fix.utcMsOfDay = utc;
    }
    s_fix.valid = fixType >= 2U;
    s_lastUpdateMs = platformMillis();
    s_haveFix = true;
    return true;
}

static bool applyRmc(const nmeaField_t *f, uint16_t count)
{
    uint32_t utc = s_fix.utcMsOfDay;
    int32_t latE7;
    int32_t lonE7;
    int32_t speedCms;
    int32_t courseCdeg;
    int64_t scaled;
    uint16_t i;
    bool haveUtc = false;

    if (count < 10U || f[2].len != 1U) {
        return false;
    }
    if (f[2].ptr[0] != 'A' && f[2].ptr[0] != 'V') {
        return false;
    }
    if (f[1].len > 0) {
        if (!parseUtc(f[1].ptr, f[1].len, &utc)) {
            return false;
        }
        haveUtc = true;
    }
    if (f[2].ptr[0] == 'V') {
        s_fix.fixType = 0U;
        s_fix.valid = false;
        if (haveUtc) {
            s_fix.utcMsOfDay = utc;
        }
        s_lastUpdateMs = platformMillis();
        s_haveFix = true;
        return true;
    }
    if (!haveUtc || f[3].len == 0 || f[4].len == 0 ||
        f[5].len == 0 || f[6].len == 0 || f[7].len == 0 ||
        f[8].len == 0 || f[9].len != 6U) {
        return false;
    }
    for (i = 0; i < 6U; i++) {
        if (!isDigit(f[9].ptr[i])) {
            return false;
        }
    }
    if (!parseCoordinate(f[3].ptr, f[3].len, true, &latE7) ||
        (f[4].ptr[0] != 'N' && f[4].ptr[0] != 'S') ||
        !parseCoordinate(f[5].ptr, f[5].len, false, &lonE7) ||
        (f[6].ptr[0] != 'E' && f[6].ptr[0] != 'W')) {
        return false;
    }
    if (f[4].ptr[0] == 'S') {
        latE7 = -latE7;
    }
    if (f[6].ptr[0] == 'W') {
        lonE7 = -lonE7;
    }
    if (!parseDecimalScale(f[7].ptr, f[7].len, 1000, &scaled)) {
        return false;
    }
    (void)knotsToCms(scaled, &speedCms);
    if (!parseCourse(f[8].ptr, f[8].len, &courseCdeg)) {
        return false;
    }

    s_fix.latE7 = latE7;
    s_fix.lonE7 = lonE7;
    s_fix.speedCms = speedCms;
    s_fix.courseCdeg = courseCdeg;
    s_fix.utcMsOfDay = utc;
    s_fix.valid = true;
    s_lastUpdateMs = platformMillis();
    s_haveFix = true;
    return true;
}

static bool applyVtg(const nmeaField_t *f, uint16_t count)
{
    int32_t courseCdeg = s_fix.courseCdeg;
    int32_t speedCms = s_fix.speedCms;
    int64_t scaled;
    bool updated = false;

    if (count < 2U) {
        return false;
    }
    if (f[1].len > 0) {
        if (!parseCourse(f[1].ptr, f[1].len, &courseCdeg)) {
            return false;
        }
        updated = true;
    }
    if (f[5].len > 0) {
        if (!parseDecimalScale(f[5].ptr, f[5].len, 1000, &scaled)) {
            return false;
        }
        (void)knotsToCms(scaled, &speedCms);
        updated = true;
    } else if (count > 7U && f[7].len > 0) {
        if (!parseDecimalScale(f[7].ptr, f[7].len, 1000, &scaled)) {
            return false;
        }
        (void)kmhToCms(scaled, &speedCms);
        updated = true;
    }
    if (!updated) {
        return false;
    }
    s_fix.courseCdeg = courseCdeg;
    s_fix.speedCms = speedCms;
    s_lastUpdateMs = platformMillis();
    s_haveFix = true;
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
        s_checksumErrors++;
        return;
    }
    for (i = 1; i < star; i++) {
        checksum ^= (uint8_t)s_rx.text[i];
    }
    expected = (uint8_t)(((uint8_t)high << 4) | (uint8_t)low);
    if (checksum != expected) {
        s_checksumErrors++;
        return;
    }
    count = splitFields(s_rx.text + 1, (uint16_t)(star - 1U), fields,
                        NMEA_MAX_FIELDS);
    if (count == 0) {
        return;
    }
    if (sentenceType(&fields[0], "GGA")) {
        (void)applyGga(fields, count);
    } else if (sentenceType(&fields[0], "RMC")) {
        (void)applyRmc(fields, count);
    } else if (sentenceType(&fields[0], "VTG")) {
        (void)applyVtg(fields, count);
    } else {
        return;
    }
    /* iNav io/gps_nmea.c: "NMEA does not report VELNED". */
    s_fix.validVelNE = false;
    s_fix.validVelD = false;
}

bool gnssInit(void)
{
    uint16_t i;

    s_rx.len = 0;
    s_rx.collecting = false;
    s_rx.overflow = false;
    for (i = 0; i < NMEA_MAX_SENTENCE; i++) {
        s_rx.text[i] = '\0';
    }
    s_fix.latE7 = 0;
    s_fix.lonE7 = 0;
    s_fix.altMm = 0;
    s_fix.speedCms = 0;
    s_fix.courseCdeg = 0;
    s_fix.fixType = 0;
    s_fix.satellites = 0;
    s_fix.hdop = 0;
    s_fix.timestampMs = 0;
    s_fix.valid = false;
    s_fix.utcMsOfDay = 0;
    s_fix.velNE_cms[0] = 0;
    s_fix.velNE_cms[1] = 0;
    s_fix.velD_cms = 0;
    s_fix.validVelNE = false;
    s_fix.validVelD = false;
    s_lastUpdateMs = 0;
    s_checksumErrors = 0;
    s_haveFix = false;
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

bool gnssGetFix(gnssFix_t *out)
{
    uint32_t age;

    if (out == NULL || !s_haveFix) {
        return false;
    }
    *out = s_fix;
    out->timestampMs = s_lastUpdateMs;
    age = platformMillis() - s_lastUpdateMs;
    out->valid = s_fix.valid && s_fix.fixType >= 2U &&
                 age <= NMEA_FIX_TIMEOUT_MS;
    return true;
}

uint32_t gnssChecksumErrors(void)
{
    return s_checksumErrors;
}

void gnssInjectFix(const gnssFix_t *fix)
{
    if (fix == NULL) {
        return;
    }
    s_fix = *fix;
    s_lastUpdateMs = platformMillis();
    s_haveFix = true;
}

#if defined(TEST_MODE)
void gnssSetFixForTest(const gnssFix_t *fix)
{
    gnssInjectFix(fix);
}
#endif
