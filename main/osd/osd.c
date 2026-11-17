/*
 * OSD character grid renderer.
 *
 * There is no max7456 on this board.  The grid exists so the HITL reply can
 * carry a real OSD to X-Plane and so the Configurator can design a layout
 * against the same element indexes and default positions INAV uses.
 *
 * Only elements with a live data source are drawn; every other visible
 * element stays blank rather than inventing a value.
 */
#include "osd.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "config/feature_map.h"
#include "control/pid.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "nav/alt_estimator.h"
#include "nav/geozone.h"
#include "nav/nav.h"
#include "nav/wind_estimator.h"
#include "rc/failsafe.h"
#include "platform.h"
#include "protocol/msp/msp_sensor.h"
#include "rx/rx.h"
#include "sensors/sensor_bus.h"

osdConfig_t osdConfig;

static uint8_t s_layout;
static uint16_t s_grid[OSD_ROWS][OSD_COLS];

/* main/protocol/msp/msp_fc.c owns the flight snapshot. */
extern bool controlGetPidBank(pidBank_t *out) __attribute__((weak));

/* main/protocol/msp/msp_fc.c owns the flight snapshot. */
extern bool mspFcSnapshotAttitude(int32_t *rollCdeg, int32_t *pitchCdeg,
                                  int32_t *yawCdeg, bool *valid)
    __attribute__((weak));

/*
 * Narrow host binaries link the renderer without the output or navigation
 * services, so those state accessors are weak; production resolves the strong
 * symbols.  An absent output service reads as disarmed / no rearm latch.
 */
extern bool rcOutputIsArmed(void) __attribute__((weak));
extern bool navEmergencyLandingActive(void) __attribute__((weak));
extern fwAutolandStage_t navAutolandGetStage(void) __attribute__((weak));
extern navState_t navGetMode(void) __attribute__((weak));
extern failsafePhase_e failsafePhase(void) __attribute__((weak));
extern bool failsafeIsActive(void) __attribute__((weak));
extern bool failsafeIsReceivingRxData(void) __attribute__((weak));
extern bool failsafeArmingDisabledBySystem(void) __attribute__((weak));
extern bool failsafeArmingDisabledByRxLink(void) __attribute__((weak));
extern bool waypointListValid(void) __attribute__((weak));
extern bool gnssGetFix(gnssFix_t *out) __attribute__((weak));
extern uint8_t gnssSolutionHwStatus(void) __attribute__((weak));
extern bool navigationPositionEstimateIsHealthy(void) __attribute__((weak));
extern bool geozoneIsActive(void) __attribute__((weak));
extern bool geozoneIsBlockingArming(void) __attribute__((weak));
extern geozone_t geozone __attribute__((weak));

static void gridClear(void)
{
    for (uint8_t y = 0; y < OSD_ROWS; ++y) {
        for (uint8_t x = 0; x < OSD_COLS; ++x) {
            s_grid[y][x] = SYM_BLANK;
        }
    }
}

static void putChar(uint8_t x, uint8_t y, uint16_t c)
{
    if (x >= OSD_COLS || y >= OSD_ROWS) {
        return;
    }
    s_grid[y][x] = c;
}

static uint16_t gridAt(uint8_t x, uint8_t y)
{
    if (x >= OSD_COLS || y >= OSD_ROWS) {
        return SYM_BLANK;
    }
    return s_grid[y][x];
}

static void putText(uint8_t x, uint8_t y, const char *text)
{
    if (y >= OSD_ROWS) {
        return;
    }
    for (; *text != '\0' && x < OSD_COLS; ++text, ++x) {
        s_grid[y][x] = (uint16_t)(uint8_t)*text;
    }
}

/*
 * INAV io/osd_grid.c:112-200, character form: the horizon is a row of AHI
 * glyphs whose index encodes the sub-cell slope.  Only blank cells are
 * written so an element drawn earlier (the crosshair) is not erased.
 */
static void drawArtificialHorizon(int32_t rollCdeg, int32_t pitchCdeg)
{
    const float roll = (float)rollCdeg * 0.017453292f / 100.0f;
    const float pitch = (float)pitchCdeg * 0.017453292f / 100.0f;
    const float pitchRadToChar =
        (float)(OSD_AHI_HEIGHT / 2 + 0.5) /
        (OSD_AHI_MAX_PITCH_DEG * 0.017453292f);
    const float ky = sinf(roll);
    const float kx = cosf(roll);
    const float ratio = 12.0f / 15.0f;
    const uint8_t cx = OSD_COLS / 2;
    const uint8_t cy = OSD_ROWS / 2;

    if (fabsf(ky) < fabsf(kx)) {
        for (int8_t dx = -OSD_AHI_WIDTH / 2; dx <= OSD_AHI_WIDTH / 2; dx++) {
            float fy = (ratio * dx) * (ky / kx) + pitch * pitchRadToChar + 0.49f;
            int8_t dy = (int8_t)floorf(fy);
            uint8_t chX = (uint8_t)((int)cx + dx);
            uint8_t chY = (uint8_t)((int)cy - dy);

            if (dy >= -OSD_AHI_HEIGHT / 2 && dy <= OSD_AHI_HEIGHT / 2 &&
                gridAt(chX, chY) == SYM_BLANK) {
                uint16_t c = (uint16_t)(SYM_AH_H_START +
                             ((OSD_AHI_H_SYM_COUNT - 1) -
                              (uint8_t)((fy - dy) * OSD_AHI_H_SYM_COUNT)));
                putChar(chX, chY, c);
            }
        }
    } else {
        for (int8_t dy = -OSD_AHI_HEIGHT / 2; dy <= OSD_AHI_HEIGHT / 2; dy++) {
            float fx = ((dy / ratio) - pitch * pitchRadToChar) * (kx / ky) + 0.5f;
            int8_t dx = (int8_t)floorf(fx);
            uint8_t chX = (uint8_t)((int)cx + dx);
            uint8_t chY = (uint8_t)((int)cy - dy);

            if (dx >= -OSD_AHI_WIDTH / 2 && dx <= OSD_AHI_WIDTH / 2 &&
                gridAt(chX, chY) == SYM_BLANK) {
                uint16_t c = (uint16_t)(SYM_AH_V_START +
                             (uint8_t)((fx - dx) * OSD_AHI_V_SYM_COUNT));
                putChar(chX, chY, c);
            }
        }
    }
}

/* INAV io/osd.c:2377-2415, reduced to the boxes this firmware implements. */
static const char *osdFlightModeString(void)
{
    uint32_t mask = rcModesGetBoxMask();

    /* INAV io/osd.c:2385 keys "!FS!" on FAILSAFE_MODE, not on the FAILSAFE RC
     * box (that box only blocks arming, fc_core.c:303-308). */
    if (FLIGHT_MODE(FAILSAFE_MODE)) {
        return "!FS!";
    }
    if (mask & (1u << BOXMANUAL)) {
        return "MANU";
    }
    if (mask & (1u << BOXNAVRTH)) {
        return "RTH ";
    }
    if (mask & (1u << BOXNAVPOSHOLD)) {
        return "HOLD";
    }
    if (mask & (1u << BOXNAVWP)) {
        return " WP ";
    }
    if (mask & (1u << BOXNAVALTHOLD)) {
        return " AH ";
    }
    if (mask & (1u << BOXANGLE)) {
        return "ANGL";
    }
    if (mask & (1u << BOXHORIZON)) {
        return "HOR ";
    }
    return "ACRO";
}

/* INAV io/osd.c:1508-1560: "ROL" then P/I/D/FF in %3d columns at +4/+8/+12/+16. */
static void renderPidLine(uint8_t x, uint8_t y, const char *label,
                          uint8_t pidIndex)
{
    pidBank_t bank;
    char values[20];

    if (controlGetPidBank == NULL || !controlGetPidBank(&bank)) {
        return;
    }
    putText(x, y, label);
    snprintf(values, sizeof(values), "%3u%3u%3u%3u",
             (unsigned)pidGainToWire(bank.pid[pidIndex].P),
             (unsigned)pidGainToWire(bank.pid[pidIndex].I),
             (unsigned)pidGainToWire(bank.pid[pidIndex].D),
             (unsigned)pidGainToWire(bank.pid[pidIndex].FF));
    putText((uint8_t)(x + 4u), y, values);
}

extern const altEstimate_t *altEstimatorGet(void) __attribute__((weak));

static int32_t baroAltitudeM(void)
{
    const altEstimate_t *estimate =
        altEstimatorGet != NULL ? altEstimatorGet() : NULL;

    if (estimate == NULL || !estimate->valid) {
        return 0;
    }
    return estimate->altitudeCm / 100;
}

static int32_t airspeedKmh(void)
{
    float pressure = mspSensorGetDiffPressure();
    float speed;

    if (pressure <= 0.0f) {
        return 0;
    }
    speed = sqrtf(2.0f * pressure / 1.225f) * 3.6f;
    return (int32_t)(speed + 0.5f);
}

static uint8_t digitCount(int32_t value)
{
    uint8_t digits = 1;

    while (value >= 10) {
        value /= 10;
        digits++;
    }
    return digits;
}

/*
 * iNav io/osd.c:368-391 metric branch of osdFormatVelocityStr(): a
 * three-character right-aligned field followed by SYM_KMH.
 */
static void osdFormatVelocityStr(char *buff, int32_t velCms)
{
    int32_t kmh = (int32_t)(((int64_t)velCms * 36) / 1000);
    int32_t magnitude;

    if (kmh < -99) {
        kmh = -99;
    } else if (kmh > 999) {
        kmh = 999;
    }
    magnitude = kmh < 0 ? -kmh : kmh;

    buff[0] = ' ';
    buff[1] = ' ';
    buff[2] = ' ';
    if (magnitude >= 100) {
        buff[0] = (char)('0' + magnitude / 100);
        buff[1] = (char)('0' + (magnitude / 10) % 10);
        buff[2] = (char)('0' + magnitude % 10);
    } else if (magnitude >= 10) {
        buff[1] = (char)('0' + magnitude / 10);
        buff[2] = (char)('0' + magnitude % 10);
    } else {
        buff[2] = (char)('0' + magnitude);
    }
    if (kmh < 0) {
        if (magnitude >= 10) {
            buff[0] = '-';
        } else {
            buff[1] = '-';
        }
    }
    buff[3] = (char)SYM_KMH;
    buff[4] = '\0';
}

/*
 * iNav io/osd.c:706-741 osdFormatCoordinate() with the fixed
 * coordinate_digits=9 default (settings.yaml:3758-3763).  The last integer
 * digit and the first decimal digit absorb the dot glyph offsets.
 */
static void osdFormatCoordinate(char *buff, uint8_t sym, int32_t val)
{
    const int coordinateLength = 10;
    int32_t integerPart = val / 10000000;
    int32_t decimalPartSigned = val % 10000000;
    uint32_t decimalPart =
        (uint32_t)(decimalPartSigned < 0 ? -decimalPartSigned : decimalPartSigned);
    int integerDigits;
    int decimalDigits;
    int total;

    buff[0] = (char)sym;
    if (integerPart == 0 && val < 0) {
        integerDigits = snprintf(buff + 1, 6, "-0");
    } else {
        integerDigits = snprintf(buff + 1, 6, "%ld", (long)integerPart);
    }
    decimalDigits = snprintf(buff + 1 + integerDigits, 8, "%07lu",
                             (unsigned long)decimalPart);
    buff[1 + integerDigits - 1] =
        (char)((uint8_t)buff[1 + integerDigits - 1] +
               (uint8_t)(SYM_ZERO_HALF_TRAILING_DOT - '0'));
    buff[1 + integerDigits] =
        (char)((uint8_t)buff[1 + integerDigits] +
               (uint8_t)(SYM_ZERO_HALF_LEADING_DOT - '0'));

    total = 1 + integerDigits + decimalDigits;
    while (total < coordinateLength) {
        buff[total++] = '0';
    }
    buff[coordinateLength] = '\0';
}

/*
 * iNav io/osd_utils.c:41-151 osdFormatCentiNumber(), integer path.  The
 * trailing/leading dot glyphs are folded into the last integer digit and the
 * first decimal digit.
 */
static void osdFormatCentiNumber(char *buff, int32_t centivalue,
                                 uint32_t scale, int maxDecimals,
                                 int maxScaledDecimals, int length,
                                 bool leadingZeros)
{
    char digits[12];
    char decimals[4];
    char *ptr = buff;
    int decimalCount = maxDecimals;
    bool negative = centivalue < 0;
    int32_t integerPart;
    int32_t millis;
    int digitLen;
    int remaining;

    if (negative) {
        centivalue = -centivalue;
        length--;
    }
    integerPart = centivalue / 100;
    millis = (centivalue % 100) * 10;

    digitLen = digitCount(integerPart);
    remaining = length - digitLen;
    if (remaining < 0 && scale > 0u) {
        decimalCount = maxScaledDecimals;
        integerPart /= (int32_t)scale;
        millis = (int32_t)(((centivalue % (int32_t)(100 * scale)) * 10) /
                           (int32_t)scale);
        digitLen = digitCount(integerPart);
        remaining = length - digitLen;
    }
    if (decimalCount > remaining) {
        decimalCount = remaining;
    }
    if (decimalCount > 3) {
        decimalCount = 3;
    }
    if (decimalCount < 0) {
        decimalCount = 0;
    }
    remaining -= decimalCount;

    while (remaining-- > 0) {
        *ptr++ = leadingZeros ? '0' : (char)SYM_BLANK;
    }
    if (negative) {
        *ptr++ = '-';
    }

    {
        int n = 0;
        int32_t value = integerPart;

        if (value == 0) {
            digits[n++] = '0';
        }
        while (value > 0) {
            digits[n++] = (char)('0' + value % 10);
            value /= 10;
        }
        while (n > 0) {
            *ptr++ = digits[--n];
        }
    }

    if (decimalCount > 0) {
        int factor = 3;
        int n = 0;
        int32_t value = millis;

        *(ptr - 1) = (char)((uint8_t)*(ptr - 1) +
                           (uint8_t)(SYM_ZERO_HALF_TRAILING_DOT - '0'));
        while (decimalCount < factor) {
            factor--;
            value /= 10;
        }
        if (value == 0) {
            decimals[n++] = '0';
        }
        while (value > 0) {
            decimals[n++] = (char)('0' + value % 10);
            value /= 10;
        }
        while (n < decimalCount) {
            decimals[n++] = '0';
        }
        for (int i = decimalCount - 1; i >= 0; --i) {
            *ptr++ = decimals[i];
        }
        *(ptr - decimalCount) =
            (char)((uint8_t)*(ptr - decimalCount) +
                   (uint8_t)(SYM_ZERO_HALF_LEADING_DOT - '0'));
    }
    *ptr = '\0';
}

/*
 * iNav io/osd.c:262-321 osdFormatDistanceSymbol(), metric branch.  The
 * project stores no osdConfig()->units, so this is the OSD_UNIT_METRIC path.
 */
static void osdFormatDistanceSymbol(char *buff, int32_t distCm)
{
    const int digits = 3;
    int32_t magnitude = distCm < 0 ? -distCm : distCm;
    bool scaled = magnitude >= 100 * 1000;

    osdFormatCentiNumber(buff, distCm, 1000u, 0u, 3u, digits, false);
    buff[digits] = (char)(scaled ? SYM_DIST_KM : SYM_DIST_M);
    buff[digits + 1] = '\0';
}

/*
 * iNav io/osd.c:487-538 osdFormatAltitudeSymbol(), metric branch, with the
 * official default osd_decimals_altitude = 3 (settings.yaml:3580-3586); the
 * project has no altitude-decimals setting.
 */
static void osdFormatAltitudeSymbol(char *buff, int32_t altCm)
{
    const uint8_t totalDigits = 4;
    uint8_t digits = totalDigits;
    uint8_t symbolIndex = totalDigits;
    int32_t magnitude = altCm < 0 ? -altCm : altCm;
    bool scaled = magnitude >= 100 * 1000;

    if (altCm >= 0) {
        digits--;
        buff[0] = (char)SYM_BLANK;
    }
    osdFormatCentiNumber(buff + totalDigits - digits, altCm, 1000u, 0u, 2u,
                         (int)digits, false);
    buff[symbolIndex] = (char)(scaled ? SYM_ALT_KM : SYM_ALT_M);
    buff[symbolIndex + 1] = '\0';
}

/*
 * iNav osdFormatCentiNumber(buff, centi, 0, 2, 0, 3, false) followed by
 * SYM_KMH: three characters, the last integer digit carries the trailing-dot
 * glyph, then the available decimals.
 */
static void formatWindSpeed(uint8_t x, uint8_t y, int32_t centiValue)
{
    char buff[6];
    int32_t integerPart = centiValue / 100;
    int32_t millis = (centiValue % 100) * 10;
    uint8_t digits = digitCount(integerPart);
    int remaining = 3 - (int)digits;
    int decimals = remaining < 2 ? remaining : 2;
    int ptr = 0;

    remaining -= decimals;
    while (remaining-- > 0) {
        buff[ptr++] = (char)SYM_BLANK;
    }

    {
        char tmp[4];
        uint8_t n = 0;

        if (integerPart == 0) {
            tmp[n++] = '0';
        }
        while (integerPart > 0) {
            tmp[n++] = (char)('0' + integerPart % 10);
            integerPart /= 10;
        }
        while (n > 0) {
            buff[ptr++] = tmp[--n];
        }
    }

    if (decimals > 0) {
        int factor = 3;
        int decimalDigits;
        int i;

        buff[ptr - 1] =
            (char)((buff[ptr - 1] - '0') + SYM_ZERO_HALF_TRAILING_DOT);
        while (decimals < factor) {
            factor--;
            millis /= 10;
        }
        decimalDigits = digitCount(millis);
        while (decimalDigits < decimals) {
            millis *= 10;
            decimalDigits++;
        }
        for (i = decimals - 1; i >= 0; i--) {
            buff[ptr + i] = (char)('0' + millis % 10);
            millis /= 10;
        }
        ptr += decimals;
    }

    buff[ptr++] = (char)SYM_KMH;
    buff[ptr] = '\0';
    putText(x, y, buff);
}

static void renderWindHorizontal(uint8_t x, uint8_t y, int32_t yawCdeg)
{
    int32_t angleCdeg = 0;
    int32_t direction;
    q16_t speedQ16;

    if (!windEstimatorValid()) {
        return;
    }
    speedQ16 = windEstimatorHorizontalSpeed(&angleCdeg);
    direction = angleCdeg / 100 - yawCdeg / 100 + 22;
    while (direction < 0) {
        direction += 360;
    }
    while (direction >= 360) {
        direction -= 360;
    }
    putChar(x, y, SYM_WIND_HORIZONTAL);
    putChar((uint8_t)(x + 1u), y,
            (uint16_t)(SYM_DECORATION + (direction * 2 / 90)));
    formatWindSpeed((uint8_t)(x + 2u), y,
                    (int32_t)((int64_t)(speedQ16 / Q16_ONE) * 36 / 10));
}

static void renderWindVertical(uint8_t x, uint8_t y)
{
    q16_t vertical;
    bool down;

    if (!windEstimatorValid()) {
        return;
    }
    vertical = (q16_t)(-(int32_t)windEstimatorSpeed(2));
    down = vertical < 0;
    if (down) {
        vertical = (q16_t)(-(int32_t)vertical);
    }
    putChar(x, y, SYM_WIND_VERTICAL);
    putChar((uint8_t)(x + 1u), y,
            down ? SYM_AH_DECORATION_DOWN : SYM_AH_DECORATION_UP);
    formatWindSpeed((uint8_t)(x + 2u), y,
                    (int32_t)((int64_t)(vertical / Q16_ONE) * 36 / 10));
}

/*
 * INAV io/osd_grid.c:197-240 osdGridDrawHeadingGraph(): a nine-glyph window
 * over a repeating N/E/S/W strip.  The strip is indexed in quarter-degree
 * steps; INAV feeds decidegrees, this port stores centidegrees.
 */
static void drawHeadingGraph(uint8_t x, uint8_t y, int32_t yawCdeg)
{
    static const uint8_t graph[] = {
        SYM_HEADING_LINE,
        SYM_HEADING_E,
        SYM_HEADING_LINE,
        SYM_HEADING_DIVIDED_LINE,
        SYM_HEADING_LINE,
        SYM_HEADING_S,
        SYM_HEADING_LINE,
        SYM_HEADING_DIVIDED_LINE,
        SYM_HEADING_LINE,
        SYM_HEADING_W,
        SYM_HEADING_LINE,
        SYM_HEADING_DIVIDED_LINE,
        SYM_HEADING_LINE,
        SYM_HEADING_N,
        SYM_HEADING_LINE,
        SYM_HEADING_DIVIDED_LINE,
        SYM_HEADING_LINE,
        SYM_HEADING_E,
        SYM_HEADING_LINE,
        SYM_HEADING_DIVIDED_LINE,
        SYM_HEADING_LINE,
        SYM_HEADING_S,
        SYM_HEADING_LINE,
        SYM_HEADING_DIVIDED_LINE,
        SYM_HEADING_LINE,
        SYM_HEADING_W,
        SYM_HEADING_LINE,
    };
    int32_t headingCdeg = yawCdeg % 36000;
    int16_t headingDdeg;
    int16_t h;
    int hh;

    if (headingCdeg < 0) {
        headingCdeg += 36000;
    }
    headingDdeg = (int16_t)(headingCdeg / 10);
    h = (int16_t)(headingDdeg / 10.0f);
    if (h >= 180) {
        h -= 360;
    }
    hh = h * 4;
    hh = hh + 720 + 45;
    hh = hh / 90;

    for (uint8_t i = 0; i < OSD_HEADING_GRAPH_WIDTH; ++i) {
        putChar((uint8_t)(x + i), y, graph[hh + 1 + (int)i]);
    }
}

static void drawHeadingGraphInvalid(uint8_t x, uint8_t y)
{
    for (uint8_t i = 0; i < OSD_HEADING_GRAPH_WIDTH; ++i) {
        putChar((uint8_t)(x + i), y,
                (i & 1u) != 0u ? SYM_HEADING_DIVIDED_LINE : SYM_HEADING_LINE);
    }
}

static void renderAttitude(int32_t *rollCdeg, int32_t *pitchCdeg,
                           int32_t *yawCdeg, bool *valid)
{
    *rollCdeg = 0;
    *pitchCdeg = 0;
    *yawCdeg = 0;
    *valid = false;
    if (mspFcSnapshotAttitude != NULL) {
        (void)mspFcSnapshotAttitude(rollCdeg, pitchCdeg, yawCdeg, valid);
    }
}

static bool osdArmed(void)
{
    return rcOutputIsArmed != NULL && rcOutputIsArmed();
}

static bool osdGeozoneActive(void)
{
    return &geozone != NULL && geozoneIsActive != NULL && geozoneIsActive();
}

/*
 * iNav io/osd.c:6042-6096 disarmed geozone message switch.  This tree has a
 * single message field, so the secondary "MOVE STICKS TO ABORT" prompt of the
 * action states is omitted.
 */
static const char *osdGeozoneMessage(void)
{
    static char message[64];
    char distance[12];
    char altitude[12];

    if (!osdGeozoneActive()) {
        return NULL;
    }
    switch (geozone.messageState) {
    case GEOZONE_MESSAGE_STATE_NFZ:
        return OSD_MSG_NFZ;
    case GEOZONE_MESSAGE_STATE_LEAVING_FZ:
        osdFormatDistanceSymbol(distance,
                                (int32_t)geozone.distanceToZoneBorder3d);
        snprintf(message, sizeof(message), OSD_MSG_LEAVING_FZ, distance);
        return message;
    case GEOZONE_MESSAGE_STATE_OUTSIDE_FZ:
        return OSD_MSG_OUTSIDE_FZ;
    case GEOZONE_MESSAGE_STATE_ENTERING_NFZ:
        osdFormatDistanceSymbol(distance,
                                (int32_t)geozone.distanceToZoneBorder3d);
        if (geozone.zoneInfo == INT32_MAX) {
            snprintf(altitude, sizeof(altitude), "INF%c", (char)SYM_ALT_M);
        } else {
            osdFormatAltitudeSymbol(altitude, geozone.zoneInfo);
        }
        snprintf(message, sizeof(message), OSD_MSG_ENTERING_NFZ, distance,
                 altitude);
        return message;
    case GEOZONE_MESSAGE_STATE_AVOIDING_FB:
        return OSD_MSG_AVOIDING_FB;
    case GEOZONE_MESSAGE_STATE_RETURN_TO_ZONE:
        return OSD_MSG_RETURN_TO_ZONE;
    case GEOZONE_MESSAGE_STATE_FLYOUT_NFZ:
        return OSD_MSG_FLYOUT_NFZ;
    case GEOZONE_MESSAGE_STATE_AVOIDING_ALTITUDE_BREACH:
        return OSD_MSG_AVOIDING_ALT_BREACH;
    case GEOZONE_MESSAGE_STATE_POS_HOLD:
        return OSD_MSG_AVOIDING_FB;
    case GEOZONE_MESSAGE_STATE_NONE:
    default:
        return NULL;
    }
}

/*
 * iNav io/osd.c:5843-6050 osdGetSystemMessage() derives one message from
 * current state; this tree has no message queue.  Only the states this
 * firmware actually exposes are mapped, and the strings are iNav's.
 */
static const char *osdSystemMessage(void)
{
    fwAutolandStage_t stage;
    failsafePhase_e phase;

    if (failsafePhase == NULL) {
        phase = FAILSAFE_IDLE;
    } else {
        phase = failsafePhase();
    }

    /* iNav io/osd.c:893-925: failsafe phases take priority. */
    if (phase == FAILSAFE_RETURN_TO_HOME) {
        return "(RTH)";
    }
    if (phase == FAILSAFE_LANDING) {
        return "(EMERGENCY LANDING)";
    }
    if (phase == FAILSAFE_RX_LOSS_MONITORING || phase == FAILSAFE_LANDED) {
        bool receiving = failsafeIsReceivingRxData != NULL &&
                         failsafeIsReceivingRxData();

        if (phase == FAILSAFE_RX_LOSS_MONITORING && receiving &&
            (rcModesGetBoxMask() & (1u << BOXARM)) != 0u) {
            return "TURN ARM SWITCH OFF";
        }
        if (phase == FAILSAFE_RX_LOSS_MONITORING && !receiving) {
            return "!RC RX LINK LOST!";
        }
        return "DISABLED BY FAILSAFE";
    }
    if (failsafeIsActive != NULL && failsafeIsActive()) {
        if (failsafeIsReceivingRxData != NULL &&
            failsafeIsReceivingRxData()) {
            return "!MOVE STICKS TO EXIT FS!";
        }
        return "!RC RX LINK LOST!";
    }

    if (navEmergencyLandingActive != NULL && navEmergencyLandingActive()) {
        return "EMERGENCY LANDING";
    }
    if (navAutolandGetStage != NULL) {
        stage = navAutolandGetStage();
        if (stage == FW_AUTOLAND_STAGE_APPROACH ||
            stage == FW_AUTOLAND_STAGE_GLIDE ||
            stage == FW_AUTOLAND_STAGE_FLARE) {
            return "LANDING";
        }
    }
    if (navGetMode != NULL && navGetMode() == NAV_RTH) {
        return "EN ROUTE TO HOME";
    }
    if (failsafeArmingDisabledByRxLink != NULL &&
        !osdArmed() && failsafeArmingDisabledByRxLink()) {
        return "NO RC LINK";
    }
    if (failsafeArmingDisabledBySystem != NULL &&
        failsafeArmingDisabledBySystem()) {
        return "DISABLED BY FAILSAFE";
    }
    if (!osdArmed() && waypointListValid != NULL && waypointListValid()) {
        return "* MISSION LOADED *";
    }
    /* iNav io/osd.c:871 maps ARMING_DISABLED_GEOZONE to the NFZ string. */
    if (!osdArmed() && geozoneIsBlockingArming != NULL &&
        geozoneIsBlockingArming()) {
        return OSD_MSG_NFZ;
    }
    if (!osdArmed()) {
        const char *geozoneMessage = osdGeozoneMessage();

        if (geozoneMessage != NULL) {
            return geozoneMessage;
        }
    }
    if (STATE(AIRPLANE) && isFwAutoModeActive(BOXAUTOTUNE)) {
        return "(AUTOTUNE)";
    }
    return NULL;
}

/* iNav io/osd.c:1027-1038 osdFormatMessage(): blanks, then centered text. */
static void osdFormatMessage(char *buff, size_t size, const char *message)
{
    size_t length;
    size_t offset;
    size_t copy;

    memset(buff, SYM_BLANK, size);
    if (message != NULL) {
        length = strlen(message);
        offset = length < size ? (size - length) / 2u : 0u;
        copy = length < size - offset ? length : size - offset;
        memcpy(buff + offset, message, copy);
    }
    buff[size] = '\0';
}

static void renderItem(uint8_t item, int32_t rollCdeg, int32_t pitchCdeg,
                       int32_t yawCdeg, bool attValid)
{
    char buf[24];
    uint16_t pos = osdLayouts()->item_pos[s_layout][item];
    uint8_t x;
    uint8_t y;

    if ((pos & OSD_VISIBLE_FLAG) == 0) {
        return;
    }
    x = OSD_X(pos);
    y = OSD_Y(pos);

    switch (item) {
    case OSD_ALTITUDE:
        snprintf(buf, sizeof(buf), "%5ldm", (long)baroAltitudeM());
        putText(x, y, buf);
        break;
    case OSD_MAIN_BATT_VOLTAGE:
        putText(x, y, "  0.0V");
        break;
    case OSD_RSSI_VALUE:
        snprintf(buf, sizeof(buf), "RSSI %3u",
                 (unsigned)rxGetRuntimeState()->linkQuality);
        putText(x, y, buf);
        break;
    case OSD_THROTTLE_POS:
        snprintf(buf, sizeof(buf), "THR %3u%%",
                 (unsigned)((rxGetChannelValue(2) - 1000u) / 10u));
        putText(x, y, buf);
        break;
    case OSD_CURRENT_DRAW:
        putText(x, y, "  0.00A");
        break;
    case OSD_MAH_DRAWN:
        putText(x, y, "    0mAh");
        break;
    case OSD_ONTIME_FLYTIME: {
        uint32_t seconds = platformMillis() / 1000u;

        snprintf(buf, sizeof(buf), "%02lu:%02lu",
                 (unsigned long)(seconds / 60u), (unsigned long)(seconds % 60u));
        putText(x, y, buf);
        break;
    }
    case OSD_FLYMODE:
        putText(x, y, osdFlightModeString());
        break;
    case OSD_ATTITUDE_ROLL:
        snprintf(buf, sizeof(buf), "ROLL %4.1f", (double)rollCdeg / 100.0);
        putText(x, y, buf);
        break;
    case OSD_ATTITUDE_PITCH:
        snprintf(buf, sizeof(buf), "PITCH %4.1f", (double)pitchCdeg / 100.0);
        putText(x, y, buf);
        break;
    case OSD_HEADING: {
        int32_t heading = (yawCdeg / 100) % 360;

        if (heading < 0) {
            heading += 360;
        }
        if (attValid) {
            snprintf(buf, sizeof(buf), "HDG %3ld", (long)heading);
            putText(x, y, buf);
        } else {
            putText(x, y, "HDG ---");
        }
        break;
    }
    case OSD_HEADING_GRAPH:
        if (attValid) {
            drawHeadingGraph(x, y, yawCdeg);
        } else {
            drawHeadingGraphInvalid(x, y);
        }
        break;
    case OSD_AIR_SPEED:
        snprintf(buf, sizeof(buf), "AS %3ldkm/h", (long)airspeedKmh());
        putText(x, y, buf);
        break;
    case OSD_GPS_SATS: {
        gnssFix_t fix;
        uint8_t satellites = 0;
        bool fixValid = false;

        if (gnssGetFix != NULL && gnssGetFix(&fix)) {
            satellites = fix.satellites;
            fixValid = fix.valid;
        }
        buf[0] = (char)SYM_SAT_L;
        buf[1] = (char)SYM_SAT_R;
        if (!fixValid && gnssSolutionHwStatus != NULL &&
            gnssSolutionHwStatus() == 2u) {
            buf[2] = (char)SYM_ALERT;
            buf[3] = '\0';
        } else {
            snprintf(buf + 2, sizeof(buf) - 2u, "%2d", (int)satellites);
        }
        putText(x, y, buf);
        break;
    }
    case OSD_GPS_SPEED: {
        gnssFix_t fix;
        int32_t speedCms = 0;

        if (gnssGetFix != NULL && gnssGetFix(&fix)) {
            speedCms = fix.speedCms;
        }
        osdFormatVelocityStr(buf, speedCms);
        putText(x, y, buf);
        break;
    }
    case OSD_GPS_LAT: {
        gnssFix_t fix;
        int32_t latE7 = 0;

        if (gnssGetFix != NULL && gnssGetFix(&fix)) {
            latE7 = fix.latE7;
        }
        osdFormatCoordinate(buf, (uint8_t)SYM_LAT, latE7);
        putText(x, y, buf);
        break;
    }
    case OSD_GPS_LON: {
        gnssFix_t fix;
        int32_t lonE7 = 0;

        if (gnssGetFix != NULL && gnssGetFix(&fix)) {
            lonE7 = fix.lonE7;
        }
        osdFormatCoordinate(buf, (uint8_t)SYM_LON, lonE7);
        putText(x, y, buf);
        break;
    }
    case OSD_GPS_HDOP: {
        gnssFix_t fix;
        int32_t hdop = 0;
        int32_t centiHDOP;

        if (gnssGetFix != NULL && gnssGetFix(&fix)) {
            hdop = (int32_t)fix.hdop;
        }
        centiHDOP = 100 * hdop / 100;
        buf[0] = (char)SYM_HDP_L;
        buf[1] = (char)SYM_HDP_R;
        osdFormatCentiNumber(&buf[2], centiHDOP, 0u, 1, 0, 2, false);
        putText(x, y, buf);
        break;
    }
    case OSD_CROSSHAIRS:
        putText(x, y, "+");
        break;
    case OSD_ARTIFICIAL_HORIZON:
        if (attValid) {
            drawArtificialHorizon(rollCdeg, pitchCdeg);
        }
        break;
    case OSD_ROLL_PIDS:
        renderPidLine(x, y, "ROL", PID_ROLL);
        break;
    case OSD_PITCH_PIDS:
        renderPidLine(x, y, "PIT", PID_PITCH);
        break;
    case OSD_YAW_PIDS:
        renderPidLine(x, y, "YAW", PID_YAW);
        break;
    case OSD_WIND_SPEED_HORIZONTAL:
        renderWindHorizontal(x, y, yawCdeg);
        break;
    case OSD_WIND_SPEED_VERTICAL:
        renderWindVertical(x, y);
        break;
    case OSD_MESSAGES: {
        char message[OSD_MESSAGE_LENGTH + 1];

        osdFormatMessage(message, OSD_MESSAGE_LENGTH, osdSystemMessage());
        putText(x, y, message);
        break;
    }
    case OSD_COURSE_TO_FENCE:
        if (osdGeozoneActive() && navigationPositionEstimateIsHealthy != NULL &&
            navigationPositionEstimateIsHealthy()) {
            int32_t direction =
                geozone.directionToNearestZone / 100 - yawCdeg / 100;
            int32_t arrow;

            direction += 11;
            while (direction < 0) {
                direction += 360;
            }
            while (direction >= 360) {
                direction -= 360;
            }
            arrow = (direction * 2) / 45;
            putChar(x, y, (uint16_t)(SYM_ARROW_UP + arrow));
        } else {
            putText(x, y, "-");
        }
        break;
    case OSD_H_DIST_TO_FENCE:
        if (osdGeozoneActive() && navigationPositionEstimateIsHealthy != NULL &&
            navigationPositionEstimateIsHealthy()) {
            char distance[12];

            osdFormatDistanceSymbol(distance, geozone.distanceHorToNearestZone);
            snprintf(buf, sizeof(buf), "FD %s", distance);
        } else {
            snprintf(buf, sizeof(buf), "FD ---");
        }
        putText(x, y, buf);
        break;
    case OSD_V_DIST_TO_FENCE:
        if (osdGeozoneActive() && navigationPositionEstimateIsHealthy != NULL &&
            navigationPositionEstimateIsHealthy()) {
            char altitude[12];
            int32_t vertical = geozone.distanceVertToNearestZone;

            osdFormatAltitudeSymbol(altitude, vertical < 0 ? -vertical : vertical);
            snprintf(buf, sizeof(buf), "FD%s", altitude);
            putText(x, y, buf);
            putChar((uint8_t)(x + 8u), y,
                    vertical < 0 ? (uint16_t)(SYM_DECORATION + 4u)
                                 : (uint16_t)SYM_DECORATION);
        } else {
            putText(x, y, "FD ---");
        }
        break;
    default:
        break;
    }
}

void osdInit(void)
{
    osdLayoutsReset();
    memset(&osdConfig, 0, sizeof(osdConfig));
    s_layout = 0;

    gridClear();
}

osdConfig_t *osdConfigGet(void)
{
    return &osdConfig;
}

void osdSetLayout(uint8_t layout)
{
    if (layout < OSD_LAYOUT_COUNT) {
        s_layout = layout;
    }
}

uint8_t osdGetLayout(void)
{
    return s_layout;
}

void osdRender(void)
{
    int32_t rollCdeg;

    if (!feature(FEATURE_OSD)) {
        gridClear();
        return;
    }
    int32_t pitchCdeg;
    int32_t yawCdeg;
    bool attValid;

    renderAttitude(&rollCdeg, &pitchCdeg, &yawCdeg, &attValid);
    gridClear();
    for (uint8_t item = 0; item < OSD_ITEM_COUNT; ++item) {
        renderItem((uint8_t)item, rollCdeg, pitchCdeg, yawCdeg, attValid);
    }
}

uint16_t osdCharAt(uint8_t x, uint8_t y)
{
    if (x >= OSD_COLS || y >= OSD_ROWS) {
        return SYM_BLANK;
    }
    return s_grid[y][x];
}
