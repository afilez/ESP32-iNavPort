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
#include "config/pg.h"
#include "control/level_trim.h"
#include "control/pid.h"
#include "fc/controlrate_profile.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "nav/alt_estimator.h"
#include "nav/nav.h"
#include "nav/position.h"
#include "nav/waypoint.h"
#include "nav/wind_estimator.h"
#include "rc/failsafe.h"
#include "platform.h"
#include "protocol/msp/msp_sensor.h"
#include "rx/rx.h"
#include "sensors/battery.h"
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
extern uint32_t rcOutputArmingDisableFlags(void) __attribute__((weak));
extern uint32_t navArmingBlockerMask(void) __attribute__((weak));
extern bool waypointListValid(void) __attribute__((weak));
extern bool gnssGetFix(gnssFix_t *out) __attribute__((weak));
extern uint8_t gnssSolutionHwStatus(void) __attribute__((weak));
extern bool navigationPositionEstimateIsHealthy(void) __attribute__((weak));
extern q16_t altEstimatorClimbCms(void) __attribute__((weak));
extern bool altEstimatorClimbValid(void) __attribute__((weak));
extern bool attitudeGetPreparedImu(imuSample_t *out) __attribute__((weak));

#define OSD_ACCEL_LSB_PER_G 2048

typedef struct {
    uint32_t flightMs;
    uint32_t tripCm;
    int32_t maxGroundCms;
    int32_t max3dCms;
    int64_t energyUj;
    int32_t lastNorthCm;
    int32_t lastEastCm;
    bool haveLast;
} osdStats_t;

static osdStats_t s_osdStats;

static int32_t osdClimbCms(void)
{
    if (altEstimatorClimbCms != NULL && altEstimatorClimbValid != NULL &&
        altEstimatorClimbValid()) {
        return (int32_t)(altEstimatorClimbCms() >> 16);
    }
    return 0;
}

static int32_t osdGroundSpeedCms(void)
{
    gnssFix_t fix;

    if (gnssGetFix != NULL && gnssGetFix(&fix)) {
        return fix.speedCms;
    }
    return 0;
}

static int32_t osdHomeBearingCdeg(void)
{
    const position_t *pos = positionGet();

    if (pos == NULL || !pos->valid) {
        return -1;
    }
    return (int32_t)(atan2f((float)(-pos->eastCm), (float)(-pos->northCm)) *
                     5729.57795f);
}

static int32_t osdDistanceToHomeCm(void)
{
    uint32_t distanceSqCm2 = 0;

    if (navGetDistanceToHomeSq(&distanceSqCm2)) {
        return (int32_t)sqrtf((float)distanceSqCm2);
    }
    return 0;
}

static int32_t osdWrap180Cdeg(int32_t cdeg)
{
    while (cdeg > 18000) {
        cdeg -= 36000;
    }
    while (cdeg < -18000) {
        cdeg += 36000;
    }
    return cdeg;
}

void osdStatsReset(void)
{
    memset(&s_osdStats, 0, sizeof(s_osdStats));
}

void osdStatsUpdate(uint32_t dtUs)
{
    const position_t *pos = positionGet();
    bool armed = rcOutputIsArmed != NULL && rcOutputIsArmed();
    int32_t groundCms = osdGroundSpeedCms();
    int32_t climbCms = osdClimbCms();
    int64_t p3 = (int64_t)groundCms * groundCms +
                 (int64_t)climbCms * climbCms;
    int32_t speed3d = groundCms;

    if (p3 > (int64_t)groundCms * groundCms) {
        speed3d = (int32_t)(sqrtf((float)p3) + 0.5f);
    }
    if (armed) {
        s_osdStats.flightMs += dtUs / 1000u;
        if (groundCms > s_osdStats.maxGroundCms) {
            s_osdStats.maxGroundCms = groundCms;
        }
        if (speed3d > s_osdStats.max3dCms) {
            s_osdStats.max3dCms = speed3d;
        }
    }
    if (pos != NULL && pos->valid) {
        if (s_osdStats.haveLast) {
            int64_t dn = (int64_t)pos->northCm - s_osdStats.lastNorthCm;
            int64_t de = (int64_t)pos->eastCm - s_osdStats.lastEastCm;

            if (armed) {
                s_osdStats.tripCm += (uint32_t)(sqrtf((float)(dn * dn + de * de)) + 0.5f);
            }
        }
        s_osdStats.lastNorthCm = pos->northCm;
        s_osdStats.lastEastCm = pos->eastCm;
        s_osdStats.haveLast = true;
    } else {
        s_osdStats.haveLast = false;
    }
    s_osdStats.energyUj +=
        (int64_t)getBatteryVoltage() * getAmperage() * (int64_t)dtUs / 10000;
}

static int32_t osdEnergyCentiWh(void)
{
    return (int32_t)(s_osdStats.energyUj / 36000);
}

static int32_t osdGforceCenti(void)
{
    imuSample_t imu;

    if (attitudeGetPreparedImu != NULL && attitudeGetPreparedImu(&imu)) {
        int64_t sum = (int64_t)imu.ax * imu.ax + (int64_t)imu.ay * imu.ay +
                      (int64_t)imu.az * imu.az;

        return (int32_t)(sqrtf((float)sum) * 100.0f / OSD_ACCEL_LSB_PER_G + 0.5f);
    }
    return 0;
}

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
    float roll = (float)rollCdeg * 0.017453292f / 100.0f;
    const float pitch = (float)pitchCdeg * 0.017453292f / 100.0f;

    if (osdConfig.ahi_reverse_roll) {
        roll = -roll;
    }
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
    char field[4];

    if (controlGetPidBank == NULL || !controlGetPidBank(&bank)) {
        return;
    }
    putText(x, y, label);
    snprintf(field, sizeof(field), "%3u",
             (unsigned)pidGainToWire(bank.pid[pidIndex].P));
    putText((uint8_t)(x + 4u), y, field);
    snprintf(field, sizeof(field), "%3u",
             (unsigned)pidGainToWire(bank.pid[pidIndex].I));
    putText((uint8_t)(x + 8u), y, field);
    snprintf(field, sizeof(field), "%3u",
             (unsigned)pidGainToWire(bank.pid[pidIndex].D));
    putText((uint8_t)(x + 12u), y, field);
    snprintf(field, sizeof(field), "%3u",
             (unsigned)pidGainToWire(bank.pid[pidIndex].FF));
    putText((uint8_t)(x + 16u), y, field);
}

extern const altEstimate_t *altEstimatorGet(void) __attribute__((weak));

static int32_t baroAltitudeCm(void)
{
    const altEstimate_t *estimate =
        altEstimatorGet != NULL ? altEstimatorGet() : NULL;

    if (estimate == NULL || !estimate->valid) {
        return 0;
    }
    return estimate->altitudeCm;
}

static int32_t airspeedCms(void)
{
    float pressure = mspSensorGetDiffPressure();

    if (pressure <= 0.0f) {
        return 0;
    }
    return (int32_t)(sqrtf(2.0f * pressure / 1.225f) * 100.0f + 0.5f);
}

static int32_t osdVelocityToUnit(int32_t velCms)
{
    switch (osdConfig.units) {
    case OSD_UNIT_IMPERIAL:
    case OSD_UNIT_METRIC_MPH:
    case OSD_UNIT_UK:
        return (int32_t)(((int64_t)velCms * 2237) / 100000);
    case OSD_UNIT_GA:
        return (int32_t)(((int64_t)velCms * 1944) / 100000);
    case OSD_UNIT_METRIC:
    default:
        return (int32_t)(((int64_t)velCms * 36) / 1000);
    }
}

static char osdVelocitySymbol(void)
{
    switch (osdConfig.units) {
    case OSD_UNIT_IMPERIAL:
    case OSD_UNIT_METRIC_MPH:
    case OSD_UNIT_UK:
        return (char)SYM_MPH;
    case OSD_UNIT_GA:
        return (char)SYM_KT;
    case OSD_UNIT_METRIC:
    default:
        return (char)SYM_KMH;
    }
}

static void osdFormatAltitudeSymbol(char *buff, int32_t altCm)
{
    int length;

    if (osdConfig.units == OSD_UNIT_IMPERIAL ||
        osdConfig.units == OSD_UNIT_UK ||
        osdConfig.units == OSD_UNIT_GA) {
        int32_t feet = (int32_t)(((int64_t)altCm * 100) / 3048);
        int32_t magnitude = feet < 0 ? -feet : feet;

        if (feet >= 1000 || feet <= -1000) {
            length = snprintf(buff, 12, "%ld.%01ld", (long)(feet / 1000),
                              (long)((magnitude % 1000) / 100));
            buff[length] = (char)SYM_ALT_KFT;
        } else {
            length = snprintf(buff, 12, "%ld", (long)feet);
            buff[length] = (char)SYM_ALT_FT;
        }
    } else {
        int32_t meters = altCm / 100;
        int32_t magnitude = meters < 0 ? -meters : meters;

        if (meters >= 1000 || meters <= -1000) {
            length = snprintf(buff, 12, "%ld.%01ld", (long)(meters / 1000),
                              (long)((magnitude % 1000) / 100));
            buff[length] = (char)SYM_ALT_KM;
        } else {
            length = snprintf(buff, 12, "%ld", (long)meters);
            buff[length] = (char)SYM_ALT_M;
        }
    }
    buff[length + 1] = '\0';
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
 * iNav io/osd.c:394-423 osdFormatVelocityStr(): a three-character
 * right-aligned field followed by the unit glyph for osdConfig.units.
 */
static void osdFormatVelocityStr(char *buff, int32_t velCms)
{
    int32_t value = osdVelocityToUnit(velCms);
    int32_t magnitude;

    if (value < -99) {
        value = -99;
    } else if (value > 999) {
        value = 999;
    }
    magnitude = value < 0 ? -value : value;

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
    if (value < 0) {
        if (magnitude >= 10) {
            buff[0] = '-';
        } else {
            buff[1] = '-';
        }
    }
    buff[3] = osdVelocitySymbol();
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

static void osdFormatPlusCode(char *buff, int32_t latE7, int32_t lonE7)
{
    static const char alphabet[] = "23456789CFGHJMPQRVWX";
    double lat = latE7 / 1e7 + 90.0;
    double lon = lonE7 / 1e7 + 180.0;
    double latRes = 20.0;
    double lonRes = 20.0;
    int i = 0;

    if (lat >= 180.0) {
        lat = 179.9999999;
    }
    if (lon >= 360.0) {
        lon = 359.9999999;
    }
    for (int pair = 0; pair < 5; ++pair) {
        int latDigit = (int)(lat / latRes);
        int lonDigit = (int)(lon / lonRes);

        if (latDigit < 0) {
            latDigit = 0;
        } else if (latDigit > 19) {
            latDigit = 19;
        }
        if (lonDigit < 0) {
            lonDigit = 0;
        } else if (lonDigit > 19) {
            lonDigit = 19;
        }
        buff[i++] = alphabet[latDigit];
        buff[i++] = alphabet[lonDigit];
        lat -= latDigit * latRes;
        lon -= lonDigit * lonRes;
        latRes /= 20.0;
        lonRes /= 20.0;
        if (i == 8) {
            buff[i++] = '+';
        }
    }
    buff[i] = '\0';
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
 * iNav osdFormatCentiNumber(buff, centi, 0, 2, 0, 3, false) followed by
 * SYM_KMH: three characters, the last integer digit carries the trailing-dot
 * glyph, then the available decimals.
 */
static void formatWindSpeed(uint8_t x, uint8_t y, int32_t valueCms)
{
    int32_t centiValue;
    char suffix;
    char buff[6];
    int32_t integerPart;
    int32_t millis;

    switch (osdConfig.units) {
    case OSD_UNIT_IMPERIAL:
    case OSD_UNIT_METRIC_MPH:
    case OSD_UNIT_UK:
        centiValue = (int32_t)(((int64_t)valueCms * 2237) / 1000);
        suffix = (char)SYM_MPH;
        break;
    case OSD_UNIT_GA:
        centiValue = (int32_t)(((int64_t)valueCms * 1944) / 1000);
        suffix = (char)SYM_KT;
        break;
    case OSD_UNIT_METRIC:
    default:
        centiValue = (int32_t)(((int64_t)valueCms * 36) / 10);
        suffix = (char)SYM_KMH;
        break;
    }
    integerPart = centiValue / 100;
    millis = (centiValue % 100) * 10;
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

        /* Guard for the compiler's range analysis (and degenerate input),
         * not a normal branch: the integer digits always leave ptr >= 1. */
        if (ptr > 0) {
            buff[ptr - 1] =
                (char)((buff[ptr - 1] - '0') + SYM_ZERO_HALF_TRAILING_DOT);
        }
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

    buff[ptr++] = suffix;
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
    formatWindSpeed((uint8_t)(x + 2u), y, (int32_t)(speedQ16 / Q16_ONE));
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
    formatWindSpeed((uint8_t)(x + 2u), y, (int32_t)(vertical / Q16_ONE));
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

/*
 * iNav io/osd.c:773-897 osdArmingDisabledReasonMessage(): one reason from the
 * highest-priority set flag, gated on the disarmed state.  This tree produces
 * the BOXFAILSAFE / RC_LINK / THROTTLE / NAVIGATION_UNSAFE / FAILSAFE_SYSTEM
 * subset; the NAVIGATION_UNSAFE case expands into the blocker mask exactly as
 * io/osd.c:800-816 does.  Strings: io/osd.h:59-136.
 */
static const char *osdArmingDisabledMessage(uint32_t flags)
{
    if ((flags & ARMING_DISABLED_NOT_LEVEL) != 0u) {
        return OSD_MSG_AIRCRAFT_UNLEVEL;
    }
    if ((flags & ARMING_DISABLED_SENSORS_CALIBRATING) != 0u) {
        return OSD_MSG_SENSORS_CAL;
    }
    if ((flags & ARMING_DISABLED_SYSTEM_OVERLOADED) != 0u) {
        return OSD_MSG_SYS_OVERLOADED;
    }
    if ((flags & ARMING_DISABLED_COMPASS_NOT_CALIBRATED) != 0u) {
        return OSD_MSG_MAG_NOT_CAL;
    }
    if ((flags & ARMING_DISABLED_ACCELEROMETER_NOT_CALIBRATED) != 0u) {
        return OSD_MSG_ACC_NOT_CAL;
    }
    if ((flags & ARMING_DISABLED_ARM_SWITCH) != 0u) {
        return OSD_MSG_DISARM_1ST;
    }
    if ((flags & ARMING_DISABLED_HARDWARE_FAILURE) != 0u) {
        return OSD_MSG_HW_FAIL;
    }
    if ((flags & ARMING_DISABLED_BOXFAILSAFE) != 0u) {
        return OSD_MSG_FS_EN;
    }
    if ((flags & ARMING_DISABLED_RC_LINK) != 0u) {
        return OSD_MSG_NO_RC_LINK;
    }
    if ((flags & ARMING_DISABLED_THROTTLE) != 0u) {
        return OSD_MSG_THROTTLE_NOT_LOW;
    }
    if ((flags & ARMING_DISABLED_NAVIGATION_UNSAFE) != 0u) {
        uint32_t navMask = navArmingBlockerMask != NULL
                               ? navArmingBlockerMask()
                               : 0u;

        if ((navMask & NAV_ARMING_BLOCKER_MISSING_GPS_FIX) != 0u) {
            return OSD_MSG_WAITING_GPS_FIX;
        }
        if ((navMask & NAV_ARMING_BLOCKER_NAV_IS_ALREADY_ACTIVE) != 0u) {
            return OSD_MSG_DISABLE_NAV_FIRST;
        }
        if ((navMask & NAV_ARMING_BLOCKER_FIRST_WAYPOINT_TOO_FAR) != 0u) {
            return OSD_MSG_FIRST_WP_TOO_FAR;
        }
    }
    if ((flags & ARMING_DISABLED_FAILSAFE_SYSTEM) != 0u) {
        return OSD_MSG_DISABLED_BY_FS;
    }
    if ((flags & ARMING_DISABLED_ROLLPITCH_NOT_CENTERED) != 0u) {
        return OSD_MSG_ROLLPITCH_OFFCENTER;
    }
    if ((flags & ARMING_DISABLED_SERVO_AUTOTRIM) != 0u) {
        return OSD_MSG_AUTOTRIM_ACTIVE;
    }
    if ((flags & ARMING_DISABLED_CLI) != 0u) {
        return OSD_MSG_CLI_ACTIVE;
    }
    if ((flags & ARMING_DISABLED_PWM_OUTPUT_ERROR) != 0u) {
        return OSD_MSG_PWM_INIT_ERROR;
    }
    if ((flags & ARMING_DISABLED_NO_PREARM) != 0u) {
        return OSD_MSG_NO_PREARM;
    }
    if ((flags & ARMING_DISABLED_LANDING_DETECTED) != 0u) {
        return OSD_MSG_LANDING;
    }
    return NULL;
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
    if (!osdArmed()) {
        uint32_t flags = rcOutputArmingDisableFlags != NULL
                             ? (rcOutputArmingDisableFlags() &
                                (uint32_t)ARMING_DISABLED_ALL_FLAGS)
                             : 0u;
        const char *arming = osdArmingDisabledMessage(flags);

        /* iNav io/osd.c:6162-6181: the arming reasons come before the
         * disarmed mission message. */
        if (arming != NULL) {
            return arming;
        }
    }
    if (!osdArmed() && waypointListValid != NULL && waypointListValid()) {
        return "* MISSION LOADED *";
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

/* iNav io/osd.c:1586 osdDisplayAdjustableDecimalValue(): label then a
 * centi-number at label+2. */
static void putLabeledCenti(uint8_t x, uint8_t y, const char *label,
                            int32_t centivalue, int maxDecimals, int length)
{
    char value[8];

    osdFormatCentiNumber(value, centivalue, 0u, maxDecimals, 0, length, false);
    putText(x, y, label);
    putText((uint8_t)(x + strlen(label) + 1u), y, value);
}

/* iNav io/osd.c:1550 osdDisplayNavPIDValues(): P/I/D at +4/+8/+12. */
static void renderNavPidLine(uint8_t x, uint8_t y, const char *label,
                             uint8_t pidIndex)
{
    pidBank_t bank;
    char field[4];

    if (controlGetPidBank == NULL || !controlGetPidBank(&bank)) {
        return;
    }
    putText(x, y, label);
    snprintf(field, sizeof(field), "%3u",
             (unsigned)pidGainToWire(bank.pid[pidIndex].P));
    putText((uint8_t)(x + 4u), y, field);
    snprintf(field, sizeof(field), "%3u",
             (unsigned)pidGainToWire(bank.pid[pidIndex].I));
    putText((uint8_t)(x + 8u), y, field);
    snprintf(field, sizeof(field), "%3u",
             (unsigned)pidGainToWire(bank.pid[pidIndex].D));
    putText((uint8_t)(x + 12u), y, field);
}

/* iNav io/osd.c:262 osdFormatDistanceSymbol() with the unit system. */
static void osdFormatDistanceSymbol(char *buff, int32_t distCm)
{
    int length;
    int32_t magnitude;

    if (osdConfig.units == OSD_UNIT_IMPERIAL || osdConfig.units == OSD_UNIT_UK) {
        int32_t feet = (int32_t)(((int64_t)distCm * 100) / 3048);

        magnitude = feet < 0 ? -feet : feet;
        if (feet >= 5280 || feet <= -5280) {
            length = snprintf(buff, 12, "%ld.%01ld", (long)(feet / 5280),
                              (long)((magnitude % 5280) * 10 / 5280));
            buff[length] = (char)SYM_DIST_MI;
        } else {
            length = snprintf(buff, 12, "%ld", (long)feet);
            buff[length] = (char)SYM_DIST_FT;
        }
    } else {
        int32_t meters = distCm / 100;

        magnitude = meters < 0 ? -meters : meters;
        if (meters >= 1000 || meters <= -1000) {
            length = snprintf(buff, 12, "%ld.%01ld", (long)(meters / 1000),
                              (long)((magnitude % 1000) / 100));
            buff[length] = (char)SYM_DIST_KM;
        } else {
            length = snprintf(buff, 12, "%ld", (long)meters);
            buff[length] = (char)SYM_DIST_M;
        }
    }
    buff[length + 1] = '\0';
}

/* iNav io/osd.c osdDisplayTemperature(): symbol at x, integer C at x+1. */
static void renderTemperature(uint8_t x, uint8_t y, uint16_t symbol,
                              bool valid, int16_t tempCentiC)
{
    char value[6];

    putChar(x, y, symbol);
    if (valid) {
        int temperature = tempCentiC / 100;

        if (osdConfig.units == OSD_UNIT_IMPERIAL) {
            temperature = temperature * 9 / 5 + 32;
        }
        snprintf(value, sizeof(value), "%3d", temperature);
    } else {
        strcpy(value, "---");
    }
    value[3] = (char)SYM_TEMP_C;
    value[4] = '\0';
    putText((uint8_t)(x + 1u), y, value);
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
        osdFormatAltitudeSymbol(buf, baroAltitudeCm());
        putText(x, y, buf);
        break;
    case OSD_MAIN_BATT_VOLTAGE: {
        uint8_t decimals = osdConfig.main_voltage_decimals;
        uint8_t digits;

        if (decimals < 1u || decimals > 2u) {
            decimals = 1u;
        }
        digits = (uint8_t)(2u + decimals);
        osdFormatCentiNumber(buf, (int32_t)getBatteryVoltage(), 0u, decimals,
                             0, digits, false);
        buf[digits] = (char)SYM_VOLT;
        buf[digits + 1u] = '\0';
        putText(x, y, buf);
        break;
    }
    case OSD_RSSI_VALUE: {
        uint16_t rssi = rxGetRuntimeState()->linkQuality;

        if (rssi > 99u) {
            rssi = 99u;
        }
        buf[0] = (char)SYM_RSSI;
        snprintf(buf + 1, sizeof(buf) - 1, "%2u", (unsigned)rssi);
        putText(x, y, buf);
        break;
    }
    case OSD_THROTTLE_POS: {
        int throttle = ((int)rxGetChannelValue(RC_CHANNEL_THROTTLE) - 1000) / 10;

        if (throttle < 0) {
            throttle = 0;
        } else if (throttle > 100) {
            throttle = 100;
        }
        buf[0] = (char)SYM_THR;
        if (!osdArmed()) {
            strcpy(buf + 1, "DARM");
        } else if (throttle <= 0) {
            strcpy(buf + 1, "STOP");
        } else {
            buf[1] = (char)SYM_BLANK;
            snprintf(buf + 2, sizeof(buf) - 2, "%3d", throttle);
        }
        putText(x, y, buf);
        break;
    }
    case OSD_CURRENT_DRAW:
        osdFormatCentiNumber(buf, (int32_t)getAmperage(), 0u, 2, 0, 3, false);
        buf[3] = (char)SYM_AMP;
        buf[4] = '\0';
        putText(x, y, buf);
        break;
    case OSD_MAH_DRAWN: {
        int length = snprintf(buf, sizeof(buf), "%ld", (long)getMAhDrawn());

        if (length >= 0 && length < (int)sizeof(buf) - 1) {
            buf[length] = (char)SYM_MAH;
            buf[length + 1] = '\0';
        }
        putText(x, y, buf);
        break;
    }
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
        buf[0] = (char)SYM_ROLL_LEVEL;
        if (rollCdeg >= 10 || rollCdeg <= -10) {
            buf[0] = (char)((uint8_t)SYM_ROLL_LEVEL + (rollCdeg < 0 ? -1 : 1));
        }
        osdFormatCentiNumber(buf + 1, rollCdeg < 0 ? -rollCdeg : rollCdeg,
                             0u, 1, 0, 3, false);
        putText(x, y, buf);
        break;
    case OSD_ATTITUDE_PITCH:
        if (pitchCdeg >= 10) {
            buf[0] = (char)SYM_PITCH_DOWN;
        } else if (pitchCdeg <= -10) {
            buf[0] = (char)SYM_PITCH_UP;
        } else {
            buf[0] = 'P';
        }
        osdFormatCentiNumber(buf + 1, pitchCdeg < 0 ? -pitchCdeg : pitchCdeg,
                             0u, 1, 0, 3, false);
        putText(x, y, buf);
        break;
    case OSD_HEADING: {
        buf[0] = (char)SYM_HEADING;
        if (attValid) {
            int32_t heading = (yawCdeg / 100) % 360;

            if (heading < 0) {
                heading += 360;
            }
            snprintf(buf + 1, sizeof(buf) - 1u, "%3d", (int)heading);
        } else {
            buf[1] = '-';
            buf[2] = '-';
            buf[3] = '-';
        }
        buf[4] = (char)SYM_DEGREES;
        buf[5] = '\0';
        putText(x, y, buf);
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
        buf[0] = (char)SYM_AIR;
        if (mspSensorIsValid()) {
            osdFormatVelocityStr(buf + 1, airspeedCms());
        } else {
            strcpy(buf + 1, "  X!");
        }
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
        putText(x, y, "-");
        break;
    case OSD_H_DIST_TO_FENCE:
        snprintf(buf, sizeof(buf), "FD ---");
        putText(x, y, buf);
        break;
    case OSD_V_DIST_TO_FENCE:
        putText(x, y, "FD ---");
        break;
    case OSD_ONTIME: {
        uint32_t seconds = platformMillis() / 1000u;
        uint32_t value = seconds;
        char sym = (char)SYM_ON_M;

        if (seconds > 99u * 60u + 59u) {
            sym = (char)SYM_ON_H;
            value = seconds / 60u;
        }
        snprintf(buf, sizeof(buf), "%c%02lu:%02lu", sym,
                 (unsigned long)(value / 60u), (unsigned long)(value % 60u));
        putText(x, y, buf);
        break;
    }
    case OSD_POWER: {
        int32_t watts = (int32_t)((int32_t)getBatteryVoltage() *
                                  (int32_t)getAmperage() / 10000);
        int length;

        if (watts >= 1000 || watts <= -1000) {
            length = snprintf(buf, sizeof(buf), "%ld.%01ld", (long)(watts / 1000),
                              (long)(((watts < 0 ? -watts : watts) % 1000) / 100));
            buf[length] = (char)SYM_KILOWATT;
        } else {
            length = snprintf(buf, sizeof(buf), "%ld", (long)watts);
            buf[length] = (char)SYM_WATT;
        }
        buf[length + 1] = '\0';
        putText(x, y, buf);
        break;
    }
    case OSD_MAIN_BATT_CELL_VOLTAGE:
        osdFormatCentiNumber(buf, (int32_t)getBatteryAverageCellVoltage(),
                             0u, 2, 0, 3, false);
        buf[3] = (char)SYM_VOLT;
        buf[4] = '\0';
        putText(x, y, buf);
        break;
    case OSD_BATTERY_REMAINING_CAPACITY:
        snprintf(buf, sizeof(buf), "%5lu",
                 (unsigned long)getBatteryRemainingCapacity());
        buf[5] = (char)SYM_MAH;
        buf[6] = '\0';
        putText(x, y, buf);
        break;
    case OSD_BATTERY_REMAINING_PERCENT: {
        const batteryProfile_t *profile = currentBatteryProfile();
        int percent = 0;

        if (profile != NULL && profile->capacity.value != 0u) {
            percent = (int)(getBatteryRemainingCapacity() * 100u /
                            profile->capacity.value);
        }
        snprintf(buf, sizeof(buf), "%3d%%", percent);
        putText(x, y, buf);
        break;
    }
    case OSD_ACTIVE_PROFILE:
        snprintf(buf, sizeof(buf), "%c%u", (char)SYM_PROFILE,
                 (unsigned)(systemConfig.current_profile_index + 1u));
        putText(x, y, buf);
        break;
    case OSD_RC_EXPO:
        putLabeledCenti(x, y, "EXP",
                        (int32_t)controlRateProfileActive()->stabilized.rcExpo8 * 100, 0, 3);
        break;
    case OSD_RC_YAW_EXPO:
        putLabeledCenti(x, y, "YEX",
                        (int32_t)controlRateProfileActive()->stabilized.rcYawExpo8 * 100, 0, 3);
        break;
    case OSD_THROTTLE_EXPO:
        putLabeledCenti(x, y, "TEX",
                        (int32_t)controlRateProfileActive()->throttle.rcExpo8 * 100, 0, 3);
        break;
    case OSD_PITCH_RATE:
        putLabeledCenti(x, y, "SPR",
                        (int32_t)controlRateProfileActive()->stabilized.rates[1] * 100, 0, 3);
        break;
    case OSD_ROLL_RATE:
        putLabeledCenti(x, y, "SRR",
                        (int32_t)controlRateProfileActive()->stabilized.rates[0] * 100, 0, 3);
        break;
    case OSD_YAW_RATE:
        putLabeledCenti(x, y, "SYR",
                        (int32_t)controlRateProfileActive()->stabilized.rates[2] * 100, 0, 3);
        break;
    case OSD_MANUAL_RC_EXPO:
        putLabeledCenti(x, y, "MEX",
                        (int32_t)controlRateProfileActive()->manual.rcExpo8 * 100, 0, 3);
        break;
    case OSD_MANUAL_RC_YAW_EXPO:
        putLabeledCenti(x, y, "MYX",
                        (int32_t)controlRateProfileActive()->manual.rcYawExpo8 * 100, 0, 3);
        break;
    case OSD_MANUAL_PITCH_RATE:
        putLabeledCenti(x, y, "MPR",
                        (int32_t)controlRateProfileActive()->manual.rates[1] * 100, 0, 3);
        break;
    case OSD_MANUAL_ROLL_RATE:
        putLabeledCenti(x, y, "MRR",
                        (int32_t)controlRateProfileActive()->manual.rates[0] * 100, 0, 3);
        break;
    case OSD_MANUAL_YAW_RATE:
        putLabeledCenti(x, y, "MYR",
                        (int32_t)controlRateProfileActive()->manual.rates[2] * 100, 0, 3);
        break;
    case OSD_LEVEL_PIDS:
        renderNavPidLine(x, y, "LEV", PID_LEVEL);
        break;
    case OSD_POS_XY_PIDS:
        renderNavPidLine(x, y, "PXY", PID_POS_XY);
        break;
    case OSD_POS_Z_PIDS:
        renderNavPidLine(x, y, "PZ", PID_POS_Z);
        break;
    case OSD_VEL_XY_PIDS:
        renderNavPidLine(x, y, "VXY", PID_VEL_XY);
        break;
    case OSD_VEL_Z_PIDS:
        renderNavPidLine(x, y, "VZ", PID_VEL_Z);
        break;
    case OSD_HEADING_P: {
        pidBank_t bank;

        if (controlGetPidBank != NULL && controlGetPidBank(&bank)) {
            putLabeledCenti(x, y, "HP",
                            (int32_t)pidGainToWire(bank.pid[PID_HEADING].P) * 100, 0, 3);
        }
        break;
    }
    case OSD_FW_LEVEL_TRIM:
        putLabeledCenti(x, y, "LEVEL", levelTrimGetDecidegrees() * 10, 1, 3);
        break;
    case OSD_HOME_DIST: {
        uint32_t distanceSqCm2 = 0;
        int32_t distanceCm = 0;

        if (navGetDistanceToHomeSq(&distanceSqCm2)) {
            distanceCm = (int32_t)sqrtf((float)distanceSqCm2);
        }
        buf[0] = (char)SYM_HOME;
        osdFormatDistanceSymbol(buf + 1, distanceCm);
        putText(x, y, buf);
        break;
    }
    case OSD_RTC_TIME: {
        gnssFix_t fix;

        buf[0] = (char)SYM_CLOCK;
        if (gnssGetFix != NULL && gnssGetFix(&fix) && fix.validTime) {
            snprintf(buf + 1, sizeof(buf) - 1, "%02u:%02u:%02u",
                     (unsigned)fix.hour, (unsigned)fix.minute,
                     (unsigned)fix.second);
        } else {
            strcpy(buf + 1, "--:--:--");
        }
        putText(x, y, buf);
        break;
    }
    case OSD_GROUND_COURSE: {
        const position_t *pos = positionGet();

        buf[0] = (char)SYM_GROUND_COURSE;
        if (pos != NULL && pos->valid) {
            int32_t course = pos->headingCdeg / 100;

            if (course < 0) {
                course += 360;
            }
            snprintf(buf + 1, sizeof(buf) - 1u, "%3d", (int)course);
        } else {
            buf[1] = '-';
            buf[2] = '-';
            buf[3] = '-';
        }
        buf[4] = (char)SYM_DEGREES;
        buf[5] = '\0';
        putText(x, y, buf);
        break;
    }
    case OSD_AZIMUTH: {
        const position_t *pos = positionGet();

        buf[0] = (char)SYM_AZIMUTH;
        if (pos != NULL && pos->valid) {
            float bearing = atan2f((float)(-pos->eastCm), (float)(-pos->northCm));
            int32_t deg = (int32_t)(bearing * 57.29578f + 0.5f) % 360;

            if (deg < 0) {
                deg += 360;
            }
            deg = (deg >= 180) ? deg - 180 : deg + 180;
            snprintf(buf + 1, sizeof(buf) - 1u, "%3d", (int)deg);
        } else {
            buf[1] = '-';
            buf[2] = '-';
            buf[3] = '-';
        }
        buf[4] = (char)SYM_DEGREES;
        buf[5] = '\0';
        putText(x, y, buf);
        break;
    }
    case OSD_IMU_TEMPERATURE: {
        imuSample_t imu;
        bool valid = sensorBusGetImu(&imu);

        renderTemperature(x, y, SYM_IMU_TEMP, valid,
                          valid ? imu.tempCentiC : 0);
        break;
    }
    case OSD_BARO_TEMPERATURE: {
        baroSample_t baro;
        bool valid = sensorBusGetBaro(&baro);

        renderTemperature(x, y, SYM_BARO_TEMP, valid,
                          valid ? baro.temperatureCentiC : 0);
        break;
    }
    case OSD_ALTITUDE_MSL: {
        gnssFix_t fix;
        int32_t altCm = 0;

        if (gnssGetFix != NULL && gnssGetFix(&fix) && fix.valid) {
            altCm = fix.altMm / 10;
        }
        osdFormatAltitudeSymbol(buf, altCm);
        putText(x, y, buf);
        break;
    }
    case OSD_VARIO: {
        int32_t climb = osdClimbCms();
        uint16_t sym = SYM_BLANK;

        if (climb > 150) {
            sym = SYM_VARIO_UP_2A;
        } else if (climb > 50) {
            sym = SYM_VARIO_UP_1A;
        } else if (climb < -150) {
            sym = SYM_VARIO_DOWN_2A;
        } else if (climb < -50) {
            sym = SYM_VARIO_DOWN_1A;
        }
        putChar(x, y, sym);
        break;
    }
    case OSD_VARIO_NUM: {
        int32_t climb = osdClimbCms();
        int32_t magnitude = climb < 0 ? -climb : climb;

        snprintf(buf, sizeof(buf), "%s%ld.%01ld", climb < 0 ? "-" : " ",
                 (long)(magnitude / 100), (long)((magnitude % 100) / 10));
        buf[strlen(buf)] = (char)SYM_MS;
        buf[strlen(buf) + 1] = '\0';
        putText(x, y, buf);
        break;
    }
    case OSD_3D_SPEED:
    case OSD_3D_MAX_SPEED: {
        int32_t speed;
        int32_t climb = osdClimbCms();
        int32_t ground = osdGroundSpeedCms();

        if (item == OSD_3D_MAX_SPEED) {
            speed = s_osdStats.max3dCms;
        } else {
            speed = (int32_t)(sqrtf((float)ground * ground +
                                    (float)climb * climb) + 0.5f);
        }
        osdFormatVelocityStr(buf, speed);
        putText(x, y, buf);
        break;
    }
    case OSD_GPS_MAX_SPEED:
        osdFormatVelocityStr(buf, s_osdStats.maxGroundCms);
        putText(x, y, buf);
        break;
    case OSD_AIR_MAX_SPEED:
        buf[0] = (char)SYM_MAX;
        buf[1] = (char)SYM_AIR;
        if (mspSensorIsValid()) {
            osdFormatVelocityStr(buf + 2, airspeedCms());
        } else {
            strcpy(buf + 2, "---");
        }
        putText(x, y, buf);
        break;
    case OSD_GFORCE:
        buf[0] = (char)SYM_GFORCE;
        osdFormatCentiNumber(buf + 1, osdGforceCenti(), 0u, 2, 0, 3, false);
        putText(x, y, buf);
        break;
    case OSD_GFORCE_X:
    case OSD_GFORCE_Y:
    case OSD_GFORCE_Z: {
        imuSample_t imu;
        int32_t centi = 0;

        if (attitudeGetPreparedImu != NULL && attitudeGetPreparedImu(&imu)) {
            int16_t axis = imu.az;

            if (item == OSD_GFORCE_X) {
                axis = imu.ax;
            } else if (item == OSD_GFORCE_Y) {
                axis = imu.ay;
            }
            centi = (int32_t)axis * 100 / OSD_ACCEL_LSB_PER_G;
        }
        buf[0] = (char)SYM_GFORCE;
        if (centi < 0) {
            buf[1] = '-';
            osdFormatCentiNumber(buf + 2, -centi, 0u, 1, 0, 3, false);
        } else {
            buf[1] = ' ';
            osdFormatCentiNumber(buf + 2, centi, 0u, 1, 0, 3, false);
        }
        putText(x, y, buf);
        break;
    }
    case OSD_FLYTIME: {
        uint32_t seconds = s_osdStats.flightMs / 1000u;
        uint32_t value = seconds;
        char sym = (char)SYM_FLY_M;

        if (seconds > 99u * 60u + 59u) {
            sym = (char)SYM_FLY_H;
            value = seconds / 60u;
        }
        snprintf(buf, sizeof(buf), "%c%02lu:%02lu", sym,
                 (unsigned long)(value / 60u), (unsigned long)(value % 60u));
        putText(x, y, buf);
        break;
    }
    case OSD_TRIP_DIST:
        buf[0] = (char)SYM_TOTAL;
        osdFormatDistanceSymbol(buf + 1, (int32_t)s_osdStats.tripCm);
        putText(x, y, buf);
        break;
    case OSD_ODOMETER:
        putChar(x, y, SYM_ODOMETER);
        osdFormatDistanceSymbol(buf, (int32_t)s_osdStats.tripCm);
        putText((uint8_t)(x + 1u), y, buf);
        break;
    case OSD_WH_DRAWN:
        osdFormatCentiNumber(buf, osdEnergyCentiWh(), 0u, 2, 0, 3, false);
        buf[strlen(buf)] = (char)SYM_WH;
        buf[strlen(buf) + 1] = '\0';
        putText(x, y, buf);
        break;
    case OSD_EFFICIENCY_MAH_PER_KM: {
        int32_t gs = osdGroundSpeedCms();
        int32_t ca = getAmperage();
        int32_t centi = 0;

        if (gs > 100 && ca > 0) {
            centi = (int32_t)((int64_t)ca * 27778 / gs);
        }
        osdFormatCentiNumber(buf, centi, 0u, 2, 0, 3, false);
        buf[strlen(buf)] = (char)SYM_MAH;
        buf[strlen(buf) + 1] = '\0';
        putText(x, y, buf);
        break;
    }
    case OSD_EFFICIENCY_WH_PER_KM: {
        int32_t gs = osdGroundSpeedCms();
        int32_t centi = 0;

        if (gs > 100 && getAmperage() > 0) {
            float powerW = (float)getBatteryVoltage() * getAmperage() / 10000.0f;
            float whPerKm = powerW * 100.0f / (float)gs * 0.27778f;

            centi = (int32_t)(whPerKm * 100.0f + 0.5f);
        }
        osdFormatCentiNumber(buf, centi, 0u, 2, 0, 3, false);
        buf[strlen(buf)] = (char)SYM_WH;
        buf[strlen(buf) + 1] = '\0';
        putText(x, y, buf);
        break;
    }
    case OSD_HOME_DIR: {
        int32_t bearing = osdHomeBearingCdeg();

        if (bearing < 0) {
            putChar(x, y, osdArmed() ? '-' : SYM_ARROW_UP);
        } else if (osdDistanceToHomeCm() < 500) {
            putChar(x, y, SYM_HOME_NEAR);
        } else {
            int32_t rel = osdWrap180Cdeg(bearing - yawCdeg);

            if (rel < 0) {
                rel += 36000;
            }
            putChar(x, y, (uint16_t)(SYM_ARROW_UP + ((rel + 2250) / 4500) % 8));
        }
        break;
    }
    case OSD_HOME_HEADING_ERROR: {
        int32_t bearing = osdHomeBearingCdeg();

        buf[0] = (char)SYM_HOME;
        buf[1] = (char)SYM_HEADING;
        if (bearing >= 0 && attValid) {
            snprintf(buf + 2, sizeof(buf) - 2u, "%4d",
                     (int)(osdWrap180Cdeg(bearing - yawCdeg) / 100));
        } else {
            strcpy(buf + 2, "----");
        }
        buf[6] = (char)SYM_DEGREES;
        buf[7] = '\0';
        putText(x, y, buf);
        break;
    }
    case OSD_GLIDESLOPE: {
        int32_t distanceCm = osdDistanceToHomeCm();
        int32_t altCm = baroAltitudeCm();

        if (distanceCm > 0) {
            int32_t deg = (int32_t)(atan2f((float)altCm, (float)distanceCm) *
                                    57.29578f + 0.5f);

            snprintf(buf, 4, "%3d", (int)deg);
            buf[3] = (char)SYM_DEGREES;
            buf[4] = '\0';
        } else {
            strcpy(buf, "---");
        }
        putText(x, y, buf);
        break;
    }
    case OSD_REMAINING_DISTANCE_BEFORE_RTH: {
        int32_t distanceCm = osdDistanceToHomeCm();

        buf[0] = (char)SYM_HOME;
        osdFormatDistanceSymbol(buf + 1, distanceCm);
        putText(x, y, buf);
        break;
    }
    case OSD_REMAINING_FLIGHT_TIME_BEFORE_RTH: {
        uint32_t remaining = getBatteryRemainingCapacity();
        int32_t ca = getAmperage();

        if (!osdArmed() || ca <= 0 || remaining == 0u) {
            strcpy(buf, "--:--");
        } else {
            uint32_t seconds = (uint32_t)((int64_t)remaining * 360 / ca);

            if (seconds > 99u * 60u + 59u) {
                seconds = 99u * 60u + 59u;
            }
            snprintf(buf, sizeof(buf), "%02lu:%02lu",
                     (unsigned long)(seconds / 60u),
                     (unsigned long)(seconds % 60u));
        }
        putText(x, y, buf);
        break;
    }
    case OSD_GLIDE_TIME_REMAINING: {
        int32_t altCm = baroAltitudeCm();
        int32_t climb = osdClimbCms();

        if (altCm > 0 && climb < 0) {
            uint32_t seconds = (uint32_t)(altCm / -climb);

            if (seconds > 99u * 60u + 59u) {
                seconds = 99u * 60u + 59u;
            }
            snprintf(buf, sizeof(buf), "%02lu:%02lu",
                     (unsigned long)(seconds / 60u),
                     (unsigned long)(seconds % 60u));
        } else {
            strcpy(buf, "--:--");
        }
        putText(x, y, buf);
        break;
    }
    case OSD_GLIDE_RANGE: {
        int32_t altCm = baroAltitudeCm();
        int32_t climb = osdClimbCms();
        int32_t rangeCm = 0;

        if (altCm > 0 && climb < 0) {
            rangeCm = altCm / -climb * osdGroundSpeedCms();
        }
        osdFormatDistanceSymbol(buf, rangeCm);
        putText(x, y, buf);
        break;
    }
    case OSD_CLIMB_EFFICIENCY: {
        int32_t climb = osdClimbCms();
        int32_t centi = 0;

        if (climb > 100) {
            centi = (int32_t)((int64_t)getAmperage() * 100 / climb);
        }
        osdFormatCentiNumber(buf, centi, 0u, 1, 0, 3, false);
        putText(x, y, buf);
        break;
    }
    case OSD_CRSF_LQ: {
        uint8_t lq = rxGetRuntimeState()->linkQuality;

        snprintf(buf, sizeof(buf), "LQ%3u%%", (unsigned)lq);
        putText(x, y, buf);
        break;
    }
    case OSD_CRSF_RSSI_DBM:
    case OSD_CRSF_SNR_DB:
    case OSD_CRSF_TX_POWER:
        strcpy(buf, "---");
        putText(x, y, buf);
        break;
    case OSD_RC_SOURCE:
        putText(x, y, "STD");
        break;
    case OSD_VERSION:
        putText(x, y, "INAV 8.0.0");
        break;
    case OSD_BOARD_ALIGN_ROLL:
        putLabeledCenti(x, y, "ARL", boardAlignment.rollDeciDegrees * 10, 1, 3);
        break;
    case OSD_BOARD_ALIGN_PITCH:
        putLabeledCenti(x, y, "ARP", boardAlignment.pitchDeciDegrees * 10, 1, 3);
        break;
    case OSD_TPA:
        putLabeledCenti(x, y, "TPA",
                        (int32_t)controlRateProfileActive()->throttle.dynPID, 0, 3);
        break;
    case OSD_TPA_TIME_CONSTANT:
        putLabeledCenti(x, y, "TTC",
                        (int32_t)controlRateProfileActive()->throttle.fixedWingTauMs,
                        0, 4);
        break;
    case OSD_SAG_COMPENSATED_MAIN_BATT_VOLTAGE: {
        uint8_t decimals = osdConfig.main_voltage_decimals;
        uint8_t digits;

        if (decimals < 1u || decimals > 2u) {
            decimals = 1u;
        }
        digits = (uint8_t)(2u + decimals);
        osdFormatCentiNumber(buf, (int32_t)getBatteryVoltage(), 0u, decimals,
                             0, digits, false);
        buf[digits] = (char)SYM_VOLT;
        buf[digits + 1u] = '\0';
        putText(x, y, buf);
        break;
    }
    case OSD_MAIN_BATT_SAG_COMPENSATED_CELL_VOLTAGE:
        osdFormatCentiNumber(buf, (int32_t)getBatteryAverageCellVoltage(),
                             0u, 2, 0, 3, false);
        buf[3] = (char)SYM_VOLT;
        buf[4] = '\0';
        putText(x, y, buf);
        break;
    case OSD_POWER_SUPPLY_IMPEDANCE:
        putText(x, y, "---");
        break;
    case OSD_SCALED_THROTTLE_POS: {
        int throttle = ((int)rxGetChannelValue(RC_CHANNEL_THROTTLE) - 1000) / 10;

        if (throttle < 0) {
            throttle = 0;
        } else if (throttle > 100) {
            throttle = 100;
        }
        buf[0] = (char)SYM_THR;
        snprintf(buf + 1, sizeof(buf) - 1u, "%3d", throttle);
        putText(x, y, buf);
        break;
    }
    case OSD_NAV_FW_CRUISE_THR: {
        const batteryProfile_t *profile = currentBatteryProfile();

        putLabeledCenti(x, y, "CRZ",
                        profile != NULL ? (int32_t)profile->nav.cruise_throttle : 0,
                        0, 4);
        break;
    }
    case OSD_NAV_FW_PITCH2THR: {
        const batteryProfile_t *profile = currentBatteryProfile();

        putLabeledCenti(x, y, "P2T",
                        profile != NULL ? (int32_t)profile->nav.pitch_to_throttle : 0,
                        0, 3);
        break;
    }
    case OSD_MISSION: {
        uint16_t index = waypointActiveIndex();

        if (index > 0u) {
            snprintf(buf, sizeof(buf), "WP%2u", (unsigned)index);
        } else {
            strcpy(buf, "WP--");
        }
        putText(x, y, buf);
        break;
    }
    case OSD_CROSS_TRACK_ERROR: {
        const position_t *pos = positionGet();
        uint16_t index = waypointActiveIndex();
        waypoint_t from;
        waypoint_t to;

        if (pos != NULL && pos->valid && index >= 2u &&
            waypointGet((uint16_t)(index - 1u), &from) &&
            waypointGet(index, &to)) {
            int32_t errorCm = waypointCrossTrackCm(pos, &from, &to);
            int32_t magnitude = errorCm < 0 ? -errorCm : errorCm;

            buf[0] = errorCm < 0 ? '-' : '+';
            osdFormatDistanceSymbol(buf + 1, magnitude);
        } else {
            strcpy(buf, "---");
        }
        putText(x, y, buf);
        break;
    }
    case OSD_PLUS_CODE: {
        gnssFix_t fix;

        if (gnssGetFix != NULL && gnssGetFix(&fix) && fix.valid) {
            osdFormatPlusCode(buf, fix.latE7, fix.lonE7);
        } else {
            strcpy(buf, "---");
        }
        putText(x, y, buf);
        break;
    }
    case OSD_HORIZON_SIDEBARS:
        for (uint8_t row = 0; row < OSD_ROWS; ++row) {
            if (gridAt(0u, row) == SYM_BLANK) {
                putChar(0u, row, '|');
            }
            if (gridAt((uint8_t)(OSD_COLS - 1u), row) == SYM_BLANK) {
                putChar((uint8_t)(OSD_COLS - 1u), row, '|');
            }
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
    /* iNav defaults: osd_units = METRIC, osd_main_voltage_decimals = 1. */
    osdConfig.units = OSD_UNIT_METRIC;
    osdConfig.main_voltage_decimals = 1;
    s_layout = 0;
    osdStatsReset();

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
