/*
 * N4 - waypoint math and fixed-capacity waypoint list.
 *
 * Contract: docs/fc/components/n4-waypoint.md sections 3, 4 and 5.
 * Waypoints are iNav E7 coordinates projected onto the local tangent plane by
 * nav/position.c; north/east centimetres, centidegree bearings, centimetre
 * distances.  All arithmetic is integer.
 */

#include "nav/waypoint.h"

#include "fixed.h"

#include <stddef.h>
#include <string.h>

#define SQRT_LIMIT 3037000499LL
#define CDEG_FULL 36000L
#define CDEG_HALF 18000L
#define CM_PER_M 100LL
#define MM_PER_CM 10LL
#define WP_PASSED_BY_CDEG 10000L

static waypoint_t s_mission[NAV_MAX_WAYPOINTS];
static waypoint_t s_home;
static uint16_t s_count;
static uint16_t s_active;
static bool s_holding;
static uint32_t s_generation;

static int64_t satAddS64(int64_t a, int64_t b)
{
    if (b > 0 && a > INT64_MAX - b) {
        return INT64_MAX;
    }
    if (b < 0 && a < INT64_MIN - b) {
        return INT64_MIN;
    }
    return a + b;
}

static int64_t satSubS64(int64_t a, int64_t b)
{
    if (b > 0 && a < INT64_MIN + b) {
        return INT64_MIN;
    }
    if (b < 0 && a > INT64_MAX + b) {
        return INT64_MAX;
    }
    return a - b;
}

static int64_t satMulS64(int64_t a, int64_t b)
{
    if (a == 0 || b == 0) {
        return 0;
    }
    if (a > SQRT_LIMIT || a < -SQRT_LIMIT || b > SQRT_LIMIT ||
        b < -SQRT_LIMIT) {
        return ((a < 0) != (b < 0)) ? INT64_MIN : INT64_MAX;
    }
    return a * b;
}

static int64_t squareSat(int64_t value)
{
    if (value > SQRT_LIMIT || value < -SQRT_LIMIT) {
        return INT64_MAX;
    }
    return value * value;
}

static int64_t distanceSqSat(int64_t north, int64_t east)
{
    int64_t northSq = squareSat(north);
    int64_t eastSq = squareSat(east);

    if (northSq == INT64_MAX || eastSq == INT64_MAX) {
        return INT64_MAX;
    }
    return satAddS64(northSq, eastSq);
}

static int32_t saturateI32(int64_t value)
{
    if (value > INT32_MAX) {
        return INT32_MAX;
    }
    if (value < INT32_MIN) {
        return INT32_MIN;
    }
    return (int32_t)value;
}

static int32_t divRoundI32(int64_t num, int64_t den)
{
    int64_t result;

    if (den == 0) {
        return 0;
    }
    if (num == INT64_MAX) {
        return INT32_MAX;
    }
    if (num == INT64_MIN) {
        return INT32_MIN;
    }
    if (num >= 0) {
        result = (num + (den / 2)) / den;
    } else {
        result = -((-num + (den / 2)) / den);
    }
    return saturateI32(result);
}

static q15_t ratioToQ15(int64_t value, int64_t scale)
{
    int64_t scaled;

    if (scale <= 0) {
        return 0;
    }
    if (value >= 0) {
        scaled = (value * Q15_ONE + (scale / 2)) / scale;
    } else {
        scaled = -((-value * Q15_ONE + (scale / 2)) / scale);
    }
    if (scaled > INT16_MAX) {
        return INT16_MAX;
    }
    if (scaled < INT16_MIN) {
        return INT16_MIN;
    }
    return (q15_t)scaled;
}

static int64_t absS64(int64_t value)
{
    return (value < 0) ? -value : value;
}

static int32_t normalizeCdeg(int32_t cdeg)
{
    cdeg %= CDEG_FULL;
    if (cdeg < 0) {
        cdeg += CDEG_FULL;
    }
    return cdeg;
}

static int32_t wrapHalfCdeg(int32_t cdeg)
{
    cdeg %= CDEG_FULL;
    if (cdeg > CDEG_HALF) {
        cdeg -= CDEG_FULL;
    } else if (cdeg < -CDEG_HALF) {
        cdeg += CDEG_FULL;
    }
    return cdeg;
}

static bool positionUsable(const position_t *pos)
{
    return pos != NULL && pos->valid;
}

static bool waypointNorthEast(const waypoint_t *wp, int32_t *northCm,
                              int32_t *eastCm)
{
    if (wp == NULL) {
        return false;
    }
    return positionProjectE7(wp->lat, wp->lon, northCm, eastCm);
}

static bool offsetTo(const position_t *from, const waypoint_t *to,
                     int64_t *north, int64_t *east)
{
    int32_t wpNorth;
    int32_t wpEast;

    if (!waypointNorthEast(to, &wpNorth, &wpEast)) {
        return false;
    }
    *north = (int64_t)wpNorth - (int64_t)from->northCm;
    *east = (int64_t)wpEast - (int64_t)from->eastCm;
    return true;
}

int32_t waypointBearingCdeg(const position_t *from, const waypoint_t *to)
{
    int64_t north;
    int64_t east;
    int64_t scale;
    q15_t x;
    q15_t y;

    if (!positionUsable(from) || to == NULL ||
        !offsetTo(from, to, &north, &east)) {
        return 0;
    }

    scale = absS64(north);
    if (absS64(east) > scale) {
        scale = absS64(east);
    }
    if (scale == 0) {
        return 0;
    }

    x = ratioToQ15(north, scale);
    y = ratioToQ15(east, scale);
    return normalizeCdeg(radToCdeg(radAtan2(y, x)));
}

int32_t waypointDistanceCm(const position_t *from, const waypoint_t *to)
{
    int64_t north;
    int64_t east;

    if (!positionUsable(from) || to == NULL ||
        !offsetTo(from, to, &north, &east)) {
        return 0;
    }
    return sqrtI64(distanceSqSat(north, east));
}

int32_t waypointCrossTrackCm(const position_t *pos, const waypoint_t *from,
                             const waypoint_t *to)
{
    int32_t fromNorth;
    int32_t fromEast;
    int32_t toNorth;
    int32_t toEast;
    int64_t legNorth;
    int64_t legEast;
    int64_t offNorth;
    int64_t offEast;
    int64_t lengthCm;
    int64_t cross;
    int64_t first;
    int64_t second;

    if (!positionUsable(pos) || from == NULL || to == NULL) {
        return 0;
    }
    if (!waypointNorthEast(from, &fromNorth, &fromEast) ||
        !waypointNorthEast(to, &toNorth, &toEast)) {
        return 0;
    }

    legNorth = (int64_t)toNorth - (int64_t)fromNorth;
    legEast = (int64_t)toEast - (int64_t)fromEast;
    if (legNorth == 0 && legEast == 0) {
        return waypointDistanceCm(pos, from);
    }

    offNorth = (int64_t)pos->northCm - (int64_t)fromNorth;
    offEast = (int64_t)pos->eastCm - (int64_t)fromEast;
    lengthCm = sqrtI64(distanceSqSat(legNorth, legEast));

    first = satMulS64(legNorth, offEast);
    second = satMulS64(legEast, offNorth);
    cross = satSubS64(first, second);
    return divRoundI32(cross, lengthCm);
}

bool waypointReached(const position_t *pos, const waypoint_t *wp,
                     uint16_t radiusM)
{
    return waypointReachedCm(pos, wp, (int32_t)((int64_t)radiusM * CM_PER_M));
}

bool waypointReachedCm(const position_t *pos, const waypoint_t *wp,
                       int32_t radiusCm)
{
    if (!positionUsable(pos) || wp == NULL) {
        return false;
    }
    if (radiusCm < 0) {
        radiusCm = 0;
    }
    return (int64_t)waypointDistanceCm(pos, wp) <= radiusCm;
}

bool waypointReachedPassedBy(const position_t *pos, const waypoint_t *wp,
                             int32_t radiusCm, int32_t initialBearingCdeg,
                             bool haveInitialBearing)
{
    int32_t relativeCdeg;

    if (waypointReachedCm(pos, wp, radiusCm)) {
        return true;
    }
    if (!haveInitialBearing) {
        return false;
    }

    relativeCdeg = wrapHalfCdeg(waypointBearingCdeg(pos, wp) -
                                initialBearingCdeg);
    if (relativeCdeg < 0) {
        relativeCdeg = -relativeCdeg;
    }
    return relativeCdeg > WP_PASSED_BY_CDEG;
}

int32_t waypointAltitudeMm(const waypoint_t *wp)
{
    if (wp == NULL) {
        return 0;
    }
    return saturateI32((int64_t)wp->alt * MM_PER_CM);
}

void waypointInit(void)
{
    memset(s_mission, 0, sizeof(s_mission));
    memset(&s_home, 0, sizeof(s_home));
    s_home.action = NAV_WP_ACTION_WAYPOINT;
    s_home.flag = NAV_WP_FLAG_HOME;
    s_count = 0U;
    s_active = 0U;
    s_holding = false;
    s_generation++;
}

bool waypointLoad(const waypoint_t *waypoints, uint16_t count)
{
    if (count > NAV_MAX_WAYPOINTS) {
        return false;
    }
    if (count != 0U && waypoints == NULL) {
        return false;
    }
    if (count == 0U) {
        waypointClear();
        return true;
    }

    memcpy(s_mission, waypoints, (size_t)count * sizeof(s_mission[0]));
    s_count = count;
    s_active = 0U;
    s_holding = false;
    s_generation++;
    return true;
}

void waypointClear(void)
{
    memset(s_mission, 0, sizeof(s_mission));
    s_count = 0U;
    s_active = 0U;
    s_holding = false;
    s_generation++;
}

uint32_t waypointMissionGeneration(void)
{
    return s_generation;
}

uint16_t waypointCount(void)
{
    return s_count;
}

uint16_t waypointActiveIndex(void)
{
    if (s_count == 0U) {
        return 0U;
    }
    return (uint16_t)(s_active + 1U);
}

bool waypointActivate(uint16_t wpNumber)
{
    if (wpNumber == 0U || wpNumber > s_count) {
        return false;
    }
    s_active = (uint16_t)(wpNumber - 1U);
    s_holding = false;
    return true;
}

const waypoint_t *waypointActive(void)
{
    if (s_count == 0U) {
        return NULL;
    }
    return &s_mission[s_active];
}

bool waypointGet(uint16_t wpNumber, waypoint_t *out)
{
    if (out == NULL) {
        return false;
    }
    if (wpNumber == 0U) {
        *out = s_home;
        return true;
    }
    if (wpNumber > s_count) {
        return false;
    }
    *out = s_mission[wpNumber - 1U];
    return true;
}

bool waypointSlotGet(uint8_t slot, waypoint_t *out)
{
    if (out == NULL || slot >= NAV_MAX_WAYPOINTS) {
        return false;
    }
    *out = s_mission[slot];
    return true;
}

static bool coordsInRange(int32_t latE7, int32_t lonE7)
{
    return (int64_t)latE7 >= -900000000LL && (int64_t)latE7 <= 900000000LL &&
           (int64_t)lonE7 >= -1800000000LL && (int64_t)lonE7 <= 1800000000LL;
}

bool waypointSet(uint8_t number, const waypoint_t *wp)
{
    if (wp == NULL) {
        return false;
    }
    /*
     * navigation/navigation.c:3679-3700: 0 rewrites home and 255 drives the
     * GCS-assisted desired position.  Both require GCS-assisted navigation,
     * which this reduced model does not have, so they are rejected rather
     * than silently treated as ordinary mission points.
     */
    if (number == 0U || number == 255U) {
        return false;
    }
    if (number > NAV_MAX_WAYPOINTS) {
        return false;
    }

    s_mission[number - 1U] = *wp;
    if (number > s_count) {
        if (s_count == 0U) {
            s_active = 0U;
            s_holding = false;
        }
        s_count = number;
    }
    s_generation++;
    return true;
}

bool waypointListValid(void)
{
    uint16_t i;

    if (s_count == 0U) {
        return false;
    }
    for (i = 0U; i < s_count; i++) {
        if (!coordsInRange(s_mission[i].lat, s_mission[i].lon)) {
            return false;
        }
    }
    return true;
}

const waypoint_t *waypointHome(void)
{
    return &s_home;
}

void waypointSetHome(const waypoint_t *home)
{
    if (home != NULL) {
        s_home = *home;
    }
}

bool waypointAdvance(const position_t *pos, uint16_t radiusM)
{
    return waypointAdvanceCm(pos, (int32_t)radiusM * 100);
}

bool waypointAdvanceCm(const position_t *pos, int32_t radiusCm)
{
    if (s_count == 0U) {
        return false;
    }
    if (!waypointReachedCm(pos, &s_mission[s_active], radiusCm)) {
        return false;
    }

    (void)waypointAdvanceNext();
    return true;
}

bool waypointAdvanceNext(void)
{
    if (s_count == 0U) {
        return false;
    }
    if ((uint16_t)(s_active + 1U) < s_count) {
        s_active++;
        s_holding = false;
        return true;
    }
    s_holding = true;
    return false;
}

bool waypointHolding(void)
{
    return s_holding;
}

int32_t waypointActiveBearingCdeg(const position_t *pos)
{
    if (s_count == 0U) {
        return 0;
    }
    return waypointBearingCdeg(pos, &s_mission[s_active]);
}

int32_t waypointActiveDistanceCm(const position_t *pos)
{
    if (s_count == 0U) {
        return 0;
    }
    return waypointDistanceCm(pos, &s_mission[s_active]);
}
