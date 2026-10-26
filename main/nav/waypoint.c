/*
 * N4 - waypoint math and fixed-capacity waypoint list.
 *
 * Contract: docs/fc/components/n4-waypoint.md sections 3, 4 and 5.
 * Local-frame units follow docs/fc/02-coordinate-and-units.md:
 * north/east centimetres, centidegree bearings, centimetre distances.
 * All arithmetic is integer.
 */

#include "nav/waypoint.h"

#include "fixed.h"

#include <stddef.h>
#include <string.h>

#define SQRT_LIMIT 3037000499LL
#define CDEG_FULL 36000L
#define CM_PER_M 100LL

static waypoint_t s_waypoints[NAV_MAX_WAYPOINTS];
static uint16_t s_count;
static uint16_t s_active;
static bool s_holding;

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

static bool positionUsable(const position_t *pos)
{
    return pos != NULL && pos->valid;
}

static int64_t northTo(const position_t *from, const waypoint_t *to)
{
    return (int64_t)to->latE7 - (int64_t)from->northCm;
}

static int64_t eastTo(const position_t *from, const waypoint_t *to)
{
    return (int64_t)to->lonE7 - (int64_t)from->eastCm;
}

int32_t waypointBearingCdeg(const position_t *from, const waypoint_t *to)
{
    int64_t north;
    int64_t east;
    int64_t scale;
    q15_t x;
    q15_t y;

    if (!positionUsable(from) || to == NULL) {
        return 0;
    }

    north = northTo(from, to);
    east = eastTo(from, to);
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

    if (!positionUsable(from) || to == NULL) {
        return 0;
    }

    north = northTo(from, to);
    east = eastTo(from, to);
    return sqrtI64(distanceSqSat(north, east));
}

int32_t waypointCrossTrackCm(const position_t *pos, const waypoint_t *from,
                             const waypoint_t *to)
{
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

    legNorth = (int64_t)to->latE7 - (int64_t)from->latE7;
    legEast = (int64_t)to->lonE7 - (int64_t)from->lonE7;
    if (legNorth == 0 && legEast == 0) {
        return waypointDistanceCm(pos, from);
    }

    offNorth = (int64_t)pos->northCm - (int64_t)from->latE7;
    offEast = (int64_t)pos->eastCm - (int64_t)from->lonE7;
    lengthCm = sqrtI64(distanceSqSat(legNorth, legEast));

    first = satMulS64(legNorth, offEast);
    second = satMulS64(legEast, offNorth);
    cross = satSubS64(first, second);
    return divRoundI32(cross, lengthCm);
}

bool waypointReached(const position_t *pos, const waypoint_t *wp,
                     uint16_t radiusM)
{
    int64_t limitCm;

    if (!positionUsable(pos) || wp == NULL) {
        return false;
    }
    limitCm = (int64_t)radiusM * CM_PER_M;
    return (int64_t)waypointDistanceCm(pos, wp) <= limitCm;
}

void waypointInit(void)
{
    memset(s_waypoints, 0, sizeof(s_waypoints));
    s_count = 0U;
    s_active = 0U;
    s_holding = false;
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

    memcpy(s_waypoints, waypoints, (size_t)count * sizeof(s_waypoints[0]));
    s_count = count;
    s_active = 0U;
    s_holding = false;
    return true;
}

void waypointClear(void)
{
    memset(s_waypoints, 0, sizeof(s_waypoints));
    s_count = 0U;
    s_active = 0U;
    s_holding = false;
}

uint16_t waypointCount(void)
{
    return s_count;
}

uint16_t waypointActiveIndex(void)
{
    return s_active;
}

bool waypointActivate(uint16_t index)
{
    if (index >= s_count) {
        return false;
    }
    s_active = index;
    s_holding = false;
    return true;
}

const waypoint_t *waypointActive(void)
{
    if (s_count == 0U) {
        return NULL;
    }
    return &s_waypoints[s_active];
}

bool waypointAdvance(const position_t *pos, uint16_t radiusM)
{
    const waypoint_t *active;

    if (s_count == 0U) {
        return false;
    }
    active = &s_waypoints[s_active];
    if (!waypointReached(pos, active, radiusM)) {
        return false;
    }

    if ((uint16_t)(s_active + 1U) < s_count) {
        s_active++;
        s_holding = false;
    } else {
        s_holding = true;
    }
    return true;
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
    return waypointBearingCdeg(pos, &s_waypoints[s_active]);
}

int32_t waypointActiveDistanceCm(const position_t *pos)
{
    if (s_count == 0U) {
        return 0;
    }
    return waypointDistanceCm(pos, &s_waypoints[s_active]);
}
