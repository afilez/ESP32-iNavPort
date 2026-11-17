/* SPDX-License-Identifier: GPL-3.0 */

/*
 * Geozone geometry, integer domain.  Provenance map and numeric rules live
 * in nav/geozone_math.h; this file only implements them.
 */
#include "nav/geozone_math.h"

#include <limits.h>

#define GZ_NORMAL_MAX (1LL << 20)
#define GZ_Q30_ONE (1LL << 30)
#define GZ_CDEG_FULL 36000

static int32_t satI32(int64_t v)
{
    if (v > INT32_MAX) {
        return INT32_MAX;
    }
    if (v < INT32_MIN) {
        return INT32_MIN;
    }
    return (int32_t)v;
}

static int64_t absI64(int64_t v)
{
    return (v < 0) ? -v : v;
}

/* round(num/den), denominator forced positive */
static int64_t divRoundI64(int64_t num, int64_t den)
{
    int64_t half;
    if (den < 0) {
        num = -num;
        den = -den;
    }
    half = den / 2;
    if (num >= 0) {
        return (num + half) / den;
    }
    return -((-num + half) / den);
}

/*
 * floor((num << bits) / den) on 64-bit magnitudes, saturating to +-limit.
 * The intermediate (num << bits) is never formed, so no 30-bit shift can
 * overflow; the integer part is checked against limit before every
 * doubling step.
 */
static int64_t divFracI64(int64_t num, int64_t den, unsigned bits,
                          int64_t limit)
{
    int neg = 0;
    int64_t q;
    int64_t r;
    unsigned i;

    if (den == 0 || limit <= 0) {
        return 0;
    }
    if (num < 0) {
        num = -num;
        neg = 1;
    }
    if (den < 0) {
        den = -den;
        neg = !neg;
    }
    q = num / den;
    r = num % den;
    for (i = 0; i < bits; i++) {
        if (q >= limit) {
            return neg ? -limit : limit;
        }
        q <<= 1;
        r <<= 1;
        if (r >= den) {
            r -= den;
            q++;
        }
    }
    if (q > limit) {
        q = limit;
    }
    return neg ? -q : q;
}

/*
 * round(a * b / c) with a split at 16 bits: a*b is never formed.  Valid for
 * |b| <= 2^47, which covers every cross/dot product in this file.
 */
static int64_t mulDivI64(int64_t a, int64_t b, int64_t c)
{
    int neg = 0;
    uint64_t ua;
    uint64_t ub;
    uint64_t uc;
    uint64_t ah;
    uint64_t al;
    uint64_t q;
    uint64_t r;
    uint64_t lo;
    uint64_t rem;

    if (c == 0) {
        return 0;
    }
    if (a < 0) {
        a = -a;
        neg = !neg;
    }
    if (b < 0) {
        b = -b;
        neg = !neg;
    }
    if (c < 0) {
        c = -c;
        neg = !neg;
    }
    ua = (uint64_t)a;
    ub = (uint64_t)b;
    uc = (uint64_t)c;
    ah = ua >> 16;
    al = ua & 0xFFFFu;
    q = (ah * ub) / uc;
    r = (ah * ub) % uc;
    lo = (r << 16) + al * ub;
    if (q > (uint64_t)(INT64_MAX >> 16)) {
        return neg ? INT64_MIN : INT64_MAX;
    }
    q = (q << 16) + lo / uc;
    rem = lo % uc;
    if (rem >= uc - rem) {
        q++;
    }
    if (q > (uint64_t)INT64_MAX) {
        q = (uint64_t)INT64_MAX;
    }
    return neg ? -(int64_t)q : (int64_t)q;
}

/* sqrt(sq) rounded to nearest; sq <= ~1e13 so (r+1)^2 cannot overflow */
static int64_t sqrtRoundI64(int64_t sq)
{
    int64_t r;
    if (sq <= 0) {
        return 0;
    }
    r = sqrtI64(sq);
    if ((r + 1) * (r + 1) - sq < sq - r * r) {
        r++;
    }
    return r;
}

/* (v * q) >> 30 for a Q1.30 factor; |v*q| <= 2e6 * 2^30 fits int64 */
static int64_t mulQ30I64(int64_t v, int32_t q)
{
    return divRoundI64(v * q, GZ_Q30_ONE);
}

static geoVec3l_t vecFromPoint(const geoPoint3_t *p)
{
    geoVec3l_t v = {p->x, p->y, p->z};
    return v;
}

/* a - b */
static geoVec3l_t vecSub(const geoPoint3_t *a, const geoPoint3_t *b)
{
    geoVec3l_t v = {(int64_t)a->x - b->x, (int64_t)a->y - b->y,
                    (int64_t)a->z - b->z};
    return v;
}

/* a x b; each component is a difference of two-factor products */
static geoVec3l_t crossVec(const geoVec3l_t *a, const geoVec3l_t *b)
{
    geoVec3l_t r = {a->y * b->z - a->z * b->y,
                    a->z * b->x - a->x * b->z,
                    a->x * b->y - a->y * b->x};
    return r;
}

static int64_t dotVec(const geoVec3l_t *a, const geoVec3l_t *b)
{
    return a->x * b->x + a->y * b->y + a->z * b->z;
}

static int64_t vecAbsMax(const geoVec3l_t *v)
{
    int64_t m = absI64(v->x);
    if (absI64(v->y) > m) {
        m = absI64(v->y);
    }
    if (absI64(v->z) > m) {
        m = absI64(v->z);
    }
    return m;
}

static int vecShiftFor(int64_t m)
{
    int sh = 0;
    while (m > GZ_NORMAL_MAX) {
        m >>= 1;
        sh++;
    }
    return sh;
}

static void vecShiftRight(geoVec3l_t *v, int sh)
{
    if (sh > 0) {
        v->x >>= sh;
        v->y >>= sh;
        v->z >>= sh;
    }
}

/* Bring one normal down to <= 2^20 per component (arithmetic shift, so the
 * direction is preserved to <= 2^-20 relative). */
static void shrinkVec(geoVec3l_t *v)
{
    vecShiftRight(v, vecShiftFor(vecAbsMax(v)));
}

/* Same shift for a pair, so dot products keep a common scale. */
static void shrinkVecPair(geoVec3l_t *a, geoVec3l_t *b)
{
    int64_t m = vecAbsMax(a);
    int sh;
    if (vecAbsMax(b) > m) {
        m = vecAbsMax(b);
    }
    sh = vecShiftFor(m);
    vecShiftRight(a, sh);
    vecShiftRight(b, sh);
}

/* TRUE if point lies on the same side of pos as ref */
static bool isInFront(const geoPoint3_t *pos, const geoPoint3_t *point,
                      const geoPoint3_t *ref)
{
    geoVec3l_t refDir = {(int64_t)pos->x - ref->x, (int64_t)pos->y - ref->y,
                         (int64_t)pos->z - ref->z};
    geoVec3l_t dir = {(int64_t)point->x - pos->x, (int64_t)point->y - pos->y,
                      (int64_t)point->z - pos->z};
    return dotVec(&refDir, &dir) < 0;
}

int64_t geoDist2Sq(const geoPoint2_t *a, const geoPoint2_t *b)
{
    int64_t dx = (int64_t)a->x - b->x;
    int64_t dy = (int64_t)a->y - b->y;
    return dx * dx + dy * dy;
}

int64_t geoDist3Sq(const geoPoint3_t *a, const geoPoint3_t *b)
{
    int64_t dx = (int64_t)a->x - b->x;
    int64_t dy = (int64_t)a->y - b->y;
    int64_t dz = (int64_t)a->z - b->z;
    return dx * dx + dy * dy + dz * dz;
}

int32_t geoDist2(const geoPoint2_t *a, const geoPoint2_t *b)
{
    return satI32(sqrtRoundI64(geoDist2Sq(a, b)));
}

int32_t geoDist3(const geoPoint3_t *a, const geoPoint3_t *b)
{
    return satI32(sqrtRoundI64(geoDist3Sq(a, b)));
}

bool geoIsPointInCircle(const geoPoint2_t *point, const geoPoint2_t *center,
                        int32_t radius)
{
    int64_t r = radius;
    if (radius <= 0) {
        return false;
    }
    return geoDist2Sq(point, center) < r * r;
}

bool geoIsPointInPolygon(const geoPoint2_t *point,
                         const geoPoint2_t *vertices, uint8_t vertexCount)
{
    bool result = false;
    const geoPoint2_t *prev;
    uint8_t i;

    if (vertexCount < 3) {
        return false;
    }
    prev = &vertices[vertexCount - 1];
    for (i = 0; i < vertexCount; i++) {
        const geoPoint2_t *current = &vertices[i];
        const geoPoint2_t *p1 = current;
        const geoPoint2_t *p2 = prev;

        if (prev->x > current->x) {
            p1 = prev;
            p2 = current;
        }
        if ((current->x < point->x) == (point->x <= prev->x) &&
            (int64_t)(point->y - p1->y) * (p2->x - p1->x) <
                (int64_t)(p2->y - p1->y) * (point->x - p1->x)) {
            result = !result;
        }
        prev = current;
    }
    return result;
}

bool geoIsPointOnLine2(const geoPoint2_t *lineStart,
                       const geoPoint2_t *lineEnd,
                       const geoPoint2_t *linePoint)
{
    int32_t a = geoDist2(linePoint, lineStart);
    int32_t b = geoDist2(linePoint, lineEnd);
    int32_t c = geoDist2(lineStart, lineEnd);
    return (int64_t)a + b == c;
}

bool geoIsPointOnLine3(const geoPoint3_t *lineStart,
                       const geoPoint3_t *lineEnd,
                       const geoPoint3_t *linePoint)
{
    int32_t a = geoDist3(linePoint, lineStart);
    int32_t b = geoDist3(linePoint, lineEnd);
    int32_t c = geoDist3(lineStart, lineEnd);
    return (int64_t)a + b == c;
}

bool geoIsInAltitudeRange(int32_t z, int32_t minAltitude, int32_t maxAltitude)
{
    return (z >= minAltitude || minAltitude == 0) && z <= maxAltitude;
}

bool geoIsPointOnBorder(const geoPoint3_t *pos, const geoPoint2_t *vertices,
                        uint8_t vertexCount, int32_t minAltitude,
                        int32_t maxAltitude)
{
    const geoPoint2_t *prev;
    geoPoint2_t flat;
    uint8_t i;
    bool onBorder = false;

    if (vertexCount < 3) {
        return false;
    }
    flat.x = pos->x;
    flat.y = pos->y;
    prev = &vertices[vertexCount - 1];
    for (i = 0; i < vertexCount; i++) {
        if (geoIsPointOnLine2(prev, &vertices[i], &flat)) {
            onBorder = true;
            break;
        }
        prev = &vertices[i];
    }
    if (!onBorder) {
        return false;
    }
    return geoIsInAltitudeRange(pos->z, minAltitude, maxAltitude);
}

bool geoIsInZone(uint8_t shape, const geoPoint3_t *pos,
                 const geoPoint2_t *vertices, uint8_t vertexCount,
                 int32_t radius, int32_t minAltitude, int32_t maxAltitude,
                 bool ignoreAltitude)
{
    bool isIn2D;
    geoPoint2_t flat;

    flat.x = pos->x;
    flat.y = pos->y;
    if (shape == GEOZONE_SHAPE_POLYGON) {
        isIn2D = geoIsPointInPolygon(&flat, vertices, vertexCount) ||
                 geoIsPointOnBorder(pos, vertices, vertexCount, minAltitude,
                                    maxAltitude);
    } else if (shape == GEOZONE_SHAPE_CIRCULAR) {
        isIn2D = geoIsPointInCircle(&flat, vertices, radius);
    } else {
        return false;
    }
    if (isIn2D && !ignoreAltitude) {
        return geoIsInAltitudeRange(pos->z, minAltitude, maxAltitude);
    }
    return isIn2D;
}

bool geoIsPointRightFromLine(const geoPoint2_t *lineStart,
                             const geoPoint2_t *lineEnd,
                             const geoPoint2_t *point)
{
    return (int64_t)(lineEnd->x - lineStart->x) * (point->y - lineStart->y) -
               (int64_t)(lineEnd->y - lineStart->y) *
                   (point->x - lineStart->x) >
           0;
}

rad_t geoAngleFromSideLengthRad(int32_t a, int32_t b, int32_t c)
{
    int64_t bb = (int64_t)b * b;
    int64_t cc = (int64_t)c * c;
    int64_t aa = (int64_t)a * a;
    int64_t den = 2 * (int64_t)b * c;
    int64_t cosQ30;
    int64_t rootQ30;
    int64_t sq;

    if (b == 0 || c == 0) {
        return 0;
    }
    cosQ30 = divFracI64(bb + cc - aa, den, 30, GZ_Q30_ONE);
    sq = GZ_Q30_ONE * GZ_Q30_ONE - cosQ30 * cosQ30;
    rootQ30 = sqrtI64(sq);
    /* A Q30 value of exactly +1.0 shifts to 32768, which wraps to -32768 in
     * q15_t and inverts the angle; saturate the positive end instead. */
    return radAtan2((q15_t)((rootQ30 >= GZ_Q30_ONE) ? 32767 : (rootQ30 >> 15)),
                    (q15_t)((cosQ30 >= GZ_Q30_ONE) ? 32767 : (cosQ30 >> 15)));
}

int32_t geoAngleCdegFrom3Points(const geoPoint2_t *a, const geoPoint2_t *b,
                                const geoPoint2_t *c)
{
    int32_t ab = geoDist2(a, b);
    int32_t ac = geoDist2(a, c);
    int32_t bc = geoDist2(b, c);
    return radToCdeg(geoAngleFromSideLengthRad(ab, ac, bc));
}

void geoCalcPointOnLine(geoPoint2_t *result, const geoPoint2_t *start,
                        const geoPoint2_t *end, int32_t distance)
{
    int64_t dx = (int64_t)end->x - start->x;
    int64_t dy = (int64_t)end->y - start->y;
    int64_t len = sqrtRoundI64(dx * dx + dy * dy);

    if (len == 0) {
        *result = *start;
        return;
    }
    result->x = satI32((int64_t)start->x + mulDivI64(dx, distance, len));
    result->y = satI32((int64_t)start->y + mulDivI64(dy, distance, len));
}

geoPoint2_t geoCalcNearestPointOnLine(const geoPoint2_t *lineStart,
                                      const geoPoint2_t *lineEnd,
                                      const geoPoint2_t *point)
{
    geoPoint2_t result;
    int64_t apx = (int64_t)point->x - lineStart->x;
    int64_t apy = (int64_t)point->y - lineStart->y;
    int64_t abx = (int64_t)lineEnd->x - lineStart->x;
    int64_t aby = (int64_t)lineEnd->y - lineStart->y;
    int64_t mag = abx * abx + aby * aby;
    int64_t prod = apx * abx + apy * aby;

    if (mag == 0 || prod <= 0) {
        return *lineStart;
    }
    if (prod >= mag) {
        return *lineEnd;
    }
    result.x = satI32((int64_t)lineStart->x + mulDivI64(abx, prod, mag));
    result.y = satI32((int64_t)lineStart->y + mulDivI64(aby, prod, mag));
    return result;
}

int32_t geoWrapCdeg(int32_t cdeg)
{
    int32_t r = cdeg % GZ_CDEG_FULL;
    if (r < 0) {
        r += GZ_CDEG_FULL;
    }
    return r;
}

bool geoCalcLineLineIntersection(geoPoint2_t *intersection,
                                 const geoPoint2_t *line1Start,
                                 const geoPoint2_t *line1End,
                                 const geoPoint2_t *line2Start,
                                 const geoPoint2_t *line2End, bool isSegment)
{
    int64_t s1;
    int64_t t1;
    int64_t r1;
    int64_t s2;
    int64_t t2;
    int64_t r2;
    int64_t det;
    int64_t s0num;
    int64_t t0num;

    intersection->x = 0;
    intersection->y = 0;
    s1 = (int64_t)line1End->x - line1Start->x;
    t1 = -((int64_t)line2End->x - line2Start->x);
    r1 = (int64_t)line2Start->x - line1Start->x;
    s2 = (int64_t)line1End->y - line1Start->y;
    t2 = -((int64_t)line2End->y - line2Start->y);
    r2 = (int64_t)line2Start->y - line1Start->y;
    det = s1 * t2 - t1 * s2;
    if (det == 0) {
        return false;
    }
    s0num = r1 * t2 - t1 * r2;
    t0num = s1 * r2 - r1 * s2;
    if (s0num == 0 && t0num == 0) {
        return false;
    }
    if (isSegment) {
        int64_t s0 = divFracI64(s0num, det, 30, 2 * GZ_Q30_ONE);
        int64_t t0 = divFracI64(t0num, det, 30, 2 * GZ_Q30_ONE);
        if (s0 <= 0 || s0 >= GZ_Q30_ONE || t0 <= 0 || t0 >= GZ_Q30_ONE) {
            return false;
        }
    }
    intersection->x =
        satI32((int64_t)line1Start->x + mulDivI64(s1, s0num, det));
    intersection->y =
        satI32((int64_t)line1Start->y + mulDivI64(s2, s0num, det));
    return true;
}

void geoCalcPlaneNormal(geoVec3l_t *normal, const geoPoint3_t *p1,
                        const geoPoint3_t *p2, const geoPoint3_t *p3)
{
    geoVec3l_t a = vecSub(p2, p1);
    geoVec3l_t b = vecSub(p3, p1);
    *normal = crossVec(&a, &b);
}

/*
 * result = linePoint + lineVector * (-p2/p3); the normal is shrunk to
 * <= 2^20 per component first, which scales p2 and p3 by the same power of
 * two and leaves their ratio unchanged.
 */
static bool planeHit(geoPoint3_t *result, const geoPoint3_t *lineVector,
                     const geoPoint3_t *linePoint,
                     const geoVec3l_t *planeNormal,
                     const geoPoint3_t *planePoint)
{
    geoVec3l_t n = *planeNormal;
    geoVec3l_t diff = vecSub(linePoint, planePoint);
    geoVec3l_t lv = vecFromPoint(lineVector);
    int64_t p2;
    int64_t p3;

    shrinkVec(&n);
    if (n.x == 0 && n.y == 0 && n.z == 0) {
        return false;
    }
    p2 = dotVec(&diff, &n);
    p3 = dotVec(&lv, &n);
    if (p3 == 0) {
        return false;
    }
    result->x = satI32((int64_t)linePoint->x + mulDivI64(lv.x, -p2, p3));
    result->y = satI32((int64_t)linePoint->y + mulDivI64(lv.y, -p2, p3));
    result->z = satI32((int64_t)linePoint->z + mulDivI64(lv.z, -p2, p3));
    return true;
}

bool geoCalcLinePlaneIntersection(geoPoint3_t *result,
                                  const geoPoint3_t *lineVector,
                                  const geoPoint3_t *linePoint,
                                  const geoVec3l_t *planeNormal,
                                  const geoPoint3_t *planePoint)
{
    return planeHit(result, lineVector, linePoint, planeNormal, planePoint);
}

bool geoCalcLineTriangleIntersection(geoPoint3_t *intersection,
                                     const geoPoint3_t *org,
                                     const geoPoint3_t *dir,
                                     const geoPoint3_t *v0,
                                     const geoPoint3_t *v1,
                                     const geoPoint3_t *v2)
{
    geoVec3l_t dirv = vecFromPoint(dir);
    geoVec3l_t v0v1 = vecSub(v1, v0);
    geoVec3l_t v0v2 = vecSub(v2, v0);
    geoVec3l_t tvec = vecSub(org, v0);
    geoVec3l_t pvec = crossVec(&dirv, &v0v2);
    geoVec3l_t quvec = crossVec(&tvec, &v0v1);
    int64_t det;
    int64_t uQ30;
    int64_t vQ30;
    int64_t tNum;
    int64_t tx;

    shrinkVecPair(&pvec, &quvec);
    det = dotVec(&v0v1, &pvec);
    if (det == 0) {
        return false;
    }
    uQ30 = divFracI64(dotVec(&tvec, &pvec), det, 30, 2 * GZ_Q30_ONE);
    if (uQ30 < 0 || uQ30 > GZ_Q30_ONE) {
        return false;
    }
    vQ30 = divFracI64(dotVec(&dirv, &quvec), det, 30, 2 * GZ_Q30_ONE);
    if (vQ30 < 0 || uQ30 + vQ30 > GZ_Q30_ONE) {
        return false;
    }
    tNum = dotVec(&v0v2, &quvec);
    tx = mulDivI64(dir->x, tNum, det);
    intersection->x = satI32((int64_t)org->x + tx);
    intersection->y =
        satI32((int64_t)org->y + mulDivI64(dir->y, tNum, det));
    intersection->z =
        satI32((int64_t)org->z + mulDivI64(dir->z, tNum, det));
    return true;
}

bool geoCalcLinePolygonIntersection(geoPoint3_t *intersect,
                                    const geoPoint3_t *pos,
                                    const geoPoint3_t *pos2, int32_t height,
                                    const geoPoint2_t *vertices,
                                    uint8_t vertexCount)
{
    geoPoint3_t p1;
    geoPoint3_t p2;
    geoPoint3_t p3;
    geoPoint3_t dir;
    geoPoint3_t tmp;
    geoVec3l_t normal;
    geoPoint2_t flat;

    if (vertexCount < 3) {
        return false;
    }
    p1.x = vertices[0].x;
    p1.y = vertices[0].y;
    p1.z = height;
    p2.x = vertices[1].x;
    p2.y = vertices[1].y;
    p2.z = height;
    p3.x = vertices[2].x;
    p3.y = vertices[2].y;
    p3.z = height;
    geoCalcPlaneNormal(&normal, &p1, &p2, &p3);
    dir.x = pos->x - pos2->x;
    dir.y = pos->y - pos2->y;
    dir.z = pos->z - pos2->z;
    if (!planeHit(&tmp, &dir, pos2, &normal, &p1)) {
        return false;
    }
    flat.x = tmp.x;
    flat.y = tmp.y;
    if (!geoIsPointInPolygon(&flat, vertices, vertexCount)) {
        return false;
    }
    *intersect = tmp;
    return true;
}

/*
 * Parametric line/circle intersection: closest point on the line to the
 * centre, then one square root for the half chord.  No slope, so a vertical
 * line is handled exactly; only two-factor products and one sqrtI64().
 */
bool geoCalcLineCircleIntersection(geoPoint2_t *intersection1,
                                   geoPoint2_t *intersection2,
                                   const geoPoint2_t *startPos,
                                   const geoPoint2_t *endPos,
                                   const geoPoint2_t *circleCenter,
                                   int32_t radius)
{
    int64_t dx = (int64_t)endPos->x - startPos->x;
    int64_t dy = (int64_t)endPos->y - startPos->y;
    int64_t len2 = dx * dx + dy * dy;
    int64_t toCenterX = (int64_t)circleCenter->x - startPos->x;
    int64_t toCenterY = (int64_t)circleCenter->y - startPos->y;
    int64_t t0num = toCenterX * dx + toCenterY * dy;
    int64_t baseX;
    int64_t baseY;
    int64_t offX;
    int64_t offY;
    int64_t d2;
    int64_t r2;
    int64_t halfChord;
    int64_t len;

    if (len2 == 0 || radius <= 0) {
        return false;
    }
    baseX = (int64_t)startPos->x + mulDivI64(dx, t0num, len2);
    baseY = (int64_t)startPos->y + mulDivI64(dy, t0num, len2);
    offX = baseX - circleCenter->x;
    offY = baseY - circleCenter->y;
    d2 = offX * offX + offY * offY;
    r2 = (int64_t)radius * radius;
    if (d2 >= r2) {
        return false;
    }
    halfChord = sqrtRoundI64(r2 - d2);
    len = sqrtRoundI64(len2);
    offX = mulDivI64(dx, halfChord, len);
    offY = mulDivI64(dy, halfChord, len);
    intersection1->x = satI32(baseX + offX);
    intersection1->y = satI32(baseY + offY);
    intersection2->x = satI32(baseX - offX);
    intersection2->y = satI32(baseY - offY);
    return true;
}

static bool capHit(geoPoint3_t *cap, const geoPoint3_t *startPos,
                   const geoPoint3_t *endPos, const geoPoint3_t *dir,
                   const geoPoint3_t *center, int32_t radius, bool top,
                   int32_t height)
{
    geoPoint3_t p1;
    geoPoint3_t p2;
    geoPoint3_t p3;
    geoVec3l_t normal;
    geoPoint2_t flatCenter;
    geoPoint2_t flatCap;

    p3.x = center->x;
    p3.y = center->y;
    p3.z = center->z + height;
    p1.x = center->x + radius;
    p1.y = center->y;
    p1.z = p3.z;
    p2.x = center->x;
    p2.y = center->y + radius;
    p2.z = p3.z;
    geoCalcPlaneNormal(&normal, &p3, &p1, &p2);
    if (!planeHit(cap, dir, top ? startPos : endPos, &normal, &p3)) {
        return false;
    }
    flatCenter.x = center->x;
    flatCenter.y = center->y;
    flatCap.x = cap->x;
    flatCap.y = cap->y;
    return geoIsPointInCircle(&flatCap, &flatCenter, radius) &&
           isInFront(startPos, cap, endPos);
}

bool geoCalcLineCylinderIntersection(geoPoint3_t *intersection,
                                     int32_t *distance,
                                     const geoPoint3_t *startPos,
                                     const geoPoint3_t *endPos,
                                     const geoPoint3_t *circleCenter,
                                     int32_t radius, int32_t height,
                                     bool inside)
{
    geoPoint2_t s2;
    geoPoint2_t e2;
    geoPoint2_t c2;
    geoPoint2_t i1;
    geoPoint2_t i2;
    geoPoint2_t chosen;
    geoPoint3_t dir;
    geoPoint3_t hit;
    geoPoint3_t cap;
    int64_t distToHit = INT64_MAX;
    int64_t dist1;
    int64_t dist2;
    int64_t dz = (int64_t)startPos->z - endPos->z;

    s2.x = startPos->x;
    s2.y = startPos->y;
    e2.x = endPos->x;
    e2.y = endPos->y;
    c2.x = circleCenter->x;
    c2.y = circleCenter->y;
    if (!geoCalcLineCircleIntersection(&i1, &i2, &s2, &e2, &c2, radius)) {
        return false;
    }
    chosen = (geoDist2(&s2, &i1) < geoDist2(&s2, &i2)) ? i1 : i2;
    hit.x = chosen.x;
    hit.y = chosen.y;
    hit.z = 0;
    dist1 = geoDist2(&chosen, &e2);
    dist2 = geoDist2(&s2, &e2);
    if (dist1 > 0 && dist1 < dist2 && height != 0) {
        int64_t zHit = (int64_t)endPos->z + mulDivI64(dz, dist1, dist2);
        int64_t zTop = (int64_t)circleCenter->z + height;
        bool withinHeight = (zHit > circleCenter->z && zHit < zTop) ||
                            (zHit < circleCenter->z && zHit > zTop);
        if (withinHeight && zHit >= INT32_MIN && zHit <= INT32_MAX) {
            hit.z = (int32_t)zHit;
            if (isInFront(startPos, &hit, endPos)) {
                distToHit = geoDist3(startPos, &hit);
            }
        }
    }
    dir.x = startPos->x - endPos->x;
    dir.y = startPos->y - endPos->y;
    dir.z = startPos->z - endPos->z;
    if (startPos->z < circleCenter->z || (inside && circleCenter->z != 0)) {
        if (capHit(&cap, startPos, endPos, &dir, circleCenter, radius, false,
                   0)) {
            int64_t d = geoDist3(startPos, &cap);
            if (d < distToHit) {
                distToHit = d;
                hit = cap;
            }
        }
    }
    if (startPos->z > circleCenter->z + height || inside) {
        if (capHit(&cap, startPos, endPos, &dir, circleCenter, radius, true,
                   height)) {
            int64_t d = geoDist3(startPos, &cap);
            if (d < distToHit) {
                distToHit = d;
                hit = cap;
            }
        }
    }
    if (distToHit == INT64_MAX) {
        return false;
    }
    *distance = satI32(distToHit);
    *intersection = hit;
    return true;
}

bool geoCalcLine3dPolygonIntersection(geoPoint3_t *intersection,
                                      int32_t *distance,
                                      const geoPoint3_t *startPos,
                                      const geoPoint3_t *endPos,
                                      const geoPoint2_t *vertices,
                                      uint8_t numVertices, int32_t minHeight,
                                      int32_t maxHeight, bool isInclusiveZone)
{
    geoPoint3_t dir;
    geoPoint3_t hit;
    geoPoint3_t cap;
    const geoPoint2_t *prev;
    int64_t distToHit = INT64_MAX;
    uint8_t i;

    if (numVertices == 0) {
        return false;
    }
    dir.x = startPos->x - endPos->x;
    dir.y = startPos->y - endPos->y;
    dir.z = startPos->z - endPos->z;
    prev = &vertices[numVertices - 1];
    for (i = 0; i < numVertices; i++) {
        const geoPoint2_t *current = &vertices[i];
        geoPoint3_t p1;
        geoPoint3_t p2;
        geoPoint3_t p3;
        geoPoint3_t p4;
        geoPoint3_t wall;

        p1.x = prev->x;
        p1.y = prev->y;
        p1.z = minHeight;
        p2.x = prev->x;
        p2.y = prev->y;
        p2.z = maxHeight;
        p3.x = current->x;
        p3.y = current->y;
        p3.z = minHeight;
        p4.x = current->x;
        p4.y = current->y;
        p4.z = maxHeight;
        if ((geoCalcLineTriangleIntersection(&wall, startPos, &dir, &p1, &p2,
                                             &p3) ||
             geoCalcLineTriangleIntersection(&wall, startPos, &dir, &p3, &p4,
                                             &p2)) &&
            isInFront(startPos, &wall, endPos)) {
            int64_t d = geoDist3(startPos, &wall);
            if (d < distToHit) {
                distToHit = d;
                hit = wall;
            }
        }
        prev = current;
    }
    if (startPos->z < minHeight || (isInclusiveZone && minHeight != 0)) {
        if (geoCalcLinePolygonIntersection(&cap, startPos, endPos, minHeight,
                                           vertices, numVertices) &&
            isInFront(startPos, &cap, endPos)) {
            int64_t d = geoDist3(startPos, &cap);
            if (d < distToHit) {
                distToHit = d;
                hit = cap;
            }
        }
    }
    if (startPos->z > maxHeight || isInclusiveZone) {
        if (geoCalcLinePolygonIntersection(&cap, startPos, endPos, maxHeight,
                                           vertices, numVertices) &&
            isInFront(startPos, &cap, endPos)) {
            int64_t d = geoDist3(startPos, &cap);
            if (d < distToHit) {
                distToHit = d;
                hit = cap;
            }
        }
    }
    if (distToHit == INT64_MAX) {
        return false;
    }
    *distance = satI32(distToHit);
    *intersection = hit;
    return true;
}

void geoGeneratePolygonFromCircle(geoPoint2_t *polygon,
                                  const geoPoint2_t *center, int32_t radius,
                                  uint8_t sides)
{
    uint8_t i;
    uint8_t j;

    if (sides == 0) {
        return;
    }
    for (i = 0, j = sides - 1; i < sides; i++, j--) {
        int32_t angleCdeg = (int32_t)GZ_CDEG_FULL * j / sides;
        rad_t angle;
        int32_t s;
        int32_t c;

        /* cdegToRad() clamps to +-180 deg, so bring the vertex angle into
         * that domain before converting; the circle angle itself is not
         * limited to a half turn. */
        if (angleCdeg > GZ_CDEG_FULL / 2) {
            angleCdeg -= GZ_CDEG_FULL;
        }
        angle = cdegToRad(angleCdeg);
        radSinCosQ30(angle, &s, &c);
        polygon[i].x = satI32((int64_t)center->x + mulQ30I64(radius, c));
        polygon[i].y = satI32((int64_t)center->y + mulQ30I64(radius, s));
    }
}

void geoGenerateOffsetPolygon(geoPoint2_t *verticesNew,
                              const geoPoint2_t *verticesOld,
                              uint8_t numVertices, int32_t offset)
{
    const geoPoint2_t *prev;
    uint8_t i;

    if (numVertices == 0) {
        return;
    }
    prev = &verticesOld[numVertices - 1];
    for (i = 0; i < numVertices; i++) {
        const geoPoint2_t *current = &verticesOld[i];
        const geoPoint2_t *next =
            (i + 1 < numVertices) ? &verticesOld[i + 1] : &verticesOld[0];
        geoPoint2_t pcp1;
        geoPoint2_t pcp2;
        geoPoint2_t pcn1;
        geoPoint2_t pcn2;
        geoPoint2_t intersect;
        int64_t vx;
        int64_t vy;
        int64_t len;
        int64_t ux;
        int64_t uy;
        int64_t vsx;
        int64_t vsy;

        verticesNew[i] = verticesOld[i];

        vx = (int64_t)current->x - prev->x;
        vy = (int64_t)current->y - prev->y;
        len = sqrtRoundI64(vx * vx + vy * vy);
        ux = (len == 0) ? 0 : divFracI64(vx, len, 30, GZ_Q30_ONE);
        uy = (len == 0) ? 0 : divFracI64(vy, len, 30, GZ_Q30_ONE);
        vsx = mulQ30I64(offset, (int32_t)ux);
        vsy = mulQ30I64(offset, (int32_t)uy);
        pcp1.x = satI32((int64_t)prev->x - vsy);
        pcp1.y = satI32((int64_t)prev->y + vsx);
        pcp2.x = satI32((int64_t)current->x - vsy);
        pcp2.y = satI32((int64_t)current->y + vsx);

        vx = (int64_t)next->x - current->x;
        vy = (int64_t)next->y - current->y;
        len = sqrtRoundI64(vx * vx + vy * vy);
        ux = (len == 0) ? 0 : divFracI64(vx, len, 30, GZ_Q30_ONE);
        uy = (len == 0) ? 0 : divFracI64(vy, len, 30, GZ_Q30_ONE);
        vsx = mulQ30I64(offset, (int32_t)ux);
        vsy = mulQ30I64(offset, (int32_t)uy);
        pcn1.x = satI32((int64_t)current->x - vsy);
        pcn1.y = satI32((int64_t)current->y + vsx);
        pcn2.x = satI32((int64_t)next->x - vsy);
        pcn2.y = satI32((int64_t)next->y + vsx);

        if (geoCalcLineLineIntersection(&intersect, &pcp1, &pcp2, &pcn1,
                                        &pcn2, false)) {
            verticesNew[i] = intersect;
        }
        prev = current;
    }
}

uint32_t geoCalcTime(int32_t distance, int32_t speed)
{
    if (speed <= 0 || distance <= 0) {
        return 0;
    }
    return (uint32_t)(distance / speed);
}

int32_t geoCalcBounceCoursePolygon(int32_t courseCdeg,
                                   const geoPoint2_t *pos,
                                   const geoPoint2_t *intersect,
                                   const geoPoint2_t *p1,
                                   const geoPoint2_t *p2)
{
    int32_t anglep1 = geoAngleCdegFrom3Points(p1, pos, intersect);
    int32_t anglep2 = geoAngleCdegFrom3Points(p2, pos, intersect);
    int32_t newCourse;

    if (anglep1 < anglep2) {
        newCourse = geoIsPointRightFromLine(pos, intersect, p1)
                        ? courseCdeg - 2 * anglep1
                        : courseCdeg + 2 * anglep1;
    } else {
        newCourse = geoIsPointRightFromLine(pos, intersect, p2)
                        ? courseCdeg - 2 * anglep2
                        : courseCdeg + 2 * anglep2;
    }
    return geoWrapCdeg(newCourse);
}

int32_t geoCalcBounceCourseCircle(int32_t courseCdeg,
                                  const geoPoint2_t *pos,
                                  const geoPoint2_t *intersect,
                                  const geoPoint2_t *mid)
{
    int32_t angle = geoAngleCdegFrom3Points(mid, pos, intersect);
    int32_t newCourse;

    if (geoIsPointRightFromLine(pos, mid, intersect)) {
        newCourse = courseCdeg + 2 * (angle - 9000);
    } else {
        newCourse = courseCdeg - 2 * (angle - 9000);
    }
    return geoWrapCdeg(newCourse);
}
