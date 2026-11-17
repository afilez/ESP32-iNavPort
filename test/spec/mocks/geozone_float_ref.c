/* SPDX-License-Identifier: GPL-3.0 */

/*
 * Geozone floating-point oracle implementation (test only).
 *
 * Independent double-precision reference: every function below is derived
 * from the geometric definition, not from the integer expressions in
 * nav/geozone_math.c.  See geozone_float_ref.h for the contract.
 */
#include "geozone_float_ref.h"

#include <math.h>

#define GZ_REF_PI 3.14159265358979323846
#define GZ_REF_CDEG_FULL 36000.0

static double sq(double v)
{
    return v * v;
}

static geozoneRefVec2_t vec2(double x, double y)
{
    geozoneRefVec2_t v = {x, y};
    return v;
}

static geozoneRefVec3_t vec3(double x, double y, double z)
{
    geozoneRefVec3_t v = {x, y, z};
    return v;
}

static geozoneRefVec2_t point2(const geoPoint2_t *p)
{
    return vec2((double)p->x, (double)p->y);
}

static geozoneRefVec2_t flat3(const geoPoint3_t *p)
{
    return vec2((double)p->x, (double)p->y);
}

static geozoneRefVec3_t point3(const geoPoint3_t *p)
{
    return vec3((double)p->x, (double)p->y, (double)p->z);
}

static geozoneRefVec2_t sub2(geozoneRefVec2_t a, geozoneRefVec2_t b)
{
    return vec2(a.x - b.x, a.y - b.y);
}

static geozoneRefVec3_t sub3(geozoneRefVec3_t a, geozoneRefVec3_t b)
{
    return vec3(a.x - b.x, a.y - b.y, a.z - b.z);
}

static double dot2(geozoneRefVec2_t a, geozoneRefVec2_t b)
{
    return a.x * b.x + a.y * b.y;
}

static double dot3(geozoneRefVec3_t a, geozoneRefVec3_t b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

static geozoneRefVec3_t cross3(geozoneRefVec3_t a, geozoneRefVec3_t b)
{
    return vec3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z,
                a.x * b.y - a.y * b.x);
}

static double norm2(geozoneRefVec2_t v)
{
    return sqrt(v.x * v.x + v.y * v.y);
}

static bool isInFront(const geoPoint3_t *pos, const geozoneRefVec3_t *point,
                      const geoPoint3_t *ref)
{
    geozoneRefVec3_t refDir = sub3(point3(pos), point3(ref));
    geozoneRefVec3_t dir = sub3(*point, point3(pos));
    return dot3(refDir, dir) < 0.0;
}

double geozoneRefDist2Sq(const geoPoint2_t *a, const geoPoint2_t *b)
{
    double dx = (double)a->x - b->x;
    double dy = (double)a->y - b->y;
    return dx * dx + dy * dy;
}

double geozoneRefDist3Sq(const geoPoint3_t *a, const geoPoint3_t *b)
{
    double dx = (double)a->x - b->x;
    double dy = (double)a->y - b->y;
    double dz = (double)a->z - b->z;
    return dx * dx + dy * dy + dz * dz;
}

double geozoneRefDist2(const geoPoint2_t *a, const geoPoint2_t *b)
{
    return sqrt(geozoneRefDist2Sq(a, b));
}

double geozoneRefDist3(const geoPoint3_t *a, const geoPoint3_t *b)
{
    return sqrt(geozoneRefDist3Sq(a, b));
}

bool geozoneRefIsPointInCircle(const geoPoint2_t *point,
                               const geoPoint2_t *center, int32_t radius)
{
    if (radius <= 0) {
        return false;
    }
    return geozoneRefDist2(point, center) < (double)radius;
}

static bool pointInPolygonD(double px, double py,
                            const geoPoint2_t *vertices, uint8_t vertexCount)
{
    bool inside = false;
    uint8_t i;
    uint8_t j;

    if (vertexCount < 3) {
        return false;
    }
    for (i = 0, j = (uint8_t)(vertexCount - 1); i < vertexCount; j = i++) {
        double xi = (double)vertices[i].x;
        double yi = (double)vertices[i].y;
        double xj = (double)vertices[j].x;
        double yj = (double)vertices[j].y;
        bool spans = ((yi > py) != (yj > py));
        double crossX = xj + (py - yi) * (xi - xj) / (yi - yj);
        if (spans && px < crossX) {
            inside = !inside;
        }
    }
    return inside;
}

bool geozoneRefIsPointInPolygon(const geoPoint2_t *point,
                                const geoPoint2_t *vertices,
                                uint8_t vertexCount)
{
    return pointInPolygonD((double)point->x, (double)point->y, vertices,
                           vertexCount);
}

bool geozoneRefIsPointOnLine2(const geoPoint2_t *lineStart,
                              const geoPoint2_t *lineEnd,
                              const geoPoint2_t *linePoint)
{
    double a = geozoneRefDist2(linePoint, lineStart);
    double b = geozoneRefDist2(linePoint, lineEnd);
    double c = geozoneRefDist2(lineStart, lineEnd);
    return fabs(a + b - c) <= 1e-6 * (1.0 + c);
}

bool geozoneRefIsPointOnLine3(const geoPoint3_t *lineStart,
                              const geoPoint3_t *lineEnd,
                              const geoPoint3_t *linePoint)
{
    double a = geozoneRefDist3(linePoint, lineStart);
    double b = geozoneRefDist3(linePoint, lineEnd);
    double c = geozoneRefDist3(lineStart, lineEnd);
    return fabs(a + b - c) <= 1e-6 * (1.0 + c);
}

bool geozoneRefIsInAltitudeRange(int32_t z, int32_t minAltitude,
                                 int32_t maxAltitude)
{
    return (z >= minAltitude || minAltitude == 0) && z <= maxAltitude;
}

bool geozoneRefIsPointRightFromLine(const geoPoint2_t *lineStart,
                                    const geoPoint2_t *lineEnd,
                                    const geoPoint2_t *point)
{
    return ((double)lineEnd->x - lineStart->x) *
                   ((double)point->y - lineStart->y) -
               ((double)lineEnd->y - lineStart->y) *
                   ((double)point->x - lineStart->x) >
           0.0;
}

double geozoneRefAngleRadFromSideLength(int32_t a, int32_t b, int32_t c)
{
    double aa = (double)a * a;
    double bb = (double)b * b;
    double cc = (double)c * c;
    double cosAngle;
    double den = 2.0 * (double)b * c;

    if (b == 0 || c == 0) {
        return 0.0;
    }
    cosAngle = (bb + cc - aa) / den;
    if (cosAngle > 1.0) {
        cosAngle = 1.0;
    } else if (cosAngle < -1.0) {
        cosAngle = -1.0;
    }
    return acos(cosAngle);
}

double geozoneRefAngleCdegFrom3Points(const geoPoint2_t *a,
                                      const geoPoint2_t *b,
                                      const geoPoint2_t *c)
{
    geozoneRefVec2_t u = sub2(point2(a), point2(c));
    geozoneRefVec2_t v = sub2(point2(b), point2(c));
    double cross = fabs(u.x * v.y - u.y * v.x);

    if ((u.x == 0.0 && u.y == 0.0) || (v.x == 0.0 && v.y == 0.0)) {
        return 0.0;
    }
    return atan2(cross, dot2(u, v)) * (180.0 / GZ_REF_PI) * 100.0;
}

geozoneRefVec2_t geozoneRefPointOnLine(const geoPoint2_t *start,
                                       const geoPoint2_t *end,
                                       int32_t distance)
{
    geozoneRefVec2_t s = point2(start);
    geozoneRefVec2_t dir = sub2(point2(end), s);
    double len = norm2(dir);

    if (len == 0.0) {
        return s;
    }
    return vec2(s.x + dir.x * (double)distance / len,
                s.y + dir.y * (double)distance / len);
}

geozoneRefVec2_t geozoneRefNearestPointOnLine(const geoPoint2_t *lineStart,
                                              const geoPoint2_t *lineEnd,
                                              const geoPoint2_t *point)
{
    geozoneRefVec2_t s = point2(lineStart);
    geozoneRefVec2_t e = point2(lineEnd);
    geozoneRefVec2_t ab = sub2(e, s);
    double mag = dot2(ab, ab);
    double t;

    if (mag == 0.0) {
        return s;
    }
    t = dot2(sub2(point2(point), s), ab) / mag;
    if (t <= 0.0) {
        return s;
    }
    if (t >= 1.0) {
        return e;
    }
    return vec2(s.x + t * ab.x, s.y + t * ab.y);
}

int32_t geozoneRefWrapCdeg(int32_t cdeg)
{
    int32_t r = cdeg % (int32_t)GZ_REF_CDEG_FULL;
    if (r < 0) {
        r += (int32_t)GZ_REF_CDEG_FULL;
    }
    return r;
}

bool geozoneRefLineLineIntersection(geozoneRefVec2_t *intersection,
                                    const geoPoint2_t *line1Start,
                                    const geoPoint2_t *line1End,
                                    const geoPoint2_t *line2Start,
                                    const geoPoint2_t *line2End,
                                    bool isSegment)
{
    double s1 = (double)line1End->x - line1Start->x;
    double t1 = -((double)line2End->x - line2Start->x);
    double r1 = (double)line2Start->x - line1Start->x;
    double s2 = (double)line1End->y - line1Start->y;
    double t2 = -((double)line2End->y - line2Start->y);
    double r2 = (double)line2Start->y - line1Start->y;
    double det = s1 * t2 - t1 * s2;
    double s0;
    double t0;

    if (det == 0.0) {
        return false;
    }
    s0 = (r1 * t2 - t1 * r2) / det;
    t0 = (s1 * r2 - r1 * s2) / det;
    if (s0 == 0.0 && t0 == 0.0) {
        return false;
    }
    if (isSegment && (s0 <= 0.0 || s0 >= 1.0 || t0 <= 0.0 || t0 >= 1.0)) {
        return false;
    }
    *intersection = vec2((double)line1Start->x + s0 * s1,
                         (double)line1Start->y + s0 * s2);
    return true;
}

geozoneRefVec3_t geozoneRefPlaneNormal(const geoPoint3_t *p1,
                                       const geoPoint3_t *p2,
                                       const geoPoint3_t *p3)
{
    return cross3(sub3(point3(p2), point3(p1)), sub3(point3(p3), point3(p1)));
}

static bool planeHit(geozoneRefVec3_t *result,
                     const geozoneRefVec3_t *lineVector,
                     const geozoneRefVec3_t *linePoint,
                     const geozoneRefVec3_t *planeNormal,
                     const geozoneRefVec3_t *planePoint)
{
    geozoneRefVec3_t diff = sub3(*linePoint, *planePoint);
    double p2;
    double p3;
    double t;

    if (planeNormal->x == 0.0 && planeNormal->y == 0.0 &&
        planeNormal->z == 0.0) {
        return false;
    }
    p2 = dot3(diff, *planeNormal);
    p3 = dot3(*lineVector, *planeNormal);
    if (p3 == 0.0) {
        return false;
    }
    t = -p2 / p3;
    *result = vec3(linePoint->x + lineVector->x * t,
                   linePoint->y + lineVector->y * t,
                   linePoint->z + lineVector->z * t);
    return true;
}

bool geozoneRefLinePlaneIntersection(geozoneRefVec3_t *result,
                                     const geoPoint3_t *lineVector,
                                     const geoPoint3_t *linePoint,
                                     const geoVec3l_t *planeNormal,
                                     const geoPoint3_t *planePoint)
{
    geozoneRefVec3_t n = vec3((double)planeNormal->x, (double)planeNormal->y,
                              (double)planeNormal->z);
    return planeHit(result, &(geozoneRefVec3_t){.x = lineVector->x,
                                                .y = lineVector->y,
                                                .z = lineVector->z},
                    &(geozoneRefVec3_t){.x = linePoint->x,
                                        .y = linePoint->y,
                                        .z = linePoint->z},
                    &n,
                    &(geozoneRefVec3_t){.x = planePoint->x,
                                        .y = planePoint->y,
                                        .z = planePoint->z});
}

bool geozoneRefLineTriangleIntersection(geozoneRefVec3_t *intersection,
                                        const geoPoint3_t *org,
                                        const geoPoint3_t *dir,
                                        const geoPoint3_t *v0,
                                        const geoPoint3_t *v1,
                                        const geoPoint3_t *v2)
{
    geozoneRefVec3_t dirv = point3(dir);
    geozoneRefVec3_t o = point3(org);
    geozoneRefVec3_t v0v1 = sub3(point3(v1), point3(v0));
    geozoneRefVec3_t v0v2 = sub3(point3(v2), point3(v0));
    geozoneRefVec3_t tvec = sub3(o, point3(v0));
    geozoneRefVec3_t pvec = cross3(dirv, v0v2);
    geozoneRefVec3_t quvec;
    double det;
    double u;
    double v;
    double t;

    det = dot3(v0v1, pvec);
    if (det == 0.0) {
        return false;
    }
    u = dot3(tvec, pvec) / det;
    if (u < 0.0 || u > 1.0) {
        return false;
    }
    quvec = cross3(tvec, v0v1);
    v = dot3(dirv, quvec) / det;
    if (v < 0.0 || u + v > 1.0) {
        return false;
    }
    t = dot3(v0v2, quvec) / det;
    *intersection = vec3(o.x + dirv.x * t, o.y + dirv.y * t, o.z + dirv.z * t);
    return true;
}

bool geozoneRefLinePolygonIntersection(geozoneRefVec3_t *intersect,
                                       const geoPoint3_t *pos,
                                       const geoPoint3_t *pos2,
                                       int32_t height,
                                       const geoPoint2_t *vertices,
                                       uint8_t vertexCount)
{
    geoPoint3_t p1;
    geoPoint3_t p2;
    geoPoint3_t p3;
    geozoneRefVec3_t normal;
    geozoneRefVec3_t tmp;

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
    normal = geozoneRefPlaneNormal(&p1, &p2, &p3);
    if (!planeHit(&tmp, &(geozoneRefVec3_t){.x = pos->x - pos2->x,
                                            .y = pos->y - pos2->y,
                                            .z = pos->z - pos2->z},
                  &(geozoneRefVec3_t){.x = pos2->x,
                                      .y = pos2->y,
                                      .z = pos2->z},
                  &normal,
                  &(geozoneRefVec3_t){.x = p1.x, .y = p1.y, .z = p1.z})) {
        return false;
    }
    if (!pointInPolygonD(tmp.x, tmp.y, vertices, vertexCount)) {
        return false;
    }
    *intersect = tmp;
    return true;
}

bool geozoneRefLineCircleIntersection(geozoneRefVec2_t *intersection1,
                                      geozoneRefVec2_t *intersection2,
                                      const geoPoint2_t *startPos,
                                      const geoPoint2_t *endPos,
                                      const geoPoint2_t *circleCenter,
                                      int32_t radius)
{
    geozoneRefVec2_t s = point2(startPos);
    geozoneRefVec2_t dir = sub2(point2(endPos), s);
    geozoneRefVec2_t center = point2(circleCenter);
    geozoneRefVec2_t offset;
    double len = norm2(dir);
    double ux;
    double uy;
    double b;
    double c;
    double disc;
    double root;
    double t1;
    double t2;

    if (len == 0.0 || radius <= 0) {
        return false;
    }
    ux = dir.x / len;
    uy = dir.y / len;
    offset = sub2(s, center);
    b = 2.0 * (offset.x * ux + offset.y * uy);
    c = offset.x * offset.x + offset.y * offset.y - sq((double)radius);
    disc = b * b - 4.0 * c;
    if (disc <= 0.0) {
        return false;
    }
    root = sqrt(disc);
    t1 = (-b + root) / 2.0;
    t2 = (-b - root) / 2.0;
    *intersection1 = vec2(s.x + t1 * ux, s.y + t1 * uy);
    *intersection2 = vec2(s.x + t2 * ux, s.y + t2 * uy);
    return true;
}

static bool capHit(geozoneRefVec3_t *cap, const geoPoint3_t *startPos,
                   const geoPoint3_t *endPos, const geozoneRefVec3_t *dir,
                   const geoPoint3_t *center, int32_t radius, bool top,
                   int32_t height)
{
    geoPoint3_t p1;
    geoPoint3_t p2;
    geoPoint3_t p3;
    geozoneRefVec3_t normal;

    p3.x = center->x;
    p3.y = center->y;
    p3.z = center->z + height;
    p1.x = center->x + radius;
    p1.y = center->y;
    p1.z = p3.z;
    p2.x = center->x;
    p2.y = center->y + radius;
    p2.z = p3.z;
    normal = geozoneRefPlaneNormal(&p3, &p1, &p2);
    if (!planeHit(cap, dir,
                  &(geozoneRefVec3_t){.x = (top ? startPos : endPos)->x,
                                      .y = (top ? startPos : endPos)->y,
                                      .z = (top ? startPos : endPos)->z},
                  &normal, &(geozoneRefVec3_t){.x = p3.x, .y = p3.y, .z = p3.z})) {
        return false;
    }
    {
        double offX = cap->x - (double)center->x;
        double offY = cap->y - (double)center->y;
        if (!(offX * offX + offY * offY < sq((double)radius))) {
            return false;
        }
    }
    return isInFront(startPos, cap, endPos);
}

bool geozoneRefLineCylinderIntersection(geozoneRefVec3_t *intersection,
                                        double *distance,
                                        const geoPoint3_t *startPos,
                                        const geoPoint3_t *endPos,
                                        const geoPoint3_t *circleCenter,
                                        int32_t radius, int32_t height,
                                        bool inside)
{
    geozoneRefVec2_t start2 = flat3(startPos);
    geozoneRefVec2_t end2 = flat3(endPos);
    geoPoint2_t start2p = {startPos->x, startPos->y};
    geoPoint2_t end2p = {endPos->x, endPos->y};
    geoPoint2_t center2p = {circleCenter->x, circleCenter->y};
    geozoneRefVec2_t i1;
    geozoneRefVec2_t i2;
    geozoneRefVec2_t chosen;
    geozoneRefVec3_t dir = sub3(point3(startPos), point3(endPos));
    geozoneRefVec3_t hit;
    geozoneRefVec3_t cap;
    double distToHit = INFINITY;

    if (!geozoneRefLineCircleIntersection(&i1, &i2, &start2p, &end2p,
                                          &center2p, radius)) {
        return false;
    }
    chosen = norm2(sub2(i1, start2)) < norm2(sub2(i2, start2)) ? i1 : i2;
    hit = vec3(chosen.x, chosen.y, 0.0);

    {
        double dist1 = norm2(sub2(chosen, end2));
        double dist2 = norm2(sub2(start2, end2));
        if (dist1 > 0.0 && dist1 < dist2 && height != 0) {
            double zHit =
                (double)endPos->z +
                ((double)startPos->z - endPos->z) * dist1 / dist2;
            double zTop = (double)circleCenter->z + height;
            bool withinHeight =
                (zHit > circleCenter->z && zHit < zTop) ||
                (zHit < circleCenter->z && zHit > zTop);
            if (withinHeight) {
                hit.z = zHit;
                if (isInFront(startPos, &hit, endPos)) {
                    distToHit = sqrt(sq(hit.x - startPos->x) +
                                     sq(hit.y - startPos->y) +
                                     sq(hit.z - startPos->z));
                }
            }
        }
    }
    if (startPos->z < circleCenter->z ||
        (inside && circleCenter->z != 0)) {
        if (capHit(&cap, startPos, endPos, &dir, circleCenter, radius, false,
                   0)) {
            double d = sqrt(sq(cap.x - startPos->x) +
                            sq(cap.y - startPos->y) +
                            sq(cap.z - startPos->z));
            if (d < distToHit) {
                distToHit = d;
                hit = cap;
            }
        }
    }
    if (startPos->z > circleCenter->z + height || inside) {
        if (capHit(&cap, startPos, endPos, &dir, circleCenter, radius, true,
                   height)) {
            double d = sqrt(sq(cap.x - startPos->x) +
                            sq(cap.y - startPos->y) +
                            sq(cap.z - startPos->z));
            if (d < distToHit) {
                distToHit = d;
                hit = cap;
            }
        }
    }
    if (isinf(distToHit)) {
        return false;
    }
    *distance = distToHit;
    *intersection = hit;
    return true;
}

bool geozoneRefLine3dPolygonIntersection(geozoneRefVec3_t *intersection,
                                         double *distance,
                                         const geoPoint3_t *startPos,
                                         const geoPoint3_t *endPos,
                                         const geoPoint2_t *vertices,
                                         uint8_t numVertices,
                                         int32_t minHeight, int32_t maxHeight,
                                         bool isInclusiveZone)
{
    geoPoint3_t dir = {startPos->x - endPos->x, startPos->y - endPos->y,
                       startPos->z - endPos->z};
    geozoneRefVec3_t hit;
    geozoneRefVec3_t wall;
    geozoneRefVec3_t cap;
    double distToHit = INFINITY;
    uint8_t i;

    if (numVertices == 0) {
        return false;
    }
    for (i = 0; i < numVertices; i++) {
        const geoPoint2_t *prev =
            &vertices[(i == 0) ? (uint8_t)(numVertices - 1) : (uint8_t)(i - 1)];
        const geoPoint2_t *current = &vertices[i];
        geoPoint3_t p1;
        geoPoint3_t p2;
        geoPoint3_t p3;
        geoPoint3_t p4;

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
        if ((geozoneRefLineTriangleIntersection(&wall, startPos, &dir, &p1,
                                                &p2, &p3) ||
             geozoneRefLineTriangleIntersection(&wall, startPos, &dir, &p3,
                                                &p4, &p2)) &&
            isInFront(startPos, &wall, endPos)) {
            double d = sqrt(sq(wall.x - startPos->x) +
                            sq(wall.y - startPos->y) +
                            sq(wall.z - startPos->z));
            if (d < distToHit) {
                distToHit = d;
                hit = wall;
            }
        }
    }
    if (startPos->z < minHeight || (isInclusiveZone && minHeight != 0)) {
        if (geozoneRefLinePolygonIntersection(&cap, startPos, endPos,
                                              minHeight, vertices,
                                              numVertices) &&
            isInFront(startPos, &cap, endPos)) {
            double d = sqrt(sq(cap.x - startPos->x) +
                            sq(cap.y - startPos->y) +
                            sq(cap.z - startPos->z));
            if (d < distToHit) {
                distToHit = d;
                hit = cap;
            }
        }
    }
    if (startPos->z > maxHeight || isInclusiveZone) {
        if (geozoneRefLinePolygonIntersection(&cap, startPos, endPos,
                                              maxHeight, vertices,
                                              numVertices) &&
            isInFront(startPos, &cap, endPos)) {
            double d = sqrt(sq(cap.x - startPos->x) +
                            sq(cap.y - startPos->y) +
                            sq(cap.z - startPos->z));
            if (d < distToHit) {
                distToHit = d;
                hit = cap;
            }
        }
    }
    if (isinf(distToHit)) {
        return false;
    }
    *distance = distToHit;
    *intersection = hit;
    return true;
}

void geozoneRefGeneratePolygonFromCircle(geozoneRefVec2_t *polygon,
                                         const geoPoint2_t *center,
                                         int32_t radius, uint8_t sides)
{
    uint8_t i;

    if (sides == 0) {
        return;
    }
    for (i = 0; i < sides; i++) {
        uint8_t j = (uint8_t)(sides - 1 - i);
        double angle = 2.0 * GZ_REF_PI * (double)j / (double)sides;
        polygon[i] =
            vec2((double)center->x + (double)radius * cos(angle),
                 (double)center->y + (double)radius * sin(angle));
    }
}

void geozoneRefGenerateOffsetPolygon(geozoneRefVec2_t *verticesNew,
                                     const geoPoint2_t *verticesOld,
                                     uint8_t numVertices, int32_t offset)
{
    geozoneRefVec2_t prev;
    uint8_t i;

    if (numVertices == 0) {
        return;
    }
    prev = point2(&verticesOld[numVertices - 1]);
    for (i = 0; i < numVertices; i++) {
        geozoneRefVec2_t current = point2(&verticesOld[i]);
        geozoneRefVec2_t next =
            (i + 1 < numVertices) ? point2(&verticesOld[i + 1])
                                  : point2(&verticesOld[0]);
        geozoneRefVec2_t v = sub2(current, prev);
        geozoneRefVec2_t vn;
        geozoneRefVec2_t vs;
        geozoneRefVec2_t pcp1;
        geozoneRefVec2_t pcp2;
        geozoneRefVec2_t pcn1;
        geozoneRefVec2_t pcn2;
        geozoneRefVec2_t intersect;
        double len = norm2(v);

        verticesNew[i] = current;
        vn = (len == 0.0) ? vec2(0.0, 0.0) : vec2(v.x / len, v.y / len);
        vs = vec2(vn.x * (double)offset, vn.y * (double)offset);
        pcp1 = vec2(prev.x - vs.y, prev.y + vs.x);
        pcp2 = vec2(current.x - vs.y, current.y + vs.x);

        v = sub2(next, current);
        len = norm2(v);
        vn = (len == 0.0) ? vec2(0.0, 0.0) : vec2(v.x / len, v.y / len);
        vs = vec2(vn.x * (double)offset, vn.y * (double)offset);
        pcn1 = vec2(current.x - vs.y, current.y + vs.x);
        pcn2 = vec2(next.x - vs.y, next.y + vs.x);

        {
            geoPoint2_t a;
            geoPoint2_t b;
            geoPoint2_t c;
            geoPoint2_t d;

            a.x = (int32_t)lround(pcp1.x);
            a.y = (int32_t)lround(pcp1.y);
            b.x = (int32_t)lround(pcp2.x);
            b.y = (int32_t)lround(pcp2.y);
            c.x = (int32_t)lround(pcn1.x);
            c.y = (int32_t)lround(pcn1.y);
            d.x = (int32_t)lround(pcn2.x);
            d.y = (int32_t)lround(pcn2.y);
            if (geozoneRefLineLineIntersection(&intersect, &a, &b, &c, &d,
                                               false)) {
                verticesNew[i] = intersect;
            }
        }
        prev = current;
    }
}

double geozoneRefCalcTime(int32_t distance, int32_t speed)
{
    if (speed <= 0 || distance <= 0) {
        return 0.0;
    }
    return (double)(distance / speed);
}

static double wrapCdegDouble(double cdeg)
{
    double r = fmod(cdeg, GZ_REF_CDEG_FULL);
    if (r < 0.0) {
        r += GZ_REF_CDEG_FULL;
    }
    return r;
}

double geozoneRefBounceCoursePolygon(int32_t courseCdeg,
                                     const geoPoint2_t *pos,
                                     const geoPoint2_t *intersect,
                                     const geoPoint2_t *p1,
                                     const geoPoint2_t *p2)
{
    double anglep1 = geozoneRefAngleCdegFrom3Points(p1, pos, intersect);
    double anglep2 = geozoneRefAngleCdegFrom3Points(p2, pos, intersect);
    double newCourse;

    if (anglep1 < anglep2) {
        newCourse = geozoneRefIsPointRightFromLine(pos, intersect, p1)
                        ? (double)courseCdeg - 2.0 * anglep1
                        : (double)courseCdeg + 2.0 * anglep1;
    } else {
        newCourse = geozoneRefIsPointRightFromLine(pos, intersect, p2)
                        ? (double)courseCdeg - 2.0 * anglep2
                        : (double)courseCdeg + 2.0 * anglep2;
    }
    return wrapCdegDouble(newCourse);
}

double geozoneRefBounceCourseCircle(int32_t courseCdeg,
                                    const geoPoint2_t *pos,
                                    const geoPoint2_t *intersect,
                                    const geoPoint2_t *mid)
{
    double angle = geozoneRefAngleCdegFrom3Points(mid, pos, intersect);
    double newCourse;

    if (geozoneRefIsPointRightFromLine(pos, mid, intersect)) {
        newCourse = (double)courseCdeg + 2.0 * (angle - 9000.0);
    } else {
        newCourse = (double)courseCdeg - 2.0 * (angle - 9000.0);
    }
    return wrapCdegDouble(newCourse);
}
