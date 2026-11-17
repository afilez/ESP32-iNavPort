/* SPDX-License-Identifier: GPL-3.0 */

/*
 * Geozone geometry, integer domain.
 *
 * Ported from iNav 8.0.0 (official tag reference
 * third_party/inav-8.0.0) src/main/navigation/navigation_geozone.c:
 *
 *   278-728   isPointInCircle .. calcLine3dPolygonIntersection
 *   829-836   calcTime  (the official block starts the "831" range; the
 *             function body crosses the plan's 831 boundary)
 *   838-1016  calcPreviewPoint .. isPointDirectReachable, restricted to the
 *             pure helpers: calcBouceCoursePolygon, calcBouceCourseCircle.
 *             calcPreviewPoint, calcIntersectionForZone,
 *             findNearestIntersectionZone and isPointDirectReachable depend
 *             on runtime zone/position state and stay in nav/geozone.c (G4).
 *
 * The runtime helpers at official 730-828 (isNonGeozoneModeFromBoxInput,
 * isPointOnBorder, isInZoneAltitudeRange, isInGeozone,
 * isPointInAnyOtherZone, getZonesForPos, getCurrentZones, geoZoneRTComp)
 * are G4's.  The two pure pieces that G4 needs (point-on-border and the
 * altitude-range test) are provided here as geoIsPointOnBorder() and
 * geoIsInAltitudeRange(); G4 keeps the zone-selection loop itself.
 *
 * Representation:
 *
 *   | Quantity                | Type                              | Unit |
 *   |-------------------------|-----------------------------------|------|
 *   | local x/y               | int32_t                           | cm (east/north as the caller orders them) |
 *   | local z                 | int32_t                           | cm, positive up (position_t.altMm / 100) |
 *   | vertex lat/lon          | int32_t                           | official raw units (iNav lat/lon 1e7 degrees); converted to local cm before geometry |
 *   | distances               | int32_t / int64_t intermediates   | cm |
 *   | angles / ratios         | q16_t                             | Q16.16 |
 *   | product of two coords   | int64_t                           | overflow-safe; never store a >32767 cm coordinate in q16_t |
 *
 * Numeric strategy (int32/int64 only: no 128-bit integer, no IEEE-754
 * arithmetic, no math-library calls):
 *   - squared distances are int64_t and roots use sqrtI64() plus a
 *     neighbouring-square comparison for round-to-nearest;
 *   - every two-factor product of coordinate differences (|diff| <= 2e6)
 *     stays in int64_t, worst case 4e12; differed cross products are
 *     therefore exact in int64_t (no shift, no error);
 *   - three-factor products do not exist as such: line/plane and
 *     Möller-Trumbore dot products multiply an exact cross product
 *     (<= 2^43) by a coordinate difference (<= 2e6 = 2^21).  Every cross
 *     product that enters a dot is first shifted right by a common amount
 *     so its largest component is <= 2^20; each dot term is then
 *     <= 2e6 * 2^20 = 2^41 and a three-term sum stays below 2^43.  The
 *     shift is at most 23 bits on an 8e12 component, i.e. a relative error
 *     <= 2^-20 (<= 1 cm on a 1e6 cm span).  Ratios of two dots that share
 *     the same shift are exact up to that rounding.  Where a value is
 *     already small (plain coordinate cross products) no shift is applied;
 *   - a*b/c is evaluated by mulDivI64(): exact long division on 64-bit
 *     magnitudes (split b at 16 bits), no 128-bit temporary, valid for
 *     |b| <= 2^43, which covers every cross/dot product used here;
 *   - Q30/Q15 ratios use divFracI64(): an integer part plus `bits` binary
 *     fraction steps on the remainder, so (num << 30) is never formed and
 *     the result saturates instead of wrapping;
 *   - radAtan2() needs +-1 normalised q15 inputs; acos(x) is evaluated as
 *     atan2(sqrt(1 - x^2), x) from a Q30 cosine, so no math-library acos
 *     is needed;
 *   - q16_t (rad_t) is used for angles only;
 *   - sin/cos come from radSinCosQ30() so a 1e6 cm radius keeps sub-cm
 *     accuracy (a q15 sine would quantise to ~30 cm at that radius).
 *
 * Semantic restructurings, all covered by the reference oracle under
 * test/spec/mocks:
 *   - the integer solvers reject the cases the official code would divide
 *     by zero on (line-plane p3 == 0, zero plane normal, line-line
 *     determinant 0, line-circle degenerate direction) instead of producing
 *     inf/NaN;
 *   - official calcLineCircleIntersection uses a slope that is undefined
 *     for a vertical line; this port uses the equivalent parametric
 *     projection (closest point on the line, then one square root), which
 *     needs no slope and so intersects a vertical line exactly (a strict
 *     superset of the official defined domain);
 *   - geoGenerateOffsetPolygon() seeds every output vertex with the old
 *     vertex before overwriting it, because the official code leaves the
 *     output uninitialised when the offset corner lines are parallel;
 *   - degenerate vertex counts (< 3) return false instead of reading
 *     vertices[-1];
 *   - a negative or zero circle radius never contains a point.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "math/fixed.h"
#include "nav/geozone.h"

typedef struct geoPoint2_s {
    int32_t x;
    int32_t y;
} geoPoint2_t;

typedef struct geoPoint3_s {
    int32_t x;
    int32_t y;
    int32_t z;
} geoPoint3_t;

/* Plane normal / cross-product carrier: the cross product of two coordinate
 * differences can exceed int32 (e.g. 2e6 * 2e6 = 4e12), so normals are
 * int64. */
typedef struct geoVec3l_s {
    int64_t x;
    int64_t y;
    int64_t z;
} geoVec3l_t;

/* Squared and plain distances, cm.  The plain forms round the root to the
 * nearest integer, matching the roundf() official isPointOnLine2/3 rely on. */
int64_t geoDist2Sq(const geoPoint2_t *a, const geoPoint2_t *b);
int64_t geoDist3Sq(const geoPoint3_t *a, const geoPoint3_t *b);
int32_t geoDist2(const geoPoint2_t *a, const geoPoint2_t *b);
int32_t geoDist3(const geoPoint3_t *a, const geoPoint3_t *b);

/* Point containment. */
bool geoIsPointInCircle(const geoPoint2_t *point, const geoPoint2_t *center,
                        int32_t radius);
bool geoIsPointInPolygon(const geoPoint2_t *point,
                         const geoPoint2_t *vertices, uint8_t vertexCount);
bool geoIsPointOnLine2(const geoPoint2_t *lineStart,
                       const geoPoint2_t *lineEnd,
                       const geoPoint2_t *linePoint);
bool geoIsPointOnLine3(const geoPoint3_t *lineStart,
                       const geoPoint3_t *lineEnd,
                       const geoPoint3_t *linePoint);
bool geoIsPointOnBorder(const geoPoint3_t *pos, const geoPoint2_t *vertices,
                        uint8_t vertexCount, int32_t minAltitude,
                        int32_t maxAltitude);
bool geoIsInAltitudeRange(int32_t z, int32_t minAltitude,
                          int32_t maxAltitude);
bool geoIsInZone(uint8_t shape, const geoPoint3_t *pos,
                 const geoPoint2_t *vertices, uint8_t vertexCount,
                 int32_t radius, int32_t minAltitude, int32_t maxAltitude,
                 bool ignoreAltitude);

/* 2D helpers. */
bool geoIsPointRightFromLine(const geoPoint2_t *lineStart,
                             const geoPoint2_t *lineEnd,
                             const geoPoint2_t *point);
rad_t geoAngleFromSideLengthRad(int32_t a, int32_t b, int32_t c);
int32_t geoAngleCdegFrom3Points(const geoPoint2_t *a, const geoPoint2_t *b,
                                const geoPoint2_t *c);
void geoCalcPointOnLine(geoPoint2_t *result, const geoPoint2_t *start,
                        const geoPoint2_t *end, int32_t distance);
geoPoint2_t geoCalcNearestPointOnLine(const geoPoint2_t *lineStart,
                                      const geoPoint2_t *lineEnd,
                                      const geoPoint2_t *point);
int32_t geoWrapCdeg(int32_t cdeg);

/* Intersections. */
bool geoCalcLineLineIntersection(geoPoint2_t *intersection,
                                 const geoPoint2_t *line1Start,
                                 const geoPoint2_t *line1End,
                                 const geoPoint2_t *line2Start,
                                 const geoPoint2_t *line2End, bool isSegment);
void geoCalcPlaneNormal(geoVec3l_t *normal, const geoPoint3_t *p1,
                        const geoPoint3_t *p2, const geoPoint3_t *p3);
bool geoCalcLinePlaneIntersection(geoPoint3_t *result,
                                  const geoPoint3_t *lineVector,
                                  const geoPoint3_t *linePoint,
                                  const geoVec3l_t *planeNormal,
                                  const geoPoint3_t *planePoint);
bool geoCalcLineTriangleIntersection(geoPoint3_t *intersection,
                                     const geoPoint3_t *org,
                                     const geoPoint3_t *dir,
                                     const geoPoint3_t *v0,
                                     const geoPoint3_t *v1,
                                     const geoPoint3_t *v2);
bool geoCalcLinePolygonIntersection(geoPoint3_t *intersect,
                                    const geoPoint3_t *pos,
                                    const geoPoint3_t *pos2, int32_t height,
                                    const geoPoint2_t *vertices,
                                    uint8_t vertexCount);
bool geoCalcLineCircleIntersection(geoPoint2_t *intersection1,
                                   geoPoint2_t *intersection2,
                                   const geoPoint2_t *startPos,
                                   const geoPoint2_t *endPos,
                                   const geoPoint2_t *circleCenter,
                                   int32_t radius);
bool geoCalcLineCylinderIntersection(geoPoint3_t *intersection,
                                     int32_t *distance,
                                     const geoPoint3_t *startPos,
                                     const geoPoint3_t *endPos,
                                     const geoPoint3_t *circleCenter,
                                     int32_t radius, int32_t height,
                                     bool inside);
bool geoCalcLine3dPolygonIntersection(geoPoint3_t *intersection,
                                      int32_t *distance,
                                      const geoPoint3_t *startPos,
                                      const geoPoint3_t *endPos,
                                      const geoPoint2_t *vertices,
                                      uint8_t numVertices, int32_t minHeight,
                                      int32_t maxHeight,
                                      bool isInclusiveZone);

/* Polygon construction. */
void geoGeneratePolygonFromCircle(geoPoint2_t *polygon,
                                  const geoPoint2_t *center, int32_t radius,
                                  uint8_t sides);
void geoGenerateOffsetPolygon(geoPoint2_t *verticesNew,
                              const geoPoint2_t *verticesOld,
                              uint8_t numVertices, int32_t offset);

/* Time in seconds for a distance at a speed, both cm and cm/s. */
uint32_t geoCalcTime(int32_t distance, int32_t speed);

/* Bounce courses, centidegrees. */
int32_t geoCalcBounceCoursePolygon(int32_t courseCdeg,
                                   const geoPoint2_t *pos,
                                   const geoPoint2_t *intersect,
                                   const geoPoint2_t *p1,
                                   const geoPoint2_t *p2);
int32_t geoCalcBounceCourseCircle(int32_t courseCdeg,
                                  const geoPoint2_t *pos,
                                  const geoPoint2_t *intersect,
                                  const geoPoint2_t *mid);
