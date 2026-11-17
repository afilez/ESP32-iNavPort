/* SPDX-License-Identifier: GPL-3.0 */

/*
 * Geozone floating-point oracle.
 *
 * Test-only.  This file and geozone_float_ref.c must never be linked into
 * firmware: they carry the official iNav 8.0.0 formulas in IEEE-754 binary64
 * so the integer flight implementation (nav/geozone_math.c) can be compared
 * against a reference that never saturates.  The formulas are written
 * independently from the integer port: they use the geometric definitions
 * (law of cosines, parametric line equations, Moller-Trumbore, ray casting)
 * rather than the integer algebra.
 *
 * Units follow the integer API: x/y/z in cm, angles in radians (Q16.16 in
 * the implementation) or centidegrees, distances in cm.
 *
 * The public entry points mirror the nav/geozone_math.h API one-for-one so a
 * test can call the same scenario through both implementations.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "nav/geozone_math.h"

typedef struct geozoneRefVec2_s {
    double x;
    double y;
} geozoneRefVec2_t;

typedef struct geozoneRefVec3_s {
    double x;
    double y;
    double z;
} geozoneRefVec3_t;

/* Distances.  The squared forms return the exact real value; the plain forms
 * return the Euclidean root (the integer side rounds it to the nearest cm). */
double geozoneRefDist2Sq(const geoPoint2_t *a, const geoPoint2_t *b);
double geozoneRefDist3Sq(const geoPoint3_t *a, const geoPoint3_t *b);
double geozoneRefDist2(const geoPoint2_t *a, const geoPoint2_t *b);
double geozoneRefDist3(const geoPoint3_t *a, const geoPoint3_t *b);

/* Point containment. */
bool geozoneRefIsPointInCircle(const geoPoint2_t *point,
                               const geoPoint2_t *center, int32_t radius);
bool geozoneRefIsPointInPolygon(const geoPoint2_t *point,
                                const geoPoint2_t *vertices,
                                uint8_t vertexCount);
bool geozoneRefIsPointOnLine2(const geoPoint2_t *lineStart,
                              const geoPoint2_t *lineEnd,
                              const geoPoint2_t *linePoint);
bool geozoneRefIsPointOnLine3(const geoPoint3_t *lineStart,
                              const geoPoint3_t *lineEnd,
                              const geoPoint3_t *linePoint);
bool geozoneRefIsInAltitudeRange(int32_t z, int32_t minAltitude,
                                 int32_t maxAltitude);

/* 2D helpers. */
bool geozoneRefIsPointRightFromLine(const geoPoint2_t *lineStart,
                                    const geoPoint2_t *lineEnd,
                                    const geoPoint2_t *point);
double geozoneRefAngleRadFromSideLength(int32_t a, int32_t b, int32_t c);
double geozoneRefAngleCdegFrom3Points(const geoPoint2_t *a,
                                      const geoPoint2_t *b,
                                      const geoPoint2_t *c);
geozoneRefVec2_t geozoneRefPointOnLine(const geoPoint2_t *start,
                                       const geoPoint2_t *end,
                                       int32_t distance);
geozoneRefVec2_t geozoneRefNearestPointOnLine(const geoPoint2_t *lineStart,
                                              const geoPoint2_t *lineEnd,
                                              const geoPoint2_t *point);
int32_t geozoneRefWrapCdeg(int32_t cdeg);

/* Intersections. */
bool geozoneRefLineLineIntersection(geozoneRefVec2_t *intersection,
                                    const geoPoint2_t *line1Start,
                                    const geoPoint2_t *line1End,
                                    const geoPoint2_t *line2Start,
                                    const geoPoint2_t *line2End,
                                    bool isSegment);
geozoneRefVec3_t geozoneRefPlaneNormal(const geoPoint3_t *p1,
                                       const geoPoint3_t *p2,
                                       const geoPoint3_t *p3);
bool geozoneRefLinePlaneIntersection(geozoneRefVec3_t *result,
                                     const geoPoint3_t *lineVector,
                                     const geoPoint3_t *linePoint,
                                     const geoVec3l_t *planeNormal,
                                     const geoPoint3_t *planePoint);
bool geozoneRefLineTriangleIntersection(geozoneRefVec3_t *intersection,
                                        const geoPoint3_t *org,
                                        const geoPoint3_t *dir,
                                        const geoPoint3_t *v0,
                                        const geoPoint3_t *v1,
                                        const geoPoint3_t *v2);
bool geozoneRefLinePolygonIntersection(geozoneRefVec3_t *intersect,
                                       const geoPoint3_t *pos,
                                       const geoPoint3_t *pos2,
                                       int32_t height,
                                       const geoPoint2_t *vertices,
                                       uint8_t vertexCount);
bool geozoneRefLineCircleIntersection(geozoneRefVec2_t *intersection1,
                                      geozoneRefVec2_t *intersection2,
                                      const geoPoint2_t *startPos,
                                      const geoPoint2_t *endPos,
                                      const geoPoint2_t *circleCenter,
                                      int32_t radius);
bool geozoneRefLineCylinderIntersection(geozoneRefVec3_t *intersection,
                                        double *distance,
                                        const geoPoint3_t *startPos,
                                        const geoPoint3_t *endPos,
                                        const geoPoint3_t *circleCenter,
                                        int32_t radius, int32_t height,
                                        bool inside);
bool geozoneRefLine3dPolygonIntersection(geozoneRefVec3_t *intersection,
                                         double *distance,
                                         const geoPoint3_t *startPos,
                                         const geoPoint3_t *endPos,
                                         const geoPoint2_t *vertices,
                                         uint8_t numVertices,
                                         int32_t minHeight, int32_t maxHeight,
                                         bool isInclusiveZone);

/* Polygon construction. */
void geozoneRefGeneratePolygonFromCircle(geozoneRefVec2_t *polygon,
                                         const geoPoint2_t *center,
                                         int32_t radius, uint8_t sides);
void geozoneRefGenerateOffsetPolygon(geozoneRefVec2_t *verticesNew,
                                     const geoPoint2_t *verticesOld,
                                     uint8_t numVertices, int32_t offset);

/* Time in seconds, double answer. */
double geozoneRefCalcTime(int32_t distance, int32_t speed);

/* Bounce courses, centidegrees, wrapped to [0, 36000). */
double geozoneRefBounceCoursePolygon(int32_t courseCdeg,
                                     const geoPoint2_t *pos,
                                     const geoPoint2_t *intersect,
                                     const geoPoint2_t *p1,
                                     const geoPoint2_t *p2);
double geozoneRefBounceCourseCircle(int32_t courseCdeg,
                                    const geoPoint2_t *pos,
                                    const geoPoint2_t *intersect,
                                    const geoPoint2_t *mid);
