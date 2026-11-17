/* SPDX-License-Identifier: GPL-3.0 */

/*
 * Geozone geometry tests.
 *
 * Each scenario is evaluated twice: once by the integer implementation in
 * nav/geozone_math.c and once by the independent IEEE-754 oracle in
 * mocks/geozone_float_ref.c.  Tolerances are fixed once below and never
 * tuned per case:
 *   horizontal distance  1 cm
 *   angle                0.1 degree (10 cdeg)
 *   intersection point   2 cm
 * Boolean and containment results are compared exactly.
 *
 * The 50000 cm (fence detection default) and 1000000 cm (parameter maximum)
 * cases exercise the sqrtI64()/q30SqrtFromSq() overflow boundary.
 */
#include "unity.h"

#include <math.h>
#include <stdint.h>

#include "geozone_float_ref.h"
#include "nav/geozone_math.h"

static const double kTolDistCm = 1.0;
static const double kTolAngleRad = 0.1 * 3.14159265358979323846 / 180.0;
static const double kTolAngleCdeg = 10.0;
static const double kTolPointCm = 2.0;

void setUp(void)
{
}

void tearDown(void)
{
}

static void assertPoint2(int32_t gotX, int32_t gotY, double wantX, double wantY,
                         double tol)
{
    TEST_ASSERT_DOUBLE_WITHIN(tol, wantX, (double)gotX);
    TEST_ASSERT_DOUBLE_WITHIN(tol, wantY, (double)gotY);
}

static void assertPoint3(int32_t gotX, int32_t gotY, int32_t gotZ, double wantX,
                         double wantY, double wantZ, double tol)
{
    TEST_ASSERT_DOUBLE_WITHIN(tol, wantX, (double)gotX);
    TEST_ASSERT_DOUBLE_WITHIN(tol, wantY, (double)gotY);
    TEST_ASSERT_DOUBLE_WITHIN(tol, wantZ, (double)gotZ);
}

static bool refVec2Near(const geozoneRefVec2_t *p, double x, double y)
{
    return fabs(p->x - x) <= kTolPointCm && fabs(p->y - y) <= kTolPointCm;
}

static double cdegDiff(double a, double b)
{
    double d = fmod(a - b, 36000.0);
    if (d > 18000.0) {
        d -= 36000.0;
    }
    if (d < -18000.0) {
        d += 36000.0;
    }
    return fabs(d);
}

static void test_dist2_sq_matches_exact(void)
{
    geoPoint2_t origin = {0, 0};
    geoPoint2_t p = {3, 4};
    geoPoint2_t bigA = {-1000000, -1000000};
    geoPoint2_t bigB = {1000000, 1000000};

    TEST_ASSERT_EQUAL_INT64(25, geoDist2Sq(&origin, &p));
    TEST_ASSERT_EQUAL_DOUBLE(geozoneRefDist2Sq(&bigA, &bigB),
                             (double)geoDist2Sq(&bigA, &bigB));
    TEST_ASSERT_EQUAL_INT64(8000000000000LL, geoDist2Sq(&bigA, &bigB));
}

static void test_dist3_sq_matches_exact(void)
{
    geoPoint3_t origin = {0, 0, 0};
    geoPoint3_t p = {1, 2, 2};
    geoPoint3_t bigA = {-1000000, -1000000, -1000000};
    geoPoint3_t bigB = {1000000, 1000000, 1000000};

    TEST_ASSERT_EQUAL_INT64(9, geoDist3Sq(&origin, &p));
    TEST_ASSERT_EQUAL_DOUBLE(geozoneRefDist3Sq(&bigA, &bigB),
                             (double)geoDist3Sq(&bigA, &bigB));
    TEST_ASSERT_EQUAL_INT64(12000000000000LL, geoDist3Sq(&bigA, &bigB));
}

static void test_dist2_rounds_and_large(void)
{
    geoPoint2_t origin = {0, 0};
    geoPoint2_t diag = {1, 1};
    geoPoint2_t tri = {3, 4};
    geoPoint2_t maxAxis = {1000000, 0};
    geoPoint2_t maxDiag = {1000000, 1000000};

    TEST_ASSERT_DOUBLE_WITHIN(kTolDistCm, geozoneRefDist2(&origin, &diag),
                              (double)geoDist2(&origin, &diag));
    TEST_ASSERT_EQUAL_INT32(1, geoDist2(&origin, &diag));
    TEST_ASSERT_EQUAL_INT32(5, geoDist2(&origin, &tri));
    TEST_ASSERT_DOUBLE_WITHIN(kTolDistCm, geozoneRefDist2(&origin, &maxAxis),
                              (double)geoDist2(&origin, &maxAxis));
    TEST_ASSERT_DOUBLE_WITHIN(kTolDistCm, geozoneRefDist2(&origin, &maxDiag),
                              (double)geoDist2(&origin, &maxDiag));
}

static void test_dist3_rounds(void)
{
    geoPoint3_t origin = {0, 0, 0};
    geoPoint3_t diag = {1, 1, 1};
    geoPoint3_t tri = {1, 2, 2};
    geoPoint3_t maxDiag = {1000000, 1000000, 1000000};

    TEST_ASSERT_DOUBLE_WITHIN(kTolDistCm, geozoneRefDist3(&origin, &diag),
                              (double)geoDist3(&origin, &diag));
    TEST_ASSERT_EQUAL_INT32(3, geoDist3(&origin, &tri));
    TEST_ASSERT_DOUBLE_WITHIN(kTolDistCm, geozoneRefDist3(&origin, &maxDiag),
                              (double)geoDist3(&origin, &maxDiag));
}

static void test_sqrt_i64_boundaries(void)
{
    TEST_ASSERT_EQUAL_INT32(50000, sqrtI64(2500000000LL));
    TEST_ASSERT_EQUAL_INT32(50000, q30SqrtFromSq(2500000000ULL));
    TEST_ASSERT_EQUAL_INT32(1000000, sqrtI64(1000000000000LL));
    TEST_ASSERT_EQUAL_INT32(1000000, q30SqrtFromSq(1000000000000ULL));
    TEST_ASSERT_EQUAL_INT32(1414213, sqrtI64(2000000000000LL));
    TEST_ASSERT_EQUAL_INT32(INT32_MAX, sqrtI64(INT64_MAX));
    TEST_ASSERT_EQUAL_INT32(INT32_MAX, q30SqrtFromSq((uint64_t)INT64_MAX));
    TEST_ASSERT_EQUAL_INT32(0, sqrtI64(0));
    TEST_ASSERT_EQUAL_INT32(0, q30SqrtFromSq(0));
}

static void test_circle_inside_outside(void)
{
    geoPoint2_t center = {0, 0};
    geoPoint2_t inside = {999, 0};
    geoPoint2_t on = {1000, 0};
    geoPoint2_t outside = {1001, 0};
    geoPoint2_t negInside = {-999, 0};

    TEST_ASSERT_TRUE(geoIsPointInCircle(&inside, &center, 1000));
    TEST_ASSERT_FALSE(geoIsPointInCircle(&on, &center, 1000));
    TEST_ASSERT_FALSE(geoIsPointInCircle(&outside, &center, 1000));
    TEST_ASSERT_TRUE(geoIsPointInCircle(&negInside, &center, 1000));
    TEST_ASSERT_TRUE(geoIsPointInCircle(&center, &center, 1000));
    TEST_ASSERT_EQUAL(geozoneRefIsPointInCircle(&inside, &center, 1000),
                      geoIsPointInCircle(&inside, &center, 1000));
}

static void test_circle_zero_negative_radius(void)
{
    geoPoint2_t center = {0, 0};
    geoPoint2_t point = {0, 0};

    TEST_ASSERT_FALSE(geoIsPointInCircle(&point, &center, 0));
    TEST_ASSERT_FALSE(geoIsPointInCircle(&point, &center, -100));
    TEST_ASSERT_FALSE(geozoneRefIsPointInCircle(&point, &center, 0));
    TEST_ASSERT_FALSE(geozoneRefIsPointInCircle(&point, &center, -100));
}

static void test_circle_large_boundary(void)
{
    geoPoint2_t center = {0, 0};
    geoPoint2_t inside = {999999, 0};
    geoPoint2_t on = {1000000, 0};
    geoPoint2_t outside = {1000001, 0};

    TEST_ASSERT_TRUE(geoIsPointInCircle(&inside, &center, 1000000));
    TEST_ASSERT_FALSE(geoIsPointInCircle(&on, &center, 1000000));
    TEST_ASSERT_FALSE(geoIsPointInCircle(&outside, &center, 1000000));
}

static void test_polygon_inside_outside(void)
{
    geoPoint2_t vertices[4] = {{0, 0}, {1000, 0}, {1000, 1000}, {0, 1000}};
    geoPoint2_t inside = {500, 500};
    geoPoint2_t outsideRight = {1500, 500};
    geoPoint2_t outsideLeft = {-1, 500};
    geoPoint2_t outsideTop = {500, 1500};

    TEST_ASSERT_TRUE(geoIsPointInPolygon(&inside, vertices, 4));
    TEST_ASSERT_FALSE(geoIsPointInPolygon(&outsideRight, vertices, 4));
    TEST_ASSERT_FALSE(geoIsPointInPolygon(&outsideLeft, vertices, 4));
    TEST_ASSERT_FALSE(geoIsPointInPolygon(&outsideTop, vertices, 4));
    TEST_ASSERT_EQUAL(geozoneRefIsPointInPolygon(&inside, vertices, 4),
                      geoIsPointInPolygon(&inside, vertices, 4));
}

static void test_polygon_concave(void)
{
    geoPoint2_t vertices[6] = {{0, 0},   {2000, 0},   {2000, 1000},
                               {1000, 1000}, {1000, 2000}, {0, 2000}};
    geoPoint2_t inside = {500, 1500};
    geoPoint2_t notch = {1500, 1500};
    geoPoint2_t inside2 = {1500, 500};

    TEST_ASSERT_TRUE(geoIsPointInPolygon(&inside, vertices, 6));
    TEST_ASSERT_FALSE(geoIsPointInPolygon(&notch, vertices, 6));
    TEST_ASSERT_TRUE(geoIsPointInPolygon(&inside2, vertices, 6));
    TEST_ASSERT_EQUAL(geozoneRefIsPointInPolygon(&notch, vertices, 6),
                      geoIsPointInPolygon(&notch, vertices, 6));
}

static void test_polygon_degenerate(void)
{
    geoPoint2_t vertices[3] = {{0, 0}, {1000, 0}, {0, 1000}};
    geoPoint2_t point = {100, 100};

    TEST_ASSERT_FALSE(geoIsPointInPolygon(&point, vertices, 0));
    TEST_ASSERT_FALSE(geoIsPointInPolygon(&point, vertices, 1));
    TEST_ASSERT_FALSE(geoIsPointInPolygon(&point, vertices, 2));
    TEST_ASSERT_TRUE(geoIsPointInPolygon(&point, vertices, 3));
}

static void test_polygon_antimeridian_span(void)
{
    geoPoint2_t vertices[4] = {{-1000000, -1000},
                               {1000000, -1000},
                               {1000000, 1000},
                               {-1000000, 1000}};
    geoPoint2_t center = {0, 0};
    geoPoint2_t west = {-999999, 500};
    geoPoint2_t east = {999999, -500};
    geoPoint2_t north = {0, 2000};
    geoPoint2_t beyond = {1000001, 0};

    TEST_ASSERT_TRUE(geoIsPointInPolygon(&center, vertices, 4));
    TEST_ASSERT_TRUE(geoIsPointInPolygon(&west, vertices, 4));
    TEST_ASSERT_TRUE(geoIsPointInPolygon(&east, vertices, 4));
    TEST_ASSERT_FALSE(geoIsPointInPolygon(&north, vertices, 4));
    TEST_ASSERT_FALSE(geoIsPointInPolygon(&beyond, vertices, 4));
    TEST_ASSERT_EQUAL(geozoneRefIsPointInPolygon(&west, vertices, 4),
                      geoIsPointInPolygon(&west, vertices, 4));
}

static void test_point_on_line2(void)
{
    geoPoint2_t start = {0, 0};
    geoPoint2_t end = {300, 400};
    geoPoint2_t mid = {150, 200};
    geoPoint2_t offNear = {0, 20};
    geoPoint2_t offPerp = {126, 218};
    geoPoint2_t beyond = {600, 800};

    TEST_ASSERT_TRUE(geoIsPointOnLine2(&start, &end, &mid));
    TEST_ASSERT_TRUE(geoIsPointOnLine2(&start, &end, &start));
    TEST_ASSERT_TRUE(geoIsPointOnLine2(&start, &end, &end));
    TEST_ASSERT_FALSE(geoIsPointOnLine2(&start, &end, &offNear));
    TEST_ASSERT_FALSE(geoIsPointOnLine2(&start, &end, &offPerp));
    TEST_ASSERT_FALSE(geoIsPointOnLine2(&start, &end, &beyond));
    TEST_ASSERT_EQUAL(geozoneRefIsPointOnLine2(&start, &end, &mid),
                      geoIsPointOnLine2(&start, &end, &mid));
}

static void test_point_on_line3(void)
{
    geoPoint3_t start = {0, 0, 0};
    geoPoint3_t end = {300, 400, 1200};
    geoPoint3_t mid = {150, 200, 600};
    geoPoint3_t off = {150, 200, 700};

    TEST_ASSERT_TRUE(geoIsPointOnLine3(&start, &end, &mid));
    TEST_ASSERT_TRUE(geoIsPointOnLine3(&start, &end, &start));
    TEST_ASSERT_FALSE(geoIsPointOnLine3(&start, &end, &off));
    TEST_ASSERT_EQUAL(geozoneRefIsPointOnLine3(&start, &end, &mid),
                      geoIsPointOnLine3(&start, &end, &mid));
}

static void test_altitude_range(void)
{
    TEST_ASSERT_TRUE(geoIsInAltitudeRange(150, 100, 200));
    TEST_ASSERT_TRUE(geoIsInAltitudeRange(100, 100, 200));
    TEST_ASSERT_TRUE(geoIsInAltitudeRange(200, 100, 200));
    TEST_ASSERT_FALSE(geoIsInAltitudeRange(99, 100, 200));
    TEST_ASSERT_FALSE(geoIsInAltitudeRange(201, 100, 200));
    TEST_ASSERT_TRUE(geoIsInAltitudeRange(-500, 0, 200));
    TEST_ASSERT_FALSE(geoIsInAltitudeRange(201, 0, 200));
    TEST_ASSERT_EQUAL(geozoneRefIsInAltitudeRange(-500, 0, 200),
                      geoIsInAltitudeRange(-500, 0, 200));
}

static void test_point_on_border(void)
{
    geoPoint2_t vertices[4] = {{0, 0}, {400, 0}, {400, 300}, {0, 300}};
    geoPoint3_t left = {0, 150, 50};
    geoPoint3_t bottom = {200, 0, 50};
    geoPoint3_t corner = {400, 300, 50};
    geoPoint3_t tooHigh = {0, 150, 150};
    geoPoint3_t inside = {200, 150, 50};

    TEST_ASSERT_TRUE(geoIsPointOnBorder(&left, vertices, 4, 0, 100));
    TEST_ASSERT_TRUE(geoIsPointOnBorder(&bottom, vertices, 4, 0, 100));
    TEST_ASSERT_TRUE(geoIsPointOnBorder(&corner, vertices, 4, 0, 100));
    TEST_ASSERT_FALSE(geoIsPointOnBorder(&tooHigh, vertices, 4, 0, 100));
    TEST_ASSERT_FALSE(geoIsPointOnBorder(&inside, vertices, 4, 0, 100));
    TEST_ASSERT_FALSE(geoIsPointOnBorder(&left, vertices, 2, 0, 100));
}

static void test_zone_polygon_altitude(void)
{
    geoPoint2_t vertices[4] = {{0, 0}, {400, 0}, {400, 300}, {0, 300}};
    geoPoint3_t inside = {200, 150, 500};
    geoPoint3_t low = {200, 150, 50};
    geoPoint3_t high = {200, 150, 2000};
    geoPoint3_t outside = {900, 150, 500};

    TEST_ASSERT_TRUE(geoIsInZone(GEOZONE_SHAPE_POLYGON, &inside, vertices, 4,
                                 0, 100, 1000, false));
    TEST_ASSERT_FALSE(geoIsInZone(GEOZONE_SHAPE_POLYGON, &low, vertices, 4, 0,
                                  100, 1000, false));
    TEST_ASSERT_TRUE(geoIsInZone(GEOZONE_SHAPE_POLYGON, &low, vertices, 4, 0,
                                 100, 1000, true));
    TEST_ASSERT_FALSE(geoIsInZone(GEOZONE_SHAPE_POLYGON, &high, vertices, 4, 0,
                                  100, 1000, false));
    TEST_ASSERT_FALSE(geoIsInZone(GEOZONE_SHAPE_POLYGON, &outside, vertices, 4,
                                  0, 100, 1000, false));
}

static void test_zone_circle_and_shape(void)
{
    geoPoint2_t center = {0, 0};
    geoPoint3_t inside = {500, 0, 0};
    geoPoint3_t high = {500, 0, 200};

    TEST_ASSERT_TRUE(geoIsInZone(GEOZONE_SHAPE_CIRCULAR, &inside, &center, 1,
                                 1000, -100, 100, false));
    TEST_ASSERT_FALSE(geoIsInZone(GEOZONE_SHAPE_CIRCULAR, &high, &center, 1,
                                  1000, -100, 100, false));
    TEST_ASSERT_TRUE(geoIsInZone(GEOZONE_SHAPE_CIRCULAR, &high, &center, 1,
                                 1000, -100, 100, true));
    TEST_ASSERT_FALSE(geoIsInZone(GEOZONE_SHAPE_CIRCULAR, &inside, &center, 1, 0,
                                  -100, 100, false));
    TEST_ASSERT_FALSE(geoIsInZone(7, &inside, &center, 1, 1000, -100, 100,
                                  false));
}

static void test_zone_overlapping(void)
{
    geoPoint2_t zoneA[4] = {{0, 0}, {1000, 0}, {1000, 1000}, {0, 1000}};
    geoPoint2_t zoneB[4] = {
        {500, 500}, {1500, 500}, {1500, 1500}, {500, 1500}};
    geoPoint3_t shared = {750, 750, 500};
    geoPoint3_t onlyA = {250, 250, 500};
    geoPoint3_t onlyB = {1250, 1250, 500};
    geoPoint3_t sharedTooHigh = {750, 750, 5000};

    TEST_ASSERT_TRUE(geoIsInZone(GEOZONE_SHAPE_POLYGON, &shared, zoneA, 4, 0, 0,
                                 1000, false));
    TEST_ASSERT_TRUE(geoIsInZone(GEOZONE_SHAPE_POLYGON, &shared, zoneB, 4, 0, 0,
                                 1000, false));
    TEST_ASSERT_TRUE(geoIsInZone(GEOZONE_SHAPE_POLYGON, &onlyA, zoneA, 4, 0, 0,
                                 1000, false));
    TEST_ASSERT_FALSE(geoIsInZone(GEOZONE_SHAPE_POLYGON, &onlyA, zoneB, 4, 0, 0,
                                  1000, false));
    TEST_ASSERT_FALSE(geoIsInZone(GEOZONE_SHAPE_POLYGON, &onlyB, zoneA, 4, 0, 0,
                                  1000, false));
    TEST_ASSERT_TRUE(geoIsInZone(GEOZONE_SHAPE_POLYGON, &onlyB, zoneB, 4, 0, 0,
                                 1000, false));
    TEST_ASSERT_FALSE(geoIsInZone(GEOZONE_SHAPE_POLYGON, &sharedTooHigh, zoneA,
                                  4, 0, 0, 1000, false));
}

static void test_point_right_from_line(void)
{
    geoPoint2_t start = {0, 0};
    geoPoint2_t end = {1000, 0};
    geoPoint2_t left = {500, 100};
    geoPoint2_t right = {500, -100};
    geoPoint2_t onLine = {500, 0};

    TEST_ASSERT_TRUE(geoIsPointRightFromLine(&start, &end, &left));
    TEST_ASSERT_FALSE(geoIsPointRightFromLine(&start, &end, &right));
    TEST_ASSERT_FALSE(geoIsPointRightFromLine(&start, &end, &onLine));
    TEST_ASSERT_EQUAL(geozoneRefIsPointRightFromLine(&start, &end, &left),
                      geoIsPointRightFromLine(&start, &end, &left));
}

static void test_angle_from_side_length(void)
{
    TEST_ASSERT_DOUBLE_WITHIN(kTolAngleRad,
                              geozoneRefAngleRadFromSideLength(3, 4, 5),
                              (double)geoAngleFromSideLengthRad(3, 4, 5) /
                                  65536.0);
    TEST_ASSERT_DOUBLE_WITHIN(kTolAngleRad,
                              geozoneRefAngleRadFromSideLength(5, 5, 6),
                              (double)geoAngleFromSideLengthRad(5, 5, 6) /
                                  65536.0);
    TEST_ASSERT_EQUAL_INT32(0, geoAngleFromSideLengthRad(3, 0, 5));
    TEST_ASSERT_EQUAL_INT32(0, geoAngleFromSideLengthRad(3, 4, 0));
}

static void test_angle_cdeg_from_3_points(void)
{
    geoPoint2_t a = {0, 0};
    geoPoint2_t b = {300, 400};
    geoPoint2_t c = {300, 0};
    geoPoint2_t a2 = {0, 0};
    geoPoint2_t b2 = {0, 300};
    geoPoint2_t c2 = {400, 0};

    TEST_ASSERT_DOUBLE_WITHIN(kTolAngleCdeg,
                              geozoneRefAngleCdegFrom3Points(&a, &b, &c),
                              (double)geoAngleCdegFrom3Points(&a, &b, &c));
    TEST_ASSERT_DOUBLE_WITHIN(kTolAngleCdeg,
                              geozoneRefAngleCdegFrom3Points(&a2, &b2, &c2),
                              (double)geoAngleCdegFrom3Points(&a2, &b2, &c2));
    TEST_ASSERT_EQUAL_INT32(9000, geoAngleCdegFrom3Points(&a, &b, &c));
}

static void test_calc_point_on_line(void)
{
    geoPoint2_t start = {0, 0};
    geoPoint2_t end = {300, 400};
    geoPoint2_t result;
    geozoneRefVec2_t ref;
    geoPoint2_t same = {10, 20};

    geoCalcPointOnLine(&result, &start, &end, 250);
    ref = geozoneRefPointOnLine(&start, &end, 250);
    assertPoint2(result.x, result.y, ref.x, ref.y, kTolDistCm);

    geoCalcPointOnLine(&result, &start, &end, 0);
    assertPoint2(result.x, result.y, 0, 0, kTolDistCm);

    geoCalcPointOnLine(&result, &start, &end, 600);
    ref = geozoneRefPointOnLine(&start, &end, 600);
    assertPoint2(result.x, result.y, ref.x, ref.y, kTolDistCm);

    geoCalcPointOnLine(&result, &same, &same, 100);
    assertPoint2(result.x, result.y, 10, 20, kTolDistCm);
}

static void test_nearest_point_on_line(void)
{
    geoPoint2_t start = {0, 0};
    geoPoint2_t end = {1000, 0};
    geoPoint2_t p1 = {300, 500};
    geoPoint2_t p2 = {-100, 50};
    geoPoint2_t p3 = {1200, 50};
    geoPoint2_t p4 = {100, 100};
    geoPoint2_t same = {5, 5};
    geoPoint2_t result;
    geozoneRefVec2_t ref;

    result = geoCalcNearestPointOnLine(&start, &end, &p1);
    ref = geozoneRefNearestPointOnLine(&start, &end, &p1);
    assertPoint2(result.x, result.y, ref.x, ref.y, kTolDistCm);

    result = geoCalcNearestPointOnLine(&start, &end, &p2);
    ref = geozoneRefNearestPointOnLine(&start, &end, &p2);
    assertPoint2(result.x, result.y, ref.x, ref.y, kTolDistCm);

    result = geoCalcNearestPointOnLine(&start, &end, &p3);
    ref = geozoneRefNearestPointOnLine(&start, &end, &p3);
    assertPoint2(result.x, result.y, ref.x, ref.y, kTolDistCm);

    result = geoCalcNearestPointOnLine(&same, &same, &p4);
    assertPoint2(result.x, result.y, 5, 5, kTolDistCm);
}

static void test_wrap_cdeg(void)
{
    TEST_ASSERT_EQUAL_INT32(0, geoWrapCdeg(0));
    TEST_ASSERT_EQUAL_INT32(0, geoWrapCdeg(36000));
    TEST_ASSERT_EQUAL_INT32(35999, geoWrapCdeg(35999));
    TEST_ASSERT_EQUAL_INT32(1, geoWrapCdeg(36001));
    TEST_ASSERT_EQUAL_INT32(35999, geoWrapCdeg(-1));
    TEST_ASSERT_EQUAL_INT32(0, geoWrapCdeg(-36000));
    TEST_ASSERT_EQUAL_INT32(500, geoWrapCdeg(72500));
    TEST_ASSERT_EQUAL_INT32(geoWrapCdeg(-12345), geoWrapCdeg(23655));
}

static void test_line_line_intersection_cross(void)
{
    geoPoint2_t l1s = {0, 0};
    geoPoint2_t l1e = {1000, 1000};
    geoPoint2_t l2s = {0, 1000};
    geoPoint2_t l2e = {1000, 0};
    geoPoint2_t result;
    geozoneRefVec2_t ref;

    TEST_ASSERT_TRUE(geoCalcLineLineIntersection(&result, &l1s, &l1e, &l2s,
                                                 &l2e, false));
    ref = (geozoneRefVec2_t){0};
    TEST_ASSERT_TRUE(geozoneRefLineLineIntersection(&ref, &l1s, &l1e, &l2s,
                                                    &l2e, false));
    assertPoint2(result.x, result.y, ref.x, ref.y, kTolPointCm);

    {
        geoPoint2_t m1s = {0, 0};
        geoPoint2_t m1e = {400, 300};
        geoPoint2_t m2s = {0, 300};
        geoPoint2_t m2e = {400, 0};
        TEST_ASSERT_TRUE(geoCalcLineLineIntersection(&result, &m1s, &m1e, &m2s,
                                                     &m2e, false));
        ref = (geozoneRefVec2_t){0};
        TEST_ASSERT_TRUE(geozoneRefLineLineIntersection(&ref, &m1s, &m1e, &m2s,
                                                        &m2e, false));
        assertPoint2(result.x, result.y, ref.x, ref.y, kTolPointCm);
    }
}

static void test_line_line_parallel_and_collinear(void)
{
    geoPoint2_t l1s = {0, 0};
    geoPoint2_t l1e = {1000, 0};
    geoPoint2_t parallelS = {0, 100};
    geoPoint2_t parallelE = {1000, 100};
    geoPoint2_t collinearS = {500, 0};
    geoPoint2_t collinearE = {1500, 0};
    geoPoint2_t result;

    TEST_ASSERT_FALSE(geoCalcLineLineIntersection(&result, &l1s, &l1e,
                                                  &parallelS, &parallelE,
                                                  false));
    TEST_ASSERT_FALSE(geoCalcLineLineIntersection(&result, &l1s, &l1e,
                                                  &collinearS, &collinearE,
                                                  false));
}

static void test_line_line_segments(void)
{
    geoPoint2_t l1s = {0, 0};
    geoPoint2_t l1e = {1000, 0};
    geoPoint2_t crossingS = {500, -500};
    geoPoint2_t crossingE = {500, 500};
    geoPoint2_t farS = {2000, -500};
    geoPoint2_t farE = {2000, 500};
    geoPoint2_t cornerS = {0, 0};
    geoPoint2_t cornerE = {0, 1000};
    geoPoint2_t teeS = {500, 0};
    geoPoint2_t teeE = {500, 500};
    geoPoint2_t result;
    geozoneRefVec2_t ref;

    TEST_ASSERT_TRUE(geoCalcLineLineIntersection(&result, &l1s, &l1e,
                                                 &crossingS, &crossingE, true));
    ref = (geozoneRefVec2_t){0};
    TEST_ASSERT_TRUE(geozoneRefLineLineIntersection(&ref, &l1s, &l1e,
                                                    &crossingS, &crossingE,
                                                    true));
    assertPoint2(result.x, result.y, ref.x, ref.y, kTolPointCm);

    TEST_ASSERT_FALSE(geoCalcLineLineIntersection(&result, &l1s, &l1e, &farS,
                                                  &farE, true));
    TEST_ASSERT_FALSE(geoCalcLineLineIntersection(&result, &l1s, &l1e,
                                                  &cornerS, &cornerE, true));
    TEST_ASSERT_FALSE(geoCalcLineLineIntersection(&result, &l1s, &l1e, &teeS,
                                                  &teeE, true));
}

static void test_line_line_large(void)
{
    geoPoint2_t l1s = {0, 0};
    geoPoint2_t l1e = {1000000, 1000000};
    geoPoint2_t l2s = {1000000, 0};
    geoPoint2_t l2e = {0, 1000000};
    geoPoint2_t result;
    geozoneRefVec2_t ref = {0};

    TEST_ASSERT_TRUE(geoCalcLineLineIntersection(&result, &l1s, &l1e, &l2s,
                                                 &l2e, false));
    TEST_ASSERT_TRUE(geozoneRefLineLineIntersection(&ref, &l1s, &l1e, &l2s,
                                                    &l2e, false));
    assertPoint2(result.x, result.y, ref.x, ref.y, kTolPointCm);
}

static void test_plane_normal(void)
{
    geoPoint3_t p1 = {0, 0, 0};
    geoPoint3_t p2 = {1000, 0, 0};
    geoPoint3_t p3 = {0, 1000, 0};
    geoVec3l_t normal;
    geozoneRefVec3_t ref;

    geoCalcPlaneNormal(&normal, &p1, &p2, &p3);
    ref = geozoneRefPlaneNormal(&p1, &p2, &p3);
    TEST_ASSERT_EQUAL_DOUBLE(ref.x, (double)normal.x);
    TEST_ASSERT_EQUAL_DOUBLE(ref.y, (double)normal.y);
    TEST_ASSERT_EQUAL_DOUBLE(ref.z, (double)normal.z);
    TEST_ASSERT_EQUAL_INT64(0, normal.x);
    TEST_ASSERT_EQUAL_INT64(0, normal.y);
    TEST_ASSERT_EQUAL_INT64(1000000, normal.z);
}

static void test_line_plane_intersection(void)
{
    geoPoint3_t lineVector = {0, 0, 1000};
    geoPoint3_t linePoint = {0, 0, 0};
    geoPoint3_t planePoint = {0, 0, 100};
    geoVec3l_t normal = {0, 0, 1000000};
    geoPoint3_t result;
    geozoneRefVec3_t ref;

    TEST_ASSERT_TRUE(geoCalcLinePlaneIntersection(&result, &lineVector,
                                                  &linePoint, &normal,
                                                  &planePoint));
    TEST_ASSERT_TRUE(geozoneRefLinePlaneIntersection(&ref, &lineVector,
                                                     &linePoint, &normal,
                                                     &planePoint));
    assertPoint3(result.x, result.y, result.z, ref.x, ref.y, ref.z,
                 kTolPointCm);
}

static void test_line_plane_degenerate(void)
{
    geoPoint3_t parallelVector = {1000, 0, 0};
    geoPoint3_t linePoint = {0, 0, 0};
    geoPoint3_t planePoint = {0, 0, 100};
    geoVec3l_t normal = {0, 0, 1000000};
    geoVec3l_t zeroNormal = {0, 0, 0};
    geoPoint3_t result;

    TEST_ASSERT_FALSE(geoCalcLinePlaneIntersection(
        &result, &parallelVector, &linePoint, &normal, &planePoint));
    TEST_ASSERT_FALSE(geoCalcLinePlaneIntersection(
        &result, &(geoPoint3_t){0, 0, 1000}, &linePoint, &zeroNormal,
        &planePoint));
}

static void test_line_plane_large(void)
{
    geoPoint3_t p1 = {0, 0, 500000};
    geoPoint3_t p2 = {1000000, 0, 500000};
    geoPoint3_t p3 = {0, 1000000, 500000};
    geoVec3l_t normal;
    geoPoint3_t planePoint = {0, 0, 500000};
    geoPoint3_t lineVector = {1000000, 0, 1000000};
    geoPoint3_t linePoint = {0, 0, 0};
    geoPoint3_t result;
    geozoneRefVec3_t ref;

    geoCalcPlaneNormal(&normal, &p1, &p2, &p3);
    TEST_ASSERT_TRUE(geoCalcLinePlaneIntersection(&result, &lineVector,
                                                  &linePoint, &normal,
                                                  &planePoint));
    TEST_ASSERT_TRUE(geozoneRefLinePlaneIntersection(&ref, &lineVector,
                                                     &linePoint, &normal,
                                                     &planePoint));
    assertPoint3(result.x, result.y, result.z, ref.x, ref.y, ref.z,
                 kTolPointCm);
    assertPoint3(result.x, result.y, result.z, 500000, 0, 500000,
                 kTolPointCm);
}

static void test_line_triangle_hit(void)
{
    geoPoint3_t v0 = {0, 0, 0};
    geoPoint3_t v1 = {1000, 0, 0};
    geoPoint3_t v2 = {0, 1000, 0};
    geoPoint3_t org = {100, 100, -500};
    geoPoint3_t dir = {0, 0, 1000};
    geoPoint3_t result;
    geozoneRefVec3_t ref;

    TEST_ASSERT_TRUE(geoCalcLineTriangleIntersection(&result, &org, &dir, &v0,
                                                     &v1, &v2));
    TEST_ASSERT_TRUE(geozoneRefLineTriangleIntersection(&ref, &org, &dir, &v0,
                                                        &v1, &v2));
    assertPoint3(result.x, result.y, result.z, ref.x, ref.y, ref.z,
                 kTolPointCm);
    assertPoint3(result.x, result.y, result.z, 100, 100, 0, kTolPointCm);
}

static void test_line_triangle_miss(void)
{
    geoPoint3_t v0 = {0, 0, 0};
    geoPoint3_t v1 = {1000, 0, 0};
    geoPoint3_t v2 = {0, 1000, 0};
    geoPoint3_t outside = {1500, 100, -500};
    geoPoint3_t down = {0, 0, 1000};
    geoPoint3_t horizontal = {1, 0, 0};
    geoPoint3_t result;

    TEST_ASSERT_FALSE(geoCalcLineTriangleIntersection(&result, &outside, &down,
                                                      &v0, &v1, &v2));
    TEST_ASSERT_FALSE(geoCalcLineTriangleIntersection(&result, &down,
                                                      &horizontal, &v0, &v1,
                                                      &v2));
}

static void test_line_polygon_intersection(void)
{
    geoPoint2_t vertices[4] = {{0, 0}, {1000, 0}, {1000, 1000}, {0, 1000}};
    geoPoint3_t pos = {500, 500, 0};
    geoPoint3_t pos2 = {500, 500, 1000};
    geoPoint3_t outside = {1500, 500, 0};
    geoPoint3_t outside2 = {1500, 500, 1000};
    geoPoint3_t horizontal = {500, 500, 500};
    geoPoint3_t horizontal2 = {1500, 500, 500};
    geoPoint3_t result;
    geozoneRefVec3_t ref;

    TEST_ASSERT_TRUE(geoCalcLinePolygonIntersection(&result, &pos, &pos2, 500,
                                                    vertices, 4));
    TEST_ASSERT_TRUE(geozoneRefLinePolygonIntersection(&ref, &pos, &pos2, 500,
                                                       vertices, 4));
    assertPoint3(result.x, result.y, result.z, ref.x, ref.y, ref.z,
                 kTolPointCm);

    TEST_ASSERT_FALSE(geoCalcLinePolygonIntersection(&result, &outside,
                                                     &outside2, 500, vertices,
                                                     4));
    TEST_ASSERT_FALSE(geoCalcLinePolygonIntersection(
        &result, &horizontal, &horizontal2, 500, vertices, 4));
    TEST_ASSERT_FALSE(geoCalcLinePolygonIntersection(&result, &pos, &pos2, 500,
                                                     vertices, 2));
}

static void test_line_circle_two_points(void)
{
    geoPoint2_t start = {-2000, 0};
    geoPoint2_t end = {2000, 0};
    geoPoint2_t center = {0, 0};
    geoPoint2_t i1;
    geoPoint2_t i2;
    geozoneRefVec2_t r1;
    geozoneRefVec2_t r2;

    TEST_ASSERT_TRUE(geoCalcLineCircleIntersection(&i1, &i2, &start, &end,
                                                   &center, 1000));
    TEST_ASSERT_TRUE(geozoneRefLineCircleIntersection(&r1, &r2, &start, &end,
                                                      &center, 1000));
    assertPoint2(i1.x, i1.y, r1.x, r1.y, kTolPointCm);
    assertPoint2(i2.x, i2.y, r2.x, r2.y, kTolPointCm);
    TEST_ASSERT_TRUE((fabs((double)i1.x - 1000.0) <= kTolPointCm &&
                      fabs((double)i1.y) <= kTolPointCm &&
                      fabs((double)i2.x + 1000.0) <= kTolPointCm &&
                      fabs((double)i2.y) <= kTolPointCm) ||
                     (fabs((double)i1.x + 1000.0) <= kTolPointCm &&
                      fabs((double)i1.y) <= kTolPointCm &&
                      fabs((double)i2.x - 1000.0) <= kTolPointCm &&
                      fabs((double)i2.y) <= kTolPointCm));
}

static void test_line_circle_vertical(void)
{
    geoPoint2_t start = {500, -2000};
    geoPoint2_t end = {500, 2000};
    geoPoint2_t center = {0, 0};
    geoPoint2_t i1;
    geoPoint2_t i2;
    double halfChord = sqrt(750000.0);

    TEST_ASSERT_TRUE(geoCalcLineCircleIntersection(&i1, &i2, &start, &end,
                                                   &center, 1000));
    TEST_ASSERT_TRUE((fabs((double)i1.x - 500.0) <= kTolPointCm &&
                      fabs((double)i1.y - halfChord) <= kTolPointCm &&
                      fabs((double)i2.x - 500.0) <= kTolPointCm &&
                      fabs((double)i2.y + halfChord) <= kTolPointCm) ||
                     (fabs((double)i1.x - 500.0) <= kTolPointCm &&
                      fabs((double)i1.y + halfChord) <= kTolPointCm &&
                      fabs((double)i2.x - 500.0) <= kTolPointCm &&
                      fabs((double)i2.y - halfChord) <= kTolPointCm));
}

static void test_line_circle_degenerate(void)
{
    geoPoint2_t center = {0, 0};
    geoPoint2_t tangentStart = {-2000, 1000};
    geoPoint2_t tangentEnd = {2000, 1000};
    geoPoint2_t outsideStart = {-2000, 1001};
    geoPoint2_t outsideEnd = {2000, 1001};
    geoPoint2_t same = {500, 0};
    geoPoint2_t i1;
    geoPoint2_t i2;

    TEST_ASSERT_FALSE(geoCalcLineCircleIntersection(
        &i1, &i2, &tangentStart, &tangentEnd, &center, 1000));
    TEST_ASSERT_FALSE(geoCalcLineCircleIntersection(
        &i1, &i2, &outsideStart, &outsideEnd, &center, 1000));
    TEST_ASSERT_FALSE(geoCalcLineCircleIntersection(
        &i1, &i2, &tangentStart, &tangentEnd, &center, 0));
    TEST_ASSERT_FALSE(geoCalcLineCircleIntersection(
        &i1, &i2, &tangentStart, &tangentEnd, &center, -100));
    TEST_ASSERT_FALSE(geoCalcLineCircleIntersection(&i1, &i2, &same, &same,
                                                    &center, 1000));
}

static void test_line_circle_large(void)
{
    geoPoint2_t start = {-1000000, 0};
    geoPoint2_t end = {1000000, 0};
    geoPoint2_t center = {0, 0};
    geoPoint2_t i1;
    geoPoint2_t i2;

    TEST_ASSERT_TRUE(geoCalcLineCircleIntersection(&i1, &i2, &start, &end,
                                                   &center, 500000));
    TEST_ASSERT_TRUE((fabs((double)i1.x - 500000.0) <= kTolPointCm &&
                      fabs((double)i1.y) <= kTolPointCm &&
                      fabs((double)i2.x + 500000.0) <= kTolPointCm &&
                      fabs((double)i2.y) <= kTolPointCm) ||
                     (fabs((double)i1.x + 500000.0) <= kTolPointCm &&
                      fabs((double)i1.y) <= kTolPointCm &&
                      fabs((double)i2.x - 500000.0) <= kTolPointCm &&
                      fabs((double)i2.y) <= kTolPointCm));
}

static void test_line_cylinder_side(void)
{
    geoPoint3_t start = {5000, 0, 1000};
    geoPoint3_t end = {-5000, 0, 1000};
    geoPoint3_t center = {0, 0, 0};
    geoPoint3_t result;
    geozoneRefVec3_t ref = {0};
    int32_t distance = -1;
    double refDistance = -1.0;

    TEST_ASSERT_TRUE(geoCalcLineCylinderIntersection(
        &result, &distance, &start, &end, &center, 1000, 2000, false));
    TEST_ASSERT_TRUE(geozoneRefLineCylinderIntersection(
        &ref, &refDistance, &start, &end, &center, 1000, 2000, false));
    assertPoint3(result.x, result.y, result.z, ref.x, ref.y, ref.z,
                 kTolPointCm);
    TEST_ASSERT_DOUBLE_WITHIN(kTolDistCm, refDistance, (double)distance);
    assertPoint3(result.x, result.y, result.z, 1000, 0, 1000, kTolPointCm);
    TEST_ASSERT_DOUBLE_WITHIN(kTolDistCm, 4000.0, (double)distance);
}

static void test_line_cylinder_cap(void)
{
    geoPoint3_t start = {1000, 0, -500};
    geoPoint3_t end = {-1000, 0, 1500};
    geoPoint3_t center = {0, 0, 0};
    geoPoint3_t result;
    geozoneRefVec3_t ref = {0};
    int32_t distance = -1;
    double refDistance = -1.0;

    TEST_ASSERT_TRUE(geoCalcLineCylinderIntersection(
        &result, &distance, &start, &end, &center, 1000, 2000, false));
    TEST_ASSERT_TRUE(geozoneRefLineCylinderIntersection(
        &ref, &refDistance, &start, &end, &center, 1000, 2000, false));
    assertPoint3(result.x, result.y, result.z, ref.x, ref.y, ref.z,
                 kTolPointCm);
    TEST_ASSERT_DOUBLE_WITHIN(kTolDistCm, refDistance, (double)distance);
    assertPoint3(result.x, result.y, result.z, 500, 0, 0, kTolPointCm);
}

static void test_line_cylinder_miss(void)
{
    geoPoint3_t start = {5000, 5000, 0};
    geoPoint3_t end = {-5000, 5000, 0};
    geoPoint3_t center = {0, 0, 0};
    geoPoint3_t verticalStart = {0, 0, 5000};
    geoPoint3_t verticalEnd = {0, 0, -5000};
    geoPoint3_t result;
    int32_t distance = -1;

    TEST_ASSERT_FALSE(geoCalcLineCylinderIntersection(
        &result, &distance, &start, &end, &center, 1000, 2000, false));
    TEST_ASSERT_FALSE(geoCalcLineCylinderIntersection(
        &result, &distance, &verticalStart, &verticalEnd, &center, 1000, 2000,
        false));
}

static void test_line3d_polygon_wall(void)
{
    geoPoint2_t vertices[4] = {{0, 0}, {1000, 0}, {1000, 1000}, {0, 1000}};
    geoPoint3_t start = {500, 500, 500};
    geoPoint3_t end = {2000, 500, 500};
    geoPoint3_t result;
    geozoneRefVec3_t ref = {0};
    int32_t distance = -1;
    double refDistance = -1.0;

    TEST_ASSERT_TRUE(geoCalcLine3dPolygonIntersection(
        &result, &distance, &start, &end, vertices, 4, 0, 1000, false));
    TEST_ASSERT_TRUE(geozoneRefLine3dPolygonIntersection(
        &ref, &refDistance, &start, &end, vertices, 4, 0, 1000, false));
    assertPoint3(result.x, result.y, result.z, ref.x, ref.y, ref.z,
                 kTolPointCm);
    TEST_ASSERT_DOUBLE_WITHIN(kTolDistCm, refDistance, (double)distance);
    assertPoint3(result.x, result.y, result.z, 1000, 500, 500, kTolPointCm);
    TEST_ASSERT_DOUBLE_WITHIN(kTolDistCm, 500.0, (double)distance);
}

static void test_line3d_polygon_cap(void)
{
    geoPoint2_t vertices[4] = {{0, 0}, {1000, 0}, {1000, 1000}, {0, 1000}};
    geoPoint3_t start = {500, 500, 1500};
    geoPoint3_t end = {500, 500, -500};
    geoPoint3_t result;
    geozoneRefVec3_t ref = {0};
    int32_t distance = -1;
    double refDistance = -1.0;

    TEST_ASSERT_TRUE(geoCalcLine3dPolygonIntersection(
        &result, &distance, &start, &end, vertices, 4, 0, 1000, false));
    TEST_ASSERT_TRUE(geozoneRefLine3dPolygonIntersection(
        &ref, &refDistance, &start, &end, vertices, 4, 0, 1000, false));
    assertPoint3(result.x, result.y, result.z, ref.x, ref.y, ref.z,
                 kTolPointCm);
    TEST_ASSERT_DOUBLE_WITHIN(kTolDistCm, refDistance, (double)distance);
    assertPoint3(result.x, result.y, result.z, 500, 500, 1000, kTolPointCm);
}

static void test_line3d_polygon_inclusive(void)
{
    geoPoint2_t vertices[4] = {{0, 0}, {1000, 0}, {1000, 1000}, {0, 1000}};
    geoPoint3_t start = {500, 500, 500};
    geoPoint3_t end = {500, 500, -500};
    geoPoint3_t result;
    geozoneRefVec3_t ref = {0};
    int32_t distance = -1;
    double refDistance = -1.0;

    TEST_ASSERT_TRUE(geoCalcLine3dPolygonIntersection(
        &result, &distance, &start, &end, vertices, 4, 100, 1000, true));
    TEST_ASSERT_TRUE(geozoneRefLine3dPolygonIntersection(
        &ref, &refDistance, &start, &end, vertices, 4, 100, 1000, true));
    assertPoint3(result.x, result.y, result.z, ref.x, ref.y, ref.z,
                 kTolPointCm);
    TEST_ASSERT_DOUBLE_WITHIN(kTolDistCm, refDistance, (double)distance);
    assertPoint3(result.x, result.y, result.z, 500, 500, 100, kTolPointCm);
    TEST_ASSERT_DOUBLE_WITHIN(kTolDistCm, 400.0, (double)distance);
}

static void test_line3d_polygon_degenerate(void)
{
    geoPoint2_t vertices[4] = {{0, 0}, {1000, 0}, {1000, 1000}, {0, 1000}};
    geoPoint3_t start = {500, 500, 500};
    geoPoint3_t end = {2000, 500, 500};
    geoPoint3_t result;
    int32_t distance = -1;

    TEST_ASSERT_FALSE(geoCalcLine3dPolygonIntersection(
        &result, &distance, &start, &end, vertices, 0, 0, 1000, false));
}

static void test_generate_polygon_from_circle(void)
{
    geoPoint2_t center = {1000, 2000};
    geoPoint2_t polygon[6];
    geozoneRefVec2_t ref[6];
    geoPoint2_t center2 = {0, 0};
    geoPoint2_t polygon2[3];
    geozoneRefVec2_t ref2[3];
    uint8_t i;

    geoGeneratePolygonFromCircle(polygon, &center, 500, 4);
    geozoneRefGeneratePolygonFromCircle(ref, &center, 500, 4);
    for (i = 0; i < 4; i++) {
        assertPoint2(polygon[i].x, polygon[i].y, ref[i].x, ref[i].y,
                     kTolDistCm);
    }

    geoGeneratePolygonFromCircle(polygon2, &center2, 500, 3);
    geozoneRefGeneratePolygonFromCircle(ref2, &center2, 500, 3);
    for (i = 0; i < 3; i++) {
        assertPoint2(polygon2[i].x, polygon2[i].y, ref2[i].x, ref2[i].y,
                     kTolDistCm);
    }
}

static void test_generate_polygon_zero_sides(void)
{
    geoPoint2_t center = {100, 200};
    geoPoint2_t polygon[2] = {{7, 8}, {9, 10}};

    geoGeneratePolygonFromCircle(polygon, &center, 500, 0);
    TEST_ASSERT_EQUAL_INT32(7, polygon[0].x);
    TEST_ASSERT_EQUAL_INT32(8, polygon[0].y);
    TEST_ASSERT_EQUAL_INT32(9, polygon[1].x);
    TEST_ASSERT_EQUAL_INT32(10, polygon[1].y);
}

static void test_generate_offset_polygon(void)
{
    geoPoint2_t square[4] = {{0, 0}, {1000, 0}, {1000, 1000}, {0, 1000}};
    geoPoint2_t result[4];
    geozoneRefVec2_t ref[4];
    uint8_t i;

    geoGenerateOffsetPolygon(result, square, 4, 100);
    geozoneRefGenerateOffsetPolygon(ref, square, 4, 100);
    for (i = 0; i < 4; i++) {
        assertPoint2(result[i].x, result[i].y, ref[i].x, ref[i].y,
                     kTolPointCm);
    }
    assertPoint2(result[0].x, result[0].y, 100, 100, kTolPointCm);
    assertPoint2(result[1].x, result[1].y, 900, 100, kTolPointCm);
    assertPoint2(result[2].x, result[2].y, 900, 900, kTolPointCm);
    assertPoint2(result[3].x, result[3].y, 100, 900, kTolPointCm);

    {
        geoPoint2_t zeroOffset[4];
        geoGenerateOffsetPolygon(zeroOffset, square, 4, 0);
        for (i = 0; i < 4; i++) {
            TEST_ASSERT_EQUAL_INT32(square[i].x, zeroOffset[i].x);
            TEST_ASSERT_EQUAL_INT32(square[i].y, zeroOffset[i].y);
        }
    }
}

static void test_generate_offset_polygon_zero_count(void)
{
    geoPoint2_t oldVertices[2] = {{1, 2}, {3, 4}};
    geoPoint2_t result[2] = {{7, 8}, {9, 10}};

    geoGenerateOffsetPolygon(result, oldVertices, 0, 100);
    TEST_ASSERT_EQUAL_INT32(7, result[0].x);
    TEST_ASSERT_EQUAL_INT32(8, result[0].y);
    TEST_ASSERT_EQUAL_INT32(9, result[1].x);
    TEST_ASSERT_EQUAL_INT32(10, result[1].y);
}

static void test_calc_time(void)
{
    TEST_ASSERT_EQUAL_UINT32(10, geoCalcTime(1000, 100));
    TEST_ASSERT_EQUAL_UINT32(9, geoCalcTime(999, 100));
    TEST_ASSERT_EQUAL_UINT32(0, geoCalcTime(1, 100));
    TEST_ASSERT_EQUAL_UINT32(0, geoCalcTime(1000, 0));
    TEST_ASSERT_EQUAL_UINT32(0, geoCalcTime(1000, -10));
    TEST_ASSERT_EQUAL_UINT32(0, geoCalcTime(-1000, 100));
    TEST_ASSERT_DOUBLE_WITHIN(0.0, geozoneRefCalcTime(1000, 100),
                              (double)geoCalcTime(1000, 100));
}

static void test_bounce_course_polygon(void)
{
    geoPoint2_t pos = {0, 0};
    geoPoint2_t intersect = {1000, 0};
    geoPoint2_t p1 = {800, -1000};
    geoPoint2_t p2 = {1200, 1000};
    int32_t got = geoCalcBounceCoursePolygon(0, &pos, &intersect, &p1, &p2);
    double ref =
        geozoneRefBounceCoursePolygon(0, &pos, &intersect, &p1, &p2);

    TEST_ASSERT_TRUE(cdegDiff((double)got, ref) <= kTolAngleCdeg);
    TEST_ASSERT_TRUE(got >= 0 && got < 36000);
    TEST_ASSERT_DOUBLE_WITHIN(kTolAngleCdeg, 15738.0, (double)got);
}

static void test_bounce_course_polygon_reverse_branch(void)
{
    geoPoint2_t pos = {0, 0};
    geoPoint2_t intersect = {1000, 0};
    geoPoint2_t p1 = {0, 500};
    geoPoint2_t p2 = {2000, -500};
    int32_t got = geoCalcBounceCoursePolygon(0, &pos, &intersect, &p1, &p2);
    double ref =
        geozoneRefBounceCoursePolygon(0, &pos, &intersect, &p1, &p2);

    TEST_ASSERT_TRUE(cdegDiff((double)got, ref) <= kTolAngleCdeg);
    TEST_ASSERT_TRUE(got >= 0 && got < 36000);
    TEST_ASSERT_DOUBLE_WITHIN(kTolAngleCdeg, 30687.0, (double)got);
}

static void test_bounce_course_circle(void)
{
    geoPoint2_t pos = {0, 0};
    geoPoint2_t intersect = {0, 1000};
    geoPoint2_t mid = {500, 500};
    geoPoint2_t midLeft = {-500, 500};
    int32_t got = geoCalcBounceCourseCircle(9000, &pos, &intersect, &mid);
    double ref = geozoneRefBounceCourseCircle(9000, &pos, &intersect, &mid);
    int32_t gotLeft =
        geoCalcBounceCourseCircle(9000, &pos, &intersect, &midLeft);
    double refLeft =
        geozoneRefBounceCourseCircle(9000, &pos, &intersect, &midLeft);

    TEST_ASSERT_TRUE(cdegDiff((double)got, ref) <= kTolAngleCdeg);
    TEST_ASSERT_TRUE(cdegDiff((double)got, 0.0) <= kTolAngleCdeg);
    TEST_ASSERT_TRUE(cdegDiff((double)gotLeft, refLeft) <= kTolAngleCdeg);
    TEST_ASSERT_TRUE(cdegDiff((double)gotLeft, 18000.0) <= kTolAngleCdeg);
}

static void test_overflow_distance_at_max(void)
{
    geoPoint2_t a = {-1000000, -1000000};
    geoPoint2_t b = {1000000, 1000000};
    geoPoint3_t a3 = {-1000000, -1000000, 0};
    geoPoint3_t b3 = {1000000, 1000000, 1000000};

    TEST_ASSERT_DOUBLE_WITHIN(kTolDistCm, geozoneRefDist2(&a, &b),
                              (double)geoDist2(&a, &b));
    TEST_ASSERT_DOUBLE_WITHIN(kTolDistCm, geozoneRefDist3(&a3, &b3),
                              (double)geoDist3(&a3, &b3));
    TEST_ASSERT_DOUBLE_WITHIN(kTolDistCm,
                              geozoneRefDist2Sq(&a, &b),
                              (double)geoDist2Sq(&a, &b));

    {
        geoPoint2_t center = {0, 0};
        geoPoint2_t near = {49999, 0};
        geoPoint2_t on = {50000, 0};
        TEST_ASSERT_TRUE(geoIsPointInCircle(&near, &center, 50000));
        TEST_ASSERT_FALSE(geoIsPointInCircle(&on, &center, 50000));
    }
}

static void test_overflow_intersection_at_max(void)
{
    geoPoint2_t l1s = {-1000000, -1000000};
    geoPoint2_t l1e = {1000000, 1000000};
    geoPoint2_t l2s = {-1000000, 1000000};
    geoPoint2_t l2e = {1000000, -1000000};
    geoPoint2_t result;
    geozoneRefVec2_t ref = {0};

    TEST_ASSERT_TRUE(geoCalcLineLineIntersection(&result, &l1s, &l1e, &l2s,
                                                 &l2e, false));
    TEST_ASSERT_TRUE(geozoneRefLineLineIntersection(&ref, &l1s, &l1e, &l2s,
                                                    &l2e, false));
    assertPoint2(result.x, result.y, ref.x, ref.y, kTolPointCm);
    assertPoint2(result.x, result.y, 0, 0, kTolPointCm);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_dist2_sq_matches_exact);
    RUN_TEST(test_dist3_sq_matches_exact);
    RUN_TEST(test_dist2_rounds_and_large);
    RUN_TEST(test_dist3_rounds);
    RUN_TEST(test_sqrt_i64_boundaries);
    RUN_TEST(test_circle_inside_outside);
    RUN_TEST(test_circle_zero_negative_radius);
    RUN_TEST(test_circle_large_boundary);
    RUN_TEST(test_polygon_inside_outside);
    RUN_TEST(test_polygon_concave);
    RUN_TEST(test_polygon_degenerate);
    RUN_TEST(test_polygon_antimeridian_span);
    RUN_TEST(test_point_on_line2);
    RUN_TEST(test_point_on_line3);
    RUN_TEST(test_altitude_range);
    RUN_TEST(test_point_on_border);
    RUN_TEST(test_zone_polygon_altitude);
    RUN_TEST(test_zone_circle_and_shape);
    RUN_TEST(test_zone_overlapping);
    RUN_TEST(test_point_right_from_line);
    RUN_TEST(test_angle_from_side_length);
    RUN_TEST(test_angle_cdeg_from_3_points);
    RUN_TEST(test_calc_point_on_line);
    RUN_TEST(test_nearest_point_on_line);
    RUN_TEST(test_wrap_cdeg);
    RUN_TEST(test_line_line_intersection_cross);
    RUN_TEST(test_line_line_parallel_and_collinear);
    RUN_TEST(test_line_line_segments);
    RUN_TEST(test_line_line_large);
    RUN_TEST(test_plane_normal);
    RUN_TEST(test_line_plane_intersection);
    RUN_TEST(test_line_plane_degenerate);
    RUN_TEST(test_line_plane_large);
    RUN_TEST(test_line_triangle_hit);
    RUN_TEST(test_line_triangle_miss);
    RUN_TEST(test_line_polygon_intersection);
    RUN_TEST(test_line_circle_two_points);
    RUN_TEST(test_line_circle_vertical);
    RUN_TEST(test_line_circle_degenerate);
    RUN_TEST(test_line_circle_large);
    RUN_TEST(test_line_cylinder_side);
    RUN_TEST(test_line_cylinder_cap);
    RUN_TEST(test_line_cylinder_miss);
    RUN_TEST(test_line3d_polygon_wall);
    RUN_TEST(test_line3d_polygon_cap);
    RUN_TEST(test_line3d_polygon_inclusive);
    RUN_TEST(test_line3d_polygon_degenerate);
    RUN_TEST(test_generate_polygon_from_circle);
    RUN_TEST(test_generate_polygon_zero_sides);
    RUN_TEST(test_generate_offset_polygon);
    RUN_TEST(test_generate_offset_polygon_zero_count);
    RUN_TEST(test_calc_time);
    RUN_TEST(test_bounce_course_polygon);
    RUN_TEST(test_bounce_course_polygon_reverse_branch);
    RUN_TEST(test_bounce_course_circle);
    RUN_TEST(test_overflow_distance_at_max);
    RUN_TEST(test_overflow_intersection_at_max);
    return UNITY_END();
}
