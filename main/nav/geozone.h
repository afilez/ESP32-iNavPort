/* SPDX-License-Identifier: GPL-3.0 */

/*
 * Geozone configuration data model.
 *
 * Ported from iNav 8.0.0 navigation/navigation.h:119-208 (official tag
 * reference third_party/inav-8.0.0) and target/common.h:213-215.  Field
 * order, field types and enum values are the official ones; do not change
 * them independently of the official source.
 *
 * The three persisted blocks are:
 *   geoZoneConfig     scalars (PG_GEOZONE_CONFIG 1042, projected through the
 *                     seven geozone_* parameters; parameters are authoritative)
 *   geoZonesConfig    63 zone records (PG_GEOZONES 1043)
 *   geoZoneVertices   126 vertex records (PG_GEOZONE_VERTICES 1044)
 *
 * geozone_t is runtime state only.  It is neither persisted nor owned by a
 * parameter group, so it has no blob-size macro.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Official target/common.h:213-215.  Configurator hardcodes 63/126. */
#define MAX_GEOZONES_IN_CONFIG 63
#define MAX_VERTICES_IN_CONFIG 126

/* Bytes on the storage medium: the values were measured with sizeof. */
#define GEOZONE_CONFIG_BLOB_SIZE   20u
#define GEOZONES_BLOB_SIZE        1008u
#define GEOZONE_VERTICES_BLOB_SIZE 1512u

typedef enum {
    GEOZONE_MESSAGE_STATE_NONE,
    GEOZONE_MESSAGE_STATE_NFZ,
    GEOZONE_MESSAGE_STATE_LEAVING_FZ,
    GEOZONE_MESSAGE_STATE_OUTSIDE_FZ,
    GEOZONE_MESSAGE_STATE_ENTERING_NFZ,
    GEOZONE_MESSAGE_STATE_AVOIDING_FB,
    GEOZONE_MESSAGE_STATE_RETURN_TO_ZONE,
    GEOZONE_MESSAGE_STATE_FLYOUT_NFZ,
    GEOZONE_MESSAGE_STATE_AVOIDING_ALTITUDE_BREACH,
    GEOZONE_MESSAGE_STATE_POS_HOLD
} geozoneMessageState_e;

enum fenceAction_e {
    GEOFENCE_ACTION_NONE,
    GEOFENCE_ACTION_AVOID,
    GEOFENCE_ACTION_POS_HOLD,
    GEOFENCE_ACTION_RTH,
};

enum noWayHomeAction {
    NO_WAY_HOME_ACTION_RTH,
    NO_WAY_HOME_ACTION_EMRG_LAND,
};

#define GEOZONE_SHAPE_CIRCULAR 0
#define GEOZONE_SHAPE_POLYGON  1

#define GEOZONE_TYPE_EXCLUSIVE 0
#define GEOZONE_TYPE_INCLUSIVE 1

typedef struct geoZoneConfig_s {
    uint8_t shape;
    uint8_t type;
    int32_t minAltitude;
    int32_t maxAltitude;
    bool isSealevelRef;
    uint8_t fenceAction;
    uint8_t vertexCount;
} geoZoneConfig_t;

typedef struct geozone_config_s {
    uint32_t fenceDetectionDistance;
    uint16_t avoidAltitudeRange;
    uint16_t safeAltitudeDistance;
    bool nearestSafeHomeAsInclusivZone;
    uint8_t safeHomeFenceAction;
    uint32_t copterFenceStopDistance;
    uint8_t noWayHomeAction;
} geozone_config_t;

typedef struct vertexConfig_s {
    int8_t zoneId;
    uint8_t idx;
    int32_t lat;
    int32_t lon;
} vertexConfig_t;

/*
 * Runtime state (official navigation.h:190-208).  The two spellings
 * "currentzone..." and "homeHasMaxAltitue" are the official ones.
 */
typedef struct geozone_s {
    bool insideFz;
    bool insideNfz;
    uint32_t distanceToZoneBorder3d;
    int32_t vertDistanceToZoneBorder;
    geozoneMessageState_e messageState;
    int32_t directionToNearestZone;
    int32_t distanceHorToNearestZone;
    int32_t distanceVertToNearestZone;
    int32_t zoneInfo;
    int32_t currentzoneMaxAltitude;
    int32_t currentzoneMinAltitude;
    bool nearestHorZoneHasAction;
    bool sticksLocked;
    int8_t loiterDir;
    bool avoidInRTHInProgress;
    int32_t maxHomeAltitude;
    bool homeHasMaxAltitue;
} geozone_t;

_Static_assert(sizeof(geozone_config_t) == GEOZONE_CONFIG_BLOB_SIZE,
               "GEOZONE_CONFIG_BLOB_SIZE must follow geozone_config_t");
_Static_assert(sizeof(geoZoneConfig_t) * MAX_GEOZONES_IN_CONFIG ==
                   GEOZONES_BLOB_SIZE,
               "GEOZONES_BLOB_SIZE must follow geoZoneConfig_t x 63");
_Static_assert(sizeof(vertexConfig_t) * MAX_VERTICES_IN_CONFIG ==
                   GEOZONE_VERTICES_BLOB_SIZE,
               "GEOZONE_VERTICES_BLOB_SIZE must follow vertexConfig_t x 126");

extern geozone_config_t geoZoneConfig;
extern geoZoneConfig_t geoZonesConfig[MAX_GEOZONES_IN_CONFIG];
extern vertexConfig_t geoZoneVertices[MAX_VERTICES_IN_CONFIG];
extern geozone_t geozone;

/* Official PG_DECLARE/PG_DECLARE_ARRAY accessor spelling.  Function-like
 * macros, so the ported navigation_geozone.c call sites read unchanged and
 * direct array indexing keeps working. */
#define geoZoneConfigGet()          (&geoZoneConfig)
#define geoZoneConfigMutable()      (&geoZoneConfig)
#define geoZonesConfigAt(i)         (&geoZonesConfig[(i)])
#define geoZonesConfigMutable(i)    (&geoZonesConfig[(i)])
#define geoZoneVerticesAt(i)        (&geoZoneVertices[(i)])
#define geoZoneVerticesMutable(i)   (&geoZoneVertices[(i)])

/* Factory resets (official PG reset templates, navigation_geozone.c:122-167).
 * The bodies live in config/pg.c with the instance definitions. */
void geoZoneConfigReset(void);
void geoZonesConfigReset(void);
void geoZoneVerticesReset(void);

/*
 * Parameter <-> block projection for the scalar geozone_config_t.
 *
 * The seven geozone_* parameters are authoritative: StorageBlob overwrites the
 * struct from them.  StorageLoad writes the block fields back through
 * paramSet().  avoidAltitudeRange and safeAltitudeDistance are official
 * uint16_t fields while the parameters are U32, so values above 65535 are
 * clamped to 65535 and reported once.
 */
size_t geoZoneConfigStorageBlob(uint8_t *out, size_t capacity);
bool geoZoneConfigStorageLoad(const uint8_t *in, size_t length);

/* Zone record block; malformed length resets the block and returns false. */
size_t geoZonesStorageBlob(uint8_t *out, size_t capacity);
bool geoZonesStorageLoad(const uint8_t *in, size_t length);

/* Vertex record block; malformed length resets the block and returns false. */
size_t geoZoneVerticesStorageBlob(uint8_t *out, size_t capacity);
bool geoZoneVerticesStorageLoad(const uint8_t *in, size_t length);

/*
 * Zone/vertex store CRUD, ported from navigation_geozone.c:169-277.
 * G2 (CLI/MSP) and G4 (runtime) are callers; this file is the single writer.
 */
void geozoneReset(int8_t idx);
void geozoneResetVertices(int8_t zoneId, int16_t idx);
bool geozoneSetVertex(uint8_t zoneId, uint8_t vertexId, int32_t lat, int32_t lon);
int8_t geozoneGetVertexIdx(uint8_t zoneId, uint8_t vertexId);
uint8_t geozoneGetUsedVerticesCount(void);

/*
 * Runtime detection (G4), ported from navigation_geozone.c:730-1016,
 * 1278-1457, 1606-1738, 1739-1989 (detection half), 2051-2101.
 *
 * Coordinate contract (project position_t):
 *   local x = eastCm, local y = northCm, local z = altMm / 100
 *   z is positive up; position_t.vDown (NED, down positive) is never used as
 *   a geozone altitude.  The only vertical velocity use converts
 *   vDown -> up cm/s for the predicted point.
 *   Each configured vertex lat/lon (E7) is converted ONCE by
 *   positionProjectE7() during geozoneInit(); geometry only sees local cm.
 *
 * Divergences from the official file, recorded in the file header and in
 * .sisyphus/notepads/fc-control-config-geozone-remediation/decisions.md:
 *   - isNonGeozoneModeFromBoxInput(): the project has no NAVCRUISE and no
 *     NAVCOURSEHOLD box, so the test is
 *     !(IS_RC_MODE_ACTIVE(BOXHORIZON) || IS_RC_MODE_ACTIVE(BOXANGLE)).
 *   - the fence actions (G5) drive nav's internal SEND_TO phase and the
 *     forced pos-hold through nav.h; there is no posControl and no public
 *     SEND_TO mode.
 *   - activeGeoZones keeps an explicit config-index -> runtime-index map so a
 *     sparse zone store cannot index past activeGeoZonesCount.  Dense stores
 *     (the official assumption) behave identically.
 */
typedef struct geozoneRuntimeFlags_s {
    bool armed;           /* official ARMING_FLAG(ARMED) */
    bool positionHealthy; /* official navigationPositionEstimateIsHealthy() */
    bool launchActive;    /* official STATE(AIRPLANE) && NAV_CTL_LAUNCH */
    bool rthActive;       /* NAV_AUTO_RTH | BOXNAVRTH | forced RTH | autoland */
} geozoneRuntimeFlags_t;

/* Clear every runtime zone, message and derived flag (test/production reset). */
void geozoneRuntimeReset(void);

/*
 * Build activeGeoZones from the persisted store.  Conversion uses the current
 * origin and origin altitude, so the position estimate must already have an
 * origin.  Returns true when at least one valid zone is active; the zone set
 * is disabled when the projected vertex count does not match vertexCount.
 * Does nothing and returns false while FEATURE_GEOZONE is off.
 */
bool geozoneInit(void);

/*
 * Inputs that the navigation task supplies once per update.  Passing NULL
 * restores the all-false defaults.  geozoneUpdate() copies the struct.
 */
void geozoneSetRuntimeFlags(const geozoneRuntimeFlags_t *flags);

/*
 * One 5 Hz detection + action step, official geozoneUpdate()
 * (navigation_geozone.c:1739-1987).  `nowMs` is iNav millis(): the action
 * timeouts, stick-lock windows and the RTH-override window use it.
 */
void geozoneUpdate(uint32_t nowMs);

/* Official isGeozoneActive() (2051). */
bool geozoneIsActive(void);

/* True after a successful geozoneInit() with at least one active zone. */
bool geozoneIsEnabled(void);

/* Official geozoneGetDetectionDistance(). */
uint32_t geozoneGetDetectionDistance(void);

/* Official geozoneUpdateMaxHomeAltitude() (2056-2072). */
void geozoneUpdateMaxHomeAltitude(void);

/*
 * RTH NFZ avoidance, official navigation_geozone.c:1989-2049.  The waypoints
 * are local centimetres in the same frame as the position estimate
 * (northCm/eastCm/altCm, z positive up); altCm is the altitude the path point
 * was planned for (checkPathPointOrSetAlt()).
 *
 * geozoneGetCurrentRthAvoidWaypoint() returns false when no path is active.
 * nav.c consumes these from its RTH_HEAD_HOME phase: it asks
 * geozoneCheckForNFZAtCourse(true) once, then advances with
 * geozoneAdvanceRthAvoidWaypoint()/geoZoneIsLastRthWaypoint().
 *
 * geozoneCheckForNFZAtCourse() return value (official): -1 no way,
 * 0 nothing to avoid, 1 a new avoidance path was installed.
 */
void geozoneResetRTH(void);
void geozoneSetupRTH(void);
bool geozoneRthAvoidInProgress(void);
bool geozoneGetCurrentRthAvoidWaypoint(int32_t *northCm, int32_t *eastCm,
                                       int32_t *altCm);
void geozoneAdvanceRthAvoidWaypoint(void);
bool geoZoneIsLastRthWaypoint(void);
int8_t geozoneCheckForNFZAtCourse(bool isRTH);

/*
 * Official geozoneIsBlockingArming() (2074-2101).  Feature off, not
 * initialised, disabled or no active zone never blocks; inside an EXCLUSIVE
 * zone blocks; inside an INCLUSIVE zone does not; outside every zone with at
 * least one active INCLUSIVE zone blocks.
 */
bool geozoneIsBlockingArming(void);
