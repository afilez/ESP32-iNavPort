/*
 * P10 - fixed-wing advanced autoland.
 *
 * Provenance: iNav 8.0
 *   navigation/navigation.h:70-115 (navFwAutolandApproach_t,
 *   navFwAutolandConfig_t, fwAutolandWaypoint_t, fwAutolandState_t),
 *   navigation/navigation.c:97-110 (the two PG blocks and their reset
 *   templates), navigation.c:2270-2450 (LOITER/APPROACH/GLIDE/FLARE and the
 *   approach geometry), navigation.c:5008-5090 (reset and helpers) and
 *   navigation/navigation_fixedwing.c:655-680 (the glide/flare pitch
 *   override).
 *
 * The project exposes the seven navFwAutolandConfig_t fields as global
 * PG-group-2026 parameters (task 8.4).  This module keeps the iNav-shaped
 * struct and loads it from those parameters instead of registering a second
 * parameter block.  The approach array is the iNav PG array: nine entries
 * (MAX_SAFE_HOMES == 0 + 9) that start zeroed and are written through the
 * same MSP2_INAV_SET_FW_APPROACH-equivalent setter.
 *
 * Everything here is integer arithmetic in centimetres, centidegrees and
 * centimetres per second.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "fixed.h"
#include "nav/position.h"

/*
 * navigation/navigation.h:74: MAX_FW_LAND_APPOACH_SETTINGS = MAX_SAFE_HOMES + 9.
 * iNav 8.0 builds with USE_SAFE_HOME (target/common.h:160), so MAX_SAFE_HOMES
 * is 8 and the array has 17 slots: 0..7 for safehome approaches, 8..16 for
 * mission approaches.  The Configurator's FwApproachCollection uses the same
 * 17 entries (js/fwApproachCollection.js), and its load chain requests index
 * 0..16 before MSP_WP.  Keep the full iNav width even though this firmware has
 * no safehome store (see the MSP handler).
 */
#define FW_AUTOLAND_APPROACH_COUNT 17U

/* iNav PG_FW_AUTOLAND_APPROACH_CONFIG is persisted independently of the
 * mission list.  The storage block uses the same 15-byte wire record as
 * MSP2_INAV_FW_APPROACH so the Configurator and storage cannot drift. */
#define FW_AUTOLAND_APPROACH_WIRE_SIZE 15U
#define FW_AUTOLAND_APPROACH_BLOB_SIZE \
    (FW_AUTOLAND_APPROACH_COUNT * FW_AUTOLAND_APPROACH_WIRE_SIZE)

/*
 * navigation.c:1734-1738: the first mission's approach configuration starts
 * after the safehome slots (base 8 + mission 0).
 */
#define FW_AUTOLAND_MISSION_APPROACH_BASE 8U

/* navigation.c constants, same values. */
#define FW_LAND_LOITER_ALT_TOLERANCE 150L    /* cm */
#define FW_LAND_LOITER_MIN_TIME_MS   30000L  /* 30000000 us */

/* navigation.c:2859: default relative-bearing miss limit, 100 deg. */
#define FW_AUTOLAND_WP_MISS_ANGLE_CDEG 10000L

/* navigation/navigation.h:78-81 */
typedef enum {
    FW_AUTOLAND_APPROACH_DIRECTION_LEFT = 0,
    FW_AUTOLAND_APPROACH_DIRECTION_RIGHT = 1
} fwAutolandApproachDirection_e;

/* navigation/navigation.h:83-91 */
typedef enum {
    FW_AUTOLAND_STATE_IDLE,
    FW_AUTOLAND_STATE_LOITER,
    FW_AUTOLAND_STATE_DOWNWIND,
    FW_AUTOLAND_STATE_BASE_LEG,
    FW_AUTOLAND_STATE_FINAL_APPROACH,
    FW_AUTOLAND_STATE_GLIDE,
    FW_AUTOLAND_STATE_FLARE
} fwAutolandState_t;

/* navigation/navigation_private.h:378-383 */
typedef enum {
    FW_AUTOLAND_WP_TURN,
    FW_AUTOLAND_WP_FINAL_APPROACH,
    FW_AUTOLAND_WP_LAND,
    FW_AUTOLAND_WP_COUNT
} fwAutolandWaypoint_t;

/*
 * The navigation FSM stages owned by 10.1, in iNav order
 * (navigation_private.h:295-301 / navigation.c:1052-1188):
 * CLIMB_TO_LOITER -> LOITER -> APPROACH -> GLIDE -> FLARE -> FINISHED,
 * plus ABORT.
 */
typedef enum {
    FW_AUTOLAND_STAGE_NONE = 0,
    FW_AUTOLAND_STAGE_CLIMB_TO_LOITER,
    FW_AUTOLAND_STAGE_LOITER,
    FW_AUTOLAND_STAGE_APPROACH,
    FW_AUTOLAND_STAGE_GLIDE,
    FW_AUTOLAND_STAGE_FLARE,
    FW_AUTOLAND_STAGE_FINISHED,
    FW_AUTOLAND_STAGE_ABORT
} fwAutolandStage_t;

/* navigation/navigation.h:91-98 */
typedef struct {
    int32_t approachAlt;
    int32_t landAlt;
    bool isSeaLevelRef;
    fwAutolandApproachDirection_e approachDirection;
    int16_t landApproachHeading1;
    int16_t landApproachHeading2;
} navFwAutolandApproach_t;

/*
 * navigation/navigation.h:102-111.  iNav declares flarePitch as uint8_t even
 * though settings.yaml gives it -15..45; this project's global parameter is
 * I32, so the mirror uses int8_t to keep the signed range usable.  This is
 * the only field-type deviation and it is recorded in the learnings.
 */
typedef struct {
    uint32_t approachLength;
    uint16_t finalApproachPitchToThrottleMod;
    uint16_t glideAltitude;
    uint16_t flareAltitude;
    int8_t flarePitch;
    uint16_t maxTailwind;
    int8_t glidePitch;
} navFwAutolandConfig_t;

/*
 * Output of one FSM step.  The navigation layer feeds roll to the 8.3
 * controller, the altitude target to the 8.1 controller and the pitch
 * override/land-throttle to the 8.2 composition.  The autoland module never
 * writes a servo or a PWM pulse.
 */
typedef struct {
    bool active;
    fwAutolandStage_t stage;
    fwAutolandState_t subState;
    fwAutolandWaypoint_t currentWaypoint;
    int32_t targetHeadingCdeg;
    bool haveAltitudeTarget;
    int32_t targetAltCm;
    bool holdCurrentAlt;
    bool havePitchOverride;
    int16_t pitchOverrideDdeg;   /* nose-up positive, like fw_altitude */
    bool landThrottle;
    /*
     * iNav enables NAV_MOTOR_STOP_OR_IDLE in GLIDE/FLARE and while
     * STATE(LANDING_DETECTED) is set (navigation_fixedwing.c:663-669).
     * Those states carry no NAV_CTL_ALT, so the pitch/throttle composition
     * must be bypassed and the motor driven to idle/0.
     */
    bool throttleIdle;
    int32_t landingDirectionCdeg;
} fwAutolandOutput_t;

/* iNav's PG reset template (navigation.c:102-109). */
const navFwAutolandConfig_t *fwAutolandConfigDefault(void);

/* The live mirror, loaded from the global nav_fw_land_* parameters. */
const navFwAutolandConfig_t *fwAutolandConfig(void);

/* Reload the mirror from the global parameters (call when autoland starts). */
void fwAutolandConfigReload(void);

/* The approach array; NULL for an out-of-range index. */
const navFwAutolandApproach_t *fwAutolandApproach(uint8_t index);

/*
 * iNav resetFwAutolandApproach(): index < 0 clears every entry, otherwise the
 * one entry.  The waypoint set/load paths call this through a weak symbol so a
 * new mission cannot keep stale approach geometry.
 */
void resetFwAutolandApproach(int8_t index);

/* The MSP2_INAV_SET_FW_APPROACH write path (fc_msp.c:3314-3334). */
bool fwAutolandSetApproach(uint8_t index, const navFwAutolandApproach_t *approach);

/* Persist/restore the 17-entry approach array (iNav PG 1037). */
size_t fwAutolandApproachStorageBlob(uint8_t *out, size_t capacity);
bool fwAutolandApproachStorageLoad(const uint8_t *in, size_t length);
void fwAutolandApproachReset(void);

/* Clear the runtime landing state only (navigation.c:5013-5022). */
void fwAutolandReset(void);

/*
 * Enter the landing sequence at land position (local cm, relative to home)
 * using approach[index].  landAltAgl/approachAltAgl are the approach-config
 * altitudes resolved against home as iNav does at navigation.c:1750-1751.
 */
void fwAutolandStart(int32_t landNorthCm, int32_t landEastCm, int32_t landAltCm,
                     uint8_t approachIndex, int32_t landAltAgl,
                     int32_t approachAltAgl, uint32_t nowMs);

/*
 * One FSM step.  `windValid`/`windSpeedCms`/`windCourseCdeg` feed iNav's
 * LOITER heading selection; `landingDetected` is the STATE(LANDING_DETECTED)
 * event (task 10.2 owns the detector, 10.1 accepts the event); `wpRadiusM` is
 * the arrival radius used by the project's mission model.
 */
fwAutolandStage_t fwAutolandUpdate(const position_t *pos, bool windValid,
                                   int32_t windSpeedCms, int32_t windCourseCdeg,
                                   uint32_t nowMs, bool landingDetected,
                                   uint16_t wpRadiusM,
                                   fwAutolandOutput_t *out);

void fwAutolandAbort(void);
fwAutolandStage_t fwAutolandStage(void);

bool fwAutolandWaypointPosition(fwAutolandWaypoint_t which, int32_t *northCm,
                                int32_t *eastCm, int32_t *altCm);
