#include "nav/fw_autoland.h"

#include "sensors/diagnostics.h"
#include "sensors/rangefinder.h"

/* Optional at link time: targets without the rangefinder sources keep the
 * no-rangefinder iNav behaviour (status NONE). */
__attribute__((weak)) bool rangefinderIsHealthy(void);
__attribute__((weak)) int32_t rangefinderGetLatestAltitude(void);
__attribute__((weak)) hardwareSensorStatus_e getHwRangefinderStatus(void);

#include <stddef.h>
#include <string.h>

#include "config/param.h"

extern uint16_t navWpEnforceAltitudeCm(void) __attribute__((weak));
extern uint16_t navFwLoiterRadiusCm(void) __attribute__((weak));
extern uint16_t fwThrottleFinalApproachPitch2ThrottleMod(void)
    __attribute__((weak));

#define CDEG_FULL 36000L
#define CDEG_HALF 18000L
#define MM_PER_CM 10L
#define SQRT_LIMIT 3037000499LL

#define FW_LAND_APPROACH_LENGTH_DEFAULT 35000L
#define FW_LAND_FINAL_APPROACH_P2T_DEFAULT 100L
#define FW_LAND_GLIDE_ALT_DEFAULT 200L
#define FW_LAND_FLARE_ALT_DEFAULT 150L
#define FW_LAND_FLARE_PITCH_DEFAULT 8L
#define FW_LAND_MAX_TAILWIND_DEFAULT 140L
#define FW_LAND_GLIDE_PITCH_DEFAULT 0L
#define FW_LOITER_RADIUS_DEFAULT 7500L

typedef struct {
    int32_t northCm;
    int32_t eastCm;
    int32_t altCm;
} fwAutolandPoint_t;

static const navFwAutolandConfig_t s_configDefault = {
    .approachLength = FW_LAND_APPROACH_LENGTH_DEFAULT,
    .finalApproachPitchToThrottleMod = FW_LAND_FINAL_APPROACH_P2T_DEFAULT,
    .glideAltitude = FW_LAND_GLIDE_ALT_DEFAULT,
    .flareAltitude = FW_LAND_FLARE_ALT_DEFAULT,
    .flarePitch = FW_LAND_FLARE_PITCH_DEFAULT,
    .maxTailwind = FW_LAND_MAX_TAILWIND_DEFAULT,
    .glidePitch = FW_LAND_GLIDE_PITCH_DEFAULT,
};

static navFwAutolandConfig_t s_config = {
    .approachLength = FW_LAND_APPROACH_LENGTH_DEFAULT,
    .finalApproachPitchToThrottleMod = FW_LAND_FINAL_APPROACH_P2T_DEFAULT,
    .glideAltitude = FW_LAND_GLIDE_ALT_DEFAULT,
    .flareAltitude = FW_LAND_FLARE_ALT_DEFAULT,
    .flarePitch = FW_LAND_FLARE_PITCH_DEFAULT,
    .maxTailwind = FW_LAND_MAX_TAILWIND_DEFAULT,
    .glidePitch = FW_LAND_GLIDE_PITCH_DEFAULT,
};

static navFwAutolandApproach_t s_approach[FW_AUTOLAND_APPROACH_COUNT];

static fwAutolandStage_t s_stage;
static fwAutolandState_t s_subState;
static fwAutolandWaypoint_t s_currentWp;
static fwAutolandPoint_t s_landPos;
static fwAutolandPoint_t s_waypoint[FW_AUTOLAND_WP_COUNT];
static int32_t s_landAltAgl;
static int32_t s_approachAltAgl;
static uint32_t s_bindGeneration;
static bool s_bound;
static uint32_t s_loiterStartMs;
static bool s_loiterStarted;
static uint8_t s_approachIndex;
static int32_t s_landingDirectionCdeg;
static int32_t s_currentBearingCdeg;
static int32_t s_wpInitialDistanceCm;
static int32_t s_wpInitialAltCm;
static bool s_landAborted;
static bool s_landWp;

static int32_t wrapCdeg(int32_t cdeg)
{
    cdeg %= CDEG_FULL;
    if (cdeg < 0) {
        cdeg += CDEG_FULL;
    }
    return cdeg;
}

static int32_t wrapSignedCdeg(int32_t cdeg)
{
    cdeg %= CDEG_FULL;
    if (cdeg > CDEG_HALF) {
        cdeg -= CDEG_FULL;
    } else if (cdeg <= -CDEG_HALF) {
        cdeg += CDEG_FULL;
    }
    return cdeg;
}

static int32_t absI32(int32_t value)
{
    return value < 0 ? -value : value;
}

static int64_t satAddI64(int64_t a, int64_t b)
{
    if (b > 0 && a > INT64_MAX - b) {
        return INT64_MAX;
    }
    if (b < 0 && a < INT64_MIN - b) {
        return INT64_MIN;
    }
    return a + b;
}

static int64_t squareSat(int64_t value)
{
    if (value > SQRT_LIMIT || value < -SQRT_LIMIT) {
        return INT64_MAX;
    }
    return value * value;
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

static int32_t landDistanceCm(const position_t *pos,
                              const fwAutolandPoint_t *point)
{
    int64_t north;
    int64_t east;

    if (pos == NULL || point == NULL || !pos->valid) {
        return 0;
    }
    north = (int64_t)point->northCm - (int64_t)pos->northCm;
    east = (int64_t)point->eastCm - (int64_t)pos->eastCm;
    north = squareSat(north);
    east = squareSat(east);
    if (north == INT64_MAX || east == INT64_MAX) {
        return INT32_MAX;
    }
    return sqrtI64(satAddI64(north, east));
}

static int32_t landBearingCdeg(const position_t *pos,
                               const fwAutolandPoint_t *point)
{
    int64_t north;
    int64_t east;
    int64_t scale;
    q15_t x;
    q15_t y;

    if (pos == NULL || point == NULL || !pos->valid) {
        return 0;
    }
    north = (int64_t)point->northCm - (int64_t)pos->northCm;
    east = (int64_t)point->eastCm - (int64_t)pos->eastCm;
    scale = north < 0 ? -north : north;
    if ((east < 0 ? -east : east) > scale) {
        scale = east < 0 ? -east : east;
    }
    if (scale == 0) {
        return 0;
    }
    x = ratioToQ15(north, scale);
    y = ratioToQ15(east, scale);
    return wrapCdeg(radToCdeg(radAtan2(y, x)));
}

static void farAwayPos(fwAutolandPoint_t *out,
                       const fwAutolandPoint_t *start, int32_t bearingCdeg,
                       int32_t distanceCm)
{
    q15_t sinBearing;
    q15_t cosBearing;

    radSinCos(cdegToRad(wrapSignedCdeg(bearingCdeg)), &sinBearing,
              &cosBearing);
    out->northCm =
        start->northCm + (int32_t)(((int64_t)distanceCm * cosBearing) >> 15);
    out->eastCm =
        start->eastCm + (int32_t)(((int64_t)distanceCm * sinBearing) >> 15);
    out->altCm = start->altCm;
}

static int32_t currentAltitudeCm(const position_t *pos)
{
    if (pos == NULL) {
        return 0;
    }
    return pos->altMm / MM_PER_CM;
}

static void setLandWaypoint(fwAutolandWaypoint_t waypoint,
                            const position_t *pos)
{
    s_currentWp = waypoint;
    s_currentBearingCdeg = landBearingCdeg(pos, &s_waypoint[waypoint]);
    s_wpInitialDistanceCm = landDistanceCm(pos, &s_waypoint[waypoint]);
    s_wpInitialAltCm = currentAltitudeCm(pos);
}

static bool landWaypointReached(const position_t *pos, uint16_t radiusM)
{
    const fwAutolandPoint_t *waypoint = &s_waypoint[s_currentWp];
    int32_t distance = landDistanceCm(pos, waypoint);
    int32_t bearing;

    if ((int64_t)distance <= (int64_t)radiusM * 100) {
        return true;
    }
    bearing = landBearingCdeg(pos, waypoint);
    return absI32(wrapSignedCdeg(bearing - s_currentBearingCdeg)) >
           FW_AUTOLAND_WP_MISS_ANGLE_CDEG;
}

static int32_t approachAltitudeTarget(const position_t *pos)
{
    const fwAutolandPoint_t *waypoint = &s_waypoint[s_currentWp];
    int32_t distance = landDistanceCm(pos, waypoint);
    int32_t farDistance = s_wpInitialDistanceCm;
    int32_t nearDistance = farDistance / 10;
    int64_t numerator;
    int64_t denominator;

    if (farDistance <= 0 || nearDistance == farDistance) {
        return waypoint->altCm;
    }
    if (distance > farDistance) {
        distance = farDistance;
    }
    if (distance < nearDistance) {
        distance = nearDistance;
    }
    numerator = (int64_t)(distance - farDistance) *
                (waypoint->altCm - s_wpInitialAltCm);
    denominator = (int64_t)(nearDistance - farDistance);
    return saturateI32((int64_t)s_wpInitialAltCm + numerator / denominator);
}

static int32_t calcWindDiff(int32_t heading, int32_t windHeading)
{
    return absI32(wrapSignedCdeg(windHeading - heading));
}

static int32_t calcFinalApproachHeading(int32_t approachHeading,
                                        int32_t windAngle)
{
    int32_t windRelToRunway;

    if (approachHeading == 0) {
        return -1;
    }
    windRelToRunway =
        wrapCdeg(windAngle - absI32(approachHeading));
    if (windRelToRunway >= 27000L || windRelToRunway <= 9000L) {
        return wrapCdeg(absI32(approachHeading));
    }
    if (approachHeading > 0) {
        return wrapCdeg(approachHeading + CDEG_HALF);
    }
    return -1;
}

static bool selectLandingHeading(const navFwAutolandApproach_t *approach,
                                 int32_t windSpeedCms, int32_t windAngleCdeg,
                                 int32_t *approachHeadingOut)
{
    int32_t heading1 =
        absI32((int32_t)approach->landApproachHeading1 * 100L);
    int32_t heading2 =
        absI32((int32_t)approach->landApproachHeading2 * 100L);
    int32_t approachHeading = -1;

    if (windSpeedCms < (int32_t)s_config.maxTailwind) {
        if (approach->landApproachHeading1 != 0) {
            approachHeading = heading1;
            s_landingDirectionCdeg = heading1;
        } else if (approach->landApproachHeading2 != 0) {
            approachHeading = heading2;
            s_landingDirectionCdeg = heading2;
        }
    } else {
        int32_t candidate1 =
            calcFinalApproachHeading(heading1, windAngleCdeg);
        int32_t candidate2 =
            calcFinalApproachHeading(heading2, windAngleCdeg);

        if (candidate1 == candidate2 ||
            candidate1 == wrapCdeg(candidate2 + CDEG_HALF)) {
            candidate2 = -1;
        }
        if (candidate1 == -1 && candidate2 >= 0) {
            s_landingDirectionCdeg = candidate2;
            approachHeading = heading2;
        } else if (candidate1 >= 0 && candidate2 == -1) {
            s_landingDirectionCdeg = candidate1;
            approachHeading = heading1;
        } else {
            if (calcWindDiff(candidate1, windAngleCdeg) <
                calcWindDiff(candidate2, windAngleCdeg)) {
                s_landingDirectionCdeg = candidate1;
                approachHeading = heading1;
            } else {
                s_landingDirectionCdeg = candidate2;
                approachHeading = heading2;
            }
        }
    }

    *approachHeadingOut = approachHeading;
    return approachHeading >= 0;
}

static void buildApproachGeometry(int32_t approachHeading)
{
    int32_t finalApproachAlt = s_approachAltAgl / 3 * 2;
    int32_t turnBearing;
    int32_t turnDistance;

    if (s_approach[s_approachIndex].approachDirection ==
        FW_AUTOLAND_APPROACH_DIRECTION_LEFT) {
        turnBearing = wrapCdeg(approachHeading - 9000L);
    } else {
        turnBearing = wrapCdeg(approachHeading + 9000L);
    }

    farAwayPos(&s_waypoint[FW_AUTOLAND_WP_LAND], &s_landPos,
               s_landingDirectionCdeg, (int32_t)s_config.approachLength);
    s_waypoint[FW_AUTOLAND_WP_LAND].altCm =
        s_landAltAgl - finalApproachAlt;

    farAwayPos(&s_waypoint[FW_AUTOLAND_WP_FINAL_APPROACH], &s_landPos,
               wrapCdeg(s_landingDirectionCdeg + CDEG_HALF),
               (int32_t)s_config.approachLength);
    s_waypoint[FW_AUTOLAND_WP_FINAL_APPROACH].altCm = finalApproachAlt;

    turnDistance = (navFwLoiterRadiusCm != NULL
                        ? (int32_t)navFwLoiterRadiusCm()
                        : FW_LOITER_RADIUS_DEFAULT) * 4;
    if ((int32_t)(s_config.approachLength / 2U) > turnDistance) {
        turnDistance = (int32_t)(s_config.approachLength / 2U);
    }
    farAwayPos(&s_waypoint[FW_AUTOLAND_WP_TURN],
               &s_waypoint[FW_AUTOLAND_WP_FINAL_APPROACH], turnBearing,
               turnDistance);
    s_waypoint[FW_AUTOLAND_WP_TURN].altCm = s_approachAltAgl;
}

const navFwAutolandConfig_t *fwAutolandConfigDefault(void)
{
    return &s_configDefault;
}

static void fwAutolandBindCfg(bool force)
{
    uint32_t generation = paramTableGeneration();

    if (!force && s_bound && generation == s_bindGeneration) {
        return;
    }
    if (!s_bound || generation != s_bindGeneration) {
        s_config = s_configDefault;
    }
    s_bindGeneration = generation;
    s_bound = true;
    (void)paramBind("nav_fw_land_approach_length",
                    &s_config.approachLength);
    (void)paramBind("nav_fw_land_glide_alt", &s_config.glideAltitude);
    (void)paramBind("nav_fw_land_flare_alt", &s_config.flareAltitude);
    (void)paramBind("nav_fw_land_flare_pitch", &s_config.flarePitch);
    (void)paramBind("nav_fw_land_max_tailwind", &s_config.maxTailwind);
    (void)paramBind("nav_fw_land_glide_pitch", &s_config.glidePitch);
    if (fwThrottleFinalApproachPitch2ThrottleMod != NULL) {
        s_config.finalApproachPitchToThrottleMod =
            fwThrottleFinalApproachPitch2ThrottleMod();
    } else {
        (void)paramBind("nav_fw_land_final_approach_pitch2throttle_mod",
                        &s_config.finalApproachPitchToThrottleMod);
    }
}

const navFwAutolandConfig_t *fwAutolandConfig(void)
{
    fwAutolandBindCfg(false);
    if (fwThrottleFinalApproachPitch2ThrottleMod != NULL) {
        s_config.finalApproachPitchToThrottleMod =
            fwThrottleFinalApproachPitch2ThrottleMod();
    }
    return &s_config;
}

/*
 * iNav navigation.c:5313-5327.  A healthy rangefinder wins; otherwise the
 * absolute altitude is used.  This tree has no EST_USABLE AGL estimate, so the
 * AGL branch has no counterpart and only the ABS fallback exists.
 */
static int32_t getLandAltitude(const position_t *pos)
{
    if (rangefinderIsHealthy != NULL &&
        rangefinderGetLatestAltitude != NULL && rangefinderIsHealthy() &&
        rangefinderGetLatestAltitude() > RANGEFINDER_OUT_OF_RANGE) {
        return rangefinderGetLatestAltitude();
    }
    return currentAltitudeCm(pos);
}

void fwAutolandConfigReload(void)
{
    fwAutolandBindCfg(true);
}

const navFwAutolandApproach_t *fwAutolandApproach(uint8_t index)
{
    if (index >= FW_AUTOLAND_APPROACH_COUNT) {
        return NULL;
    }
    return &s_approach[index];
}

void resetFwAutolandApproach(int8_t index)
{
    if (index >= 0 && (uint8_t)index < FW_AUTOLAND_APPROACH_COUNT) {
        memset(&s_approach[(uint8_t)index], 0, sizeof(s_approach[0]));
        return;
    }
    memset(s_approach, 0, sizeof(s_approach));
}

bool fwAutolandSetApproach(uint8_t index,
                           const navFwAutolandApproach_t *approach)
{
    if (index >= FW_AUTOLAND_APPROACH_COUNT || approach == NULL) {
        return false;
    }
    s_approach[index] = *approach;
    return true;
}

size_t fwAutolandApproachStorageBlob(uint8_t *out, size_t capacity)
{
    size_t offset = 0;

    if (out == NULL || capacity < FW_AUTOLAND_APPROACH_BLOB_SIZE) {
        return 0;
    }
    for (uint8_t i = 0; i < FW_AUTOLAND_APPROACH_COUNT; ++i) {
        const navFwAutolandApproach_t *a = &s_approach[i];

        out[offset++] = i;
        memcpy(&out[offset], &a->approachAlt, sizeof(a->approachAlt));
        offset += sizeof(a->approachAlt);
        memcpy(&out[offset], &a->landAlt, sizeof(a->landAlt));
        offset += sizeof(a->landAlt);
        out[offset++] = (uint8_t)a->approachDirection;
        memcpy(&out[offset], &a->landApproachHeading1,
               sizeof(a->landApproachHeading1));
        offset += sizeof(a->landApproachHeading1);
        memcpy(&out[offset], &a->landApproachHeading2,
               sizeof(a->landApproachHeading2));
        offset += sizeof(a->landApproachHeading2);
        out[offset++] = a->isSeaLevelRef ? 1U : 0U;
    }
    return offset;
}

bool fwAutolandApproachStorageLoad(const uint8_t *in, size_t length)
{
    if (in == NULL || length != FW_AUTOLAND_APPROACH_BLOB_SIZE) {
        fwAutolandApproachReset();
        return false;
    }
    for (uint8_t i = 0; i < FW_AUTOLAND_APPROACH_COUNT; ++i) {
        size_t offset = (size_t)i * FW_AUTOLAND_APPROACH_WIRE_SIZE;
        navFwAutolandApproach_t a;

        if (in[offset] != i) {
            fwAutolandApproachReset();
            return false;
        }
        memset(&a, 0, sizeof(a));
        memcpy(&a.approachAlt, &in[offset + 1], sizeof(a.approachAlt));
        memcpy(&a.landAlt, &in[offset + 5], sizeof(a.landAlt));
        a.approachDirection = (fwAutolandApproachDirection_e)in[offset + 9];
        memcpy(&a.landApproachHeading1, &in[offset + 10],
               sizeof(a.landApproachHeading1));
        memcpy(&a.landApproachHeading2, &in[offset + 12],
               sizeof(a.landApproachHeading2));
        a.isSeaLevelRef = in[offset + 14] != 0;
        s_approach[i] = a;
    }
    return true;
}

void fwAutolandApproachReset(void)
{
    memset(s_approach, 0, sizeof(s_approach));
}

void fwAutolandReset(void)
{
    s_stage = FW_AUTOLAND_STAGE_NONE;
    s_subState = FW_AUTOLAND_STATE_IDLE;
    s_currentWp = FW_AUTOLAND_WP_TURN;
    memset(&s_landPos, 0, sizeof(s_landPos));
    memset(s_waypoint, 0, sizeof(s_waypoint));
    s_landAltAgl = 0;
    s_approachAltAgl = 0;
    s_loiterStartMs = 0U;
    s_loiterStarted = false;
    s_approachIndex = 0U;
    s_landingDirectionCdeg = -1;
    s_currentBearingCdeg = 0;
    s_wpInitialDistanceCm = 0;
    s_wpInitialAltCm = 0;
    s_landAborted = false;
    s_landWp = false;
}

void fwAutolandStart(int32_t landNorthCm, int32_t landEastCm, int32_t landAltCm,
                     uint8_t approachIndex, int32_t landAltAgl,
                     int32_t approachAltAgl, uint32_t nowMs)
{
    (void)nowMs;
    fwAutolandConfigReload();
    s_landPos.northCm = landNorthCm;
    s_landPos.eastCm = landEastCm;
    s_landPos.altCm = landAltCm;
    s_approachIndex =
        approachIndex < FW_AUTOLAND_APPROACH_COUNT ? approachIndex : 0U;
    s_landAltAgl = landAltAgl;
    s_approachAltAgl = approachAltAgl;
    s_loiterStartMs = 0U;
    s_loiterStarted = false;
    s_landingDirectionCdeg = -1;
    s_landAborted = false;
    s_landWp = true;
    s_currentWp = FW_AUTOLAND_WP_TURN;
    s_subState = FW_AUTOLAND_STATE_IDLE;
    s_stage = FW_AUTOLAND_STAGE_CLIMB_TO_LOITER;
}

void fwAutolandAbort(void)
{
    if (s_stage == FW_AUTOLAND_STAGE_NONE ||
        s_stage == FW_AUTOLAND_STAGE_FINISHED ||
        s_stage == FW_AUTOLAND_STAGE_ABORT) {
        return;
    }
    s_landAborted = true;
    s_subState = FW_AUTOLAND_STATE_IDLE;
    s_stage = FW_AUTOLAND_STAGE_ABORT;
}

fwAutolandStage_t fwAutolandStage(void)
{
    return s_stage;
}

bool fwAutolandWaypointPosition(fwAutolandWaypoint_t which, int32_t *northCm,
                                int32_t *eastCm, int32_t *altCm)
{
    if (which >= FW_AUTOLAND_WP_COUNT) {
        return false;
    }
    if (northCm != NULL) {
        *northCm = s_waypoint[which].northCm;
    }
    if (eastCm != NULL) {
        *eastCm = s_waypoint[which].eastCm;
    }
    if (altCm != NULL) {
        *altCm = s_waypoint[which].altCm;
    }
    return true;
}

static void clearOutput(fwAutolandOutput_t *out, bool active)
{
    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));
    out->active = active;
    out->stage = s_stage;
    out->subState = s_subState;
    out->currentWaypoint = s_currentWp;
    out->landingDirectionCdeg = s_landingDirectionCdeg;
}

fwAutolandStage_t fwAutolandUpdate(const position_t *pos, bool windValid,
                                   int32_t windSpeedCms, int32_t windCourseCdeg,
                                   uint32_t nowMs, bool landingDetected,
                                   uint16_t wpRadiusM,
                                   fwAutolandOutput_t *out)
{
    const navFwAutolandApproach_t *approach;
    int32_t altitudeCm;
    int32_t approachHeading;

    if (out == NULL) {
        return s_stage;
    }
    clearOutput(out, false);

    if (pos == NULL || !pos->valid || s_stage == FW_AUTOLAND_STAGE_NONE ||
        s_stage == FW_AUTOLAND_STAGE_ABORT) {
        return s_stage;
    }

    altitudeCm = currentAltitudeCm(pos);
    out->landingDirectionCdeg = s_landingDirectionCdeg;

    if (landingDetected &&
        (s_stage == FW_AUTOLAND_STAGE_APPROACH ||
         s_stage == FW_AUTOLAND_STAGE_GLIDE ||
         s_stage == FW_AUTOLAND_STAGE_FLARE)) {
        s_stage = FW_AUTOLAND_STAGE_FINISHED;
        s_subState = FW_AUTOLAND_STATE_IDLE;
        clearOutput(out, false);
        /* iNav keeps NAV_MOTOR_STOP_OR_IDLE while LANDING_DETECTED is set. */
        out->throttleIdle = true;
        return s_stage;
    }

    out->active = true;

    switch (s_stage) {
    case FW_AUTOLAND_STAGE_CLIMB_TO_LOITER:
        if (!s_loiterStarted) {
            s_loiterStarted = true;
            s_loiterStartMs = nowMs;
        }
        {
            /*
             * navigation.c:2357-2360: waypoint_enforce_altitude replaces the
             * 150 cm tolerance when it is configured.
             */
            int32_t enforceCm = navWpEnforceAltitudeCm != NULL
                                    ? (int32_t)navWpEnforceAltitudeCm()
                                    : 0;
            int32_t tolerance = enforceCm > 0 ? enforceCm
                                              : FW_LAND_LOITER_ALT_TOLERANCE;

            if (absI32(altitudeCm - s_approachAltAgl) < tolerance) {
                s_subState = FW_AUTOLAND_STATE_LOITER;
                s_stage = FW_AUTOLAND_STAGE_LOITER;
            }
        }
        out->targetHeadingCdeg = landBearingCdeg(pos, &s_landPos);
        out->haveAltitudeTarget = true;
        out->targetAltCm = s_approachAltAgl;
        break;

    case FW_AUTOLAND_STAGE_LOITER:
        out->targetHeadingCdeg = landBearingCdeg(pos, &s_landPos);
        out->haveAltitudeTarget = true;
        out->targetAltCm = s_approachAltAgl;
        if (!s_loiterStarted) {
            s_loiterStarted = true;
            s_loiterStartMs = nowMs;
        }
        if ((uint32_t)(nowMs - s_loiterStartMs) >=
            (uint32_t)FW_LAND_LOITER_MIN_TIME_MS) {
            approach = fwAutolandApproach(s_approachIndex);
            if (windValid && approach != NULL &&
                selectLandingHeading(approach, windSpeedCms,
                                     wrapCdeg(windCourseCdeg + CDEG_HALF),
                                     &approachHeading)) {
                buildApproachGeometry(approachHeading);
                setLandWaypoint(FW_AUTOLAND_WP_TURN, pos);
                s_subState = FW_AUTOLAND_STATE_DOWNWIND;
                s_stage = FW_AUTOLAND_STAGE_APPROACH;
                out->targetHeadingCdeg =
                    landBearingCdeg(pos, &s_waypoint[s_currentWp]);
                out->currentWaypoint = s_currentWp;
            } else {
                s_loiterStartMs = nowMs;
            }
        }
        break;

    case FW_AUTOLAND_STAGE_APPROACH:
        if (altitudeCm <= s_landAltAgl + (int32_t)s_config.glideAltitude) {
            s_subState = FW_AUTOLAND_STATE_GLIDE;
            s_stage = FW_AUTOLAND_STAGE_GLIDE;
            out->stage = s_stage;
            out->subState = s_subState;
            out->targetHeadingCdeg = s_landingDirectionCdeg;
            out->havePitchOverride = true;
            out->pitchOverrideDdeg =
                (int16_t)((int16_t)s_config.glidePitch * 10);
            out->throttleIdle = true;
        } else {
            if (landWaypointReached(pos, wpRadiusM)) {
                if (s_currentWp == FW_AUTOLAND_WP_TURN) {
                    setLandWaypoint(FW_AUTOLAND_WP_FINAL_APPROACH, pos);
                    s_subState = FW_AUTOLAND_STATE_BASE_LEG;
                } else if (s_currentWp ==
                           FW_AUTOLAND_WP_FINAL_APPROACH) {
                    setLandWaypoint(FW_AUTOLAND_WP_LAND, pos);
                    s_subState = FW_AUTOLAND_STATE_FINAL_APPROACH;
                }
            }
            out->targetHeadingCdeg =
                landBearingCdeg(pos, &s_waypoint[s_currentWp]);
            out->haveAltitudeTarget = true;
            out->targetAltCm = approachAltitudeTarget(pos);
        }
        break;

    case FW_AUTOLAND_STAGE_GLIDE:
        /* iNav navigation.c:2526-2529: GLIDE -> FLARE requires
         * getHwRangefinderStatus() == HW_SENSOR_OK in addition to the height
         * test.  Without a detected or healthy rangefinder the glide continues
         * until LANDING_DETECTED (navigation.c:2521-2523). */
        if (getHwRangefinderStatus != NULL &&
            getHwRangefinderStatus() == HW_SENSOR_OK &&
            getLandAltitude(pos) <=
                s_landAltAgl + (int32_t)s_config.flareAltitude) {
            s_subState = FW_AUTOLAND_STATE_FLARE;
            s_stage = FW_AUTOLAND_STAGE_FLARE;
        }
        out->stage = s_stage;
        out->subState = s_subState;
        out->targetHeadingCdeg = s_landingDirectionCdeg;
        out->havePitchOverride = true;
        out->pitchOverrideDdeg =
            (int16_t)((int16_t)s_config.glidePitch * 10);
        out->throttleIdle = true;
        break;

    case FW_AUTOLAND_STAGE_FLARE:
        out->targetHeadingCdeg = s_landingDirectionCdeg;
        out->havePitchOverride = true;
        out->pitchOverrideDdeg =
            (int16_t)((int16_t)s_config.flarePitch * 10);
        out->throttleIdle = true;
        break;

    case FW_AUTOLAND_STAGE_FINISHED:
    case FW_AUTOLAND_STAGE_NONE:
    case FW_AUTOLAND_STAGE_ABORT:
    default:
        out->active = false;
        break;
    }

    out->stage = s_stage;
    out->subState = s_subState;
    out->currentWaypoint = s_currentWp;
    out->landingDirectionCdeg = s_landingDirectionCdeg;
    return s_stage;
}
