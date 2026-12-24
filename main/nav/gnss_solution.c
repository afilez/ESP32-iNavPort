/*
 * Single-owner GNSS solution pipeline.
 *
 * Reference: iNav 8.0 src/main/io/gps.c:353-428 (driver -> solution copy,
 * validity rule), 555-610 (RUNNING/LOST_COMMUNICATION/INITIALIZING), and
 * gps_private.h:24-31 (GPS_TIMEOUT, GPS_INIT_DELAY).
 */

#include "nav/gnss_solution.h"

#include "config/feature_map.h"
#include "config/param.h"
#include "config/pg.h"
#include "fc/runtime_config.h"
#include "platform.h"

#include <stddef.h>
#include <string.h>

/* Host targets that do not link pg.c resolve the live GPS config here. */
__attribute__((weak)) gpsConfig_t gpsConfig;

static bool s_gpsConfigBound;
static uint32_t s_gpsConfigBindGeneration;

void gpsConfigEnsureBound(void)
{
    uint32_t generation = paramTableGeneration();

    if (s_gpsConfigBound && generation == s_gpsConfigBindGeneration) {
        return;
    }
    s_gpsConfigBindGeneration = generation;
    s_gpsConfigBound = true;
    (void)paramBind("gps_provider", &gpsConfig.provider);
    (void)paramBind("gps_sbas_mode", &gpsConfig.sbasMode);
    (void)paramBind("gps_auto_config", &gpsConfig.autoConfig);
    (void)paramBind("gps_auto_baud", &gpsConfig.autoBaud);
    (void)paramBind("gps_dyn_model", &gpsConfig.dynModel);
    (void)paramBind("gps_ublox_use_galileo", &gpsConfig.ubloxGalileo);
    (void)paramBind("gps_ublox_use_beidou", &gpsConfig.ubloxBeidou);
    (void)paramBind("gps_ublox_use_glonass", &gpsConfig.ubloxGlonass);
    (void)paramBind("gps_min_sats", &gpsConfig.gpsMinSats);
    (void)paramBind("gps_ublox_nav_hz", &gpsConfig.ubloxNavHz);
    (void)paramBind("gps_auto_baud_max_supported", &gpsConfig.autoBaudMax);
}

/* Targets that do not link feature_map.c resolve this to NULL. */
__attribute__((weak)) bool feature(uint32_t mask);

/* N3 estimator producer; host suites without it resolve to NULL. */
__attribute__((weak)) bool updateEstimatedGPSFix(gnssFix_t *fix,
                                                uint32_t nowMs);
__attribute__((weak)) void gpsFixEstimatorReset(void);

/*
 * HIL state, read only by gnssSolutionTick().  iNav gps.c:541-553 keys the
 * HIL bypass on ARMING_FLAG(SIMULATOR_MODE_HITL) and HITL_GPS_TIMEOUT; host
 * suites that do not link fc/hil.c resolve both to NULL and keep the normal
 * protocol timeout, exactly as before.
 */
__attribute__((weak)) bool hilIsActive(void);
__attribute__((weak)) uint16_t hilGetSimulatorFlags(void);

#define GNSS_INIT_DELAY_MS 500U

#define GNSS_EPE_UNKNOWN 9999U
#define GNSS_HDOP_UNKNOWN 9999U

typedef enum {
    GNSS_STATE_RUNNING = 0,
    GNSS_STATE_LOST,
    GNSS_STATE_INITIALIZING,
} gnssState_t;

static gnssFix_t s_driver;
static gnssFix_t s_published;
static bool s_haveDriver;
static bool s_havePublished;
static bool s_communication;

/* HIL is an alternate GNSS source.  While s_hilOwns is true the real driver
 * writes and the real publish path are ignored, so the published solution can
 * never alternate between a HIL fix and a real no-fix/position.  Ownership is
 * ended explicitly by gnssSolutionHilReset() (HIL entry/exit/timeout hook). */
static gnssFix_t s_hil;
static bool s_haveHil;
static bool s_hilOwns;

static uint32_t s_lastMessageMs;
static uint32_t s_lastLastMs;
static uint32_t s_lastStateSwitchMs;
static gnssState_t s_state = GNSS_STATE_INITIALIZING;

static void (*s_restartFn)(void);

static gnssStats_t s_stats;

static void resetSolution(gnssFix_t *fix)
{
    fix->ephCm = GNSS_EPE_UNKNOWN;
    fix->epvCm = GNSS_EPE_UNKNOWN;
    fix->hdop = GNSS_HDOP_UNKNOWN;
    fix->satellites = 0;
    fix->fixType = 0;
    fix->valid = false;
    fix->validVelNE = false;
    fix->validVelD = false;
    fix->validEPE = false;
    fix->validTime = false;
}

static uint8_t minSatelliteCount(void)
{
    return gpsConfig.gpsMinSats;
}

/* iNav gps.c:368-391: the estimate sentinel wins over the measured fix bit. */
static void publishFixState(const gnssFix_t *fix, int32_t minSats)
{
    if (fix->satellites == 99U) {
        ENABLE_STATE(GPS_ESTIMATED_FIX);
        DISABLE_STATE(GPS_FIX);
    } else {
        DISABLE_STATE(GPS_ESTIMATED_FIX);
        if (fix->fixType == 2U && fix->satellites >= (uint8_t)minSats) {
            ENABLE_STATE(GPS_FIX);
        } else {
            DISABLE_STATE(GPS_FIX);
        }
    }
}

static bool applyEstimator(gnssFix_t *fix, uint32_t nowMs)
{
    return updateEstimatedGPSFix != NULL &&
           updateEstimatedGPSFix(fix, nowMs);
}

void gnssSolutionReset(void)
{
    gpsConfigEnsureBound();
    resetSolution(&s_driver);
    resetSolution(&s_published);
    DISABLE_STATE(GPS_FIX);
    DISABLE_STATE(GPS_ESTIMATED_FIX);
    if (gpsFixEstimatorReset != NULL) {
        gpsFixEstimatorReset();
    }
    s_havePublished = true;
    s_communication = false;
    s_state = GNSS_STATE_INITIALIZING;
}

void gnssSolutionWriteDriver(const gnssFix_t *fix)
{
    if (fix == NULL || s_hilOwns) {
        return;
    }
    s_driver = *fix;
    s_haveDriver = true;
}

void gnssSolutionSetProtocolTimeout(uint32_t nowMs)
{
    s_lastLastMs = s_lastMessageMs;
    s_lastMessageMs = nowMs;
}

void gnssSolutionSetRestart(void (*fn)(void))
{
    s_restartFn = fn;
}

/*
 * Common publish body for both GNSS sources.  iNav gps.c:353-360 runs the
 * estimator after the driver copy, and gps.c:368-391 derives GPS_FIX from the
 * copied solution; the source only changes which buffer is copied.
 */
static void publishSource(const gnssFix_t *source, uint32_t nowMs,
                          bool timeout)
{
    int32_t minSats;

    gpsConfigEnsureBound();
    if (nowMs < GNSS_BOOT_DELAY_MS) {
        return;
    }

    minSats = (int32_t)minSatelliteCount();

    s_published = *source;
    s_published.valid = s_published.fixType == 2U &&
                        s_published.satellites >= (uint8_t)minSats;
    if (!s_published.valid) {
        s_published.validVelNE = false;
        s_published.validVelD = false;
        s_published.validEPE = false;
    }

    if (!timeout) {
        gnssSolutionSetProtocolTimeout(nowMs);
        s_stats.lastMessageDt = (uint16_t)(s_lastMessageMs - s_lastLastMs);
        s_published.timestampMs = s_lastMessageMs;
        s_communication = true;
    }

    (void)applyEstimator(&s_published, nowMs);
    publishFixState(&s_published, minSats);

    s_havePublished = true;
}

void gnssSolutionPublish(bool timeout)
{
    if (s_hilOwns) {
        return;
    }
    publishSource(&s_driver, platformMillis(), timeout);
}

void gnssSolutionWriteHil(const gnssFix_t *fix)
{
    if (fix == NULL) {
        return;
    }
    s_hil = *fix;
    s_haveHil = true;
    s_hilOwns = true;
}

void gnssSolutionPublishHil(bool timeout)
{
    if (!s_hilOwns || !s_haveHil) {
        return;
    }
    publishSource(&s_hil, platformMillis(), timeout);
}

void gnssSolutionHilReset(void)
{
    bool hadHil = s_hilOwns;

    memset(&s_hil, 0, sizeof(s_hil));
    s_haveHil = false;
    s_hilOwns = false;

    /*
     * Entry without a HIL GPS block must not disturb a live real solution.
     * Only a source that actually owned the published solution is invalidated.
     * When it did, drop the HIL position, not just its valid bit: MSP_RAW_GPS
     * and other readers copy lat/lon without checking valid, so keeping them
     * would leave a HIL ghost after the session ends.
     */
    if (!hadHil) {
        return;
    }
    memset(&s_published, 0, sizeof(s_published));
    resetSolution(&s_published);
    DISABLE_STATE(GPS_FIX);
    DISABLE_STATE(GPS_ESTIMATED_FIX);
    s_communication = false;
    s_havePublished = true;
}

bool gnssGetFix(gnssFix_t *out)
{
    uint32_t age;

    if (out == NULL || !s_havePublished) {
        return false;
    }
    *out = s_published;
    age = platformMillis() - s_published.timestampMs;
    out->valid = s_published.valid && age <= GPS_TIMEOUT_MS;
    return true;
}

bool gnssSolutionHasCommunication(void)
{
    /* iNav gps.c:392-395 sets SENSOR_GPS on non-timeout data; gps.c:583
       clears it when the protocol timeout fires. */
    return s_communication;
}

uint8_t gnssSolutionHwStatus(void)
{
    /* iNav diagnostics.c:178-196; isGPSHealthy() is always true (gps.c:642). */
    if (feature == NULL || !feature(FEATURE_GPS)) {
        return 0U;
    }
    if (gnssSolutionHasCommunication()) {
        return 1U;
    }
    if (gnssStatsSnapshot().timeouts > 4U) {
        return 2U;
    }
    return 0U;
}

bool gnssSolutionGetDriver(gnssFix_t *out)
{
    if (out == NULL || !s_haveDriver) {
        return false;
    }
    *out = s_driver;
    return true;
}

void gnssSolutionTick(void)
{
    uint32_t nowMs = platformMillis();
    int32_t minSats;

    gpsConfigEnsureBound();
    if (nowMs < GNSS_BOOT_DELAY_MS) {
        s_communication = false;
        s_published.fixType = 0U;
        s_published.valid = false;
        return;
    }

    /*
     * iNav gps.c:541-553: under HITL the GPS task owns the solution, so
     * gpsUpdate() skips the protocol timeout and every reset.  HITL_GPS_TIMEOUT
     * selects the timeout path instead.  The project's consumers age the
     * solution by timestampMs, which iNav does not have, so the held solution
     * is stamped "now" while HIL owns it.
     */
    if (hilIsActive != NULL && hilIsActive()) {
        if (hilGetSimulatorFlags != NULL &&
            (hilGetSimulatorFlags() & HIL_FLAG_GPS_TIMEOUT) != 0U) {
            /* iNav assigns gpsStats.timeouts = 5 here; this tree only exposes
             * an increment, so the HIL timeout counts once (declared
             * divergence, no functional effect). */
            gnssStatsTimeout();
            s_state = GNSS_STATE_LOST;
            s_lastStateSwitchMs = nowMs;
            s_communication = false;
            resetSolution(&s_published);
            if (applyEstimator(&s_published, nowMs) &&
                s_published.fixType == 2U) {
                s_published.timestampMs = nowMs;
            }
            publishFixState(&s_published, (int32_t)minSatelliteCount());
            return;
        }
        s_state = GNSS_STATE_RUNNING;
        s_lastStateSwitchMs = nowMs;
        s_communication = true;
        s_published.timestampMs = nowMs;
        return;
    }

    switch (s_state) {
    case GNSS_STATE_RUNNING:
        if ((nowMs - s_lastMessageMs) > GPS_TIMEOUT_MS) {
            s_communication = false;
            s_state = GNSS_STATE_LOST;
            s_lastStateSwitchMs = nowMs;
        }
        break;

    case GNSS_STATE_LOST:
        gnssStatsTimeout();
        s_state = GNSS_STATE_INITIALIZING;
        s_lastStateSwitchMs = nowMs;
        break;

    case GNSS_STATE_INITIALIZING:
        if ((nowMs - s_lastStateSwitchMs) >= GNSS_INIT_DELAY_MS) {
            gnssSolutionReset();
            if (s_restartFn != NULL) {
                s_restartFn();
            }
            gnssSolutionSetProtocolTimeout(nowMs);
            s_state = GNSS_STATE_RUNNING;
            s_lastStateSwitchMs = nowMs;
        }
        break;

    default:
        s_state = GNSS_STATE_RUNNING;
        s_lastStateSwitchMs = nowMs;
        break;
    }

    minSats = (int32_t)minSatelliteCount();
    if (!s_communication) {
        /* iNav gps.c:430-444 resets, then gps.c:596-598 estimates on every
         * update without SENSOR_GPS.  A stopped estimate must leave no fix. */
        resetSolution(&s_published);
        if (applyEstimator(&s_published, nowMs) &&
            s_published.fixType == 2U) {
            /* The 1 s project age gate needs a fresh timestamp; iNav has none
             * and gnssSolutionHasCommunication() deliberately stays false. */
            s_published.timestampMs = nowMs;
        }
        publishFixState(&s_published, minSats);
    }
}

gnssStats_t gnssStatsSnapshot(void)
{
    return s_stats;
}

void gnssStatsError(void)
{
    s_stats.errors++;
}

void gnssStatsPacket(void)
{
    s_stats.packetCount++;
}

void gnssStatsTimeout(void)
{
    s_stats.timeouts++;
}
