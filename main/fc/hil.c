#include "fc/hil.h"

#include <string.h>

#include "platform.h"

typedef struct {
    bool     have;
    uint32_t timestampMs;
} hilStamp_t;

/* The output layer owns the arm state; HIL only asks it to disarm.  Narrow
 * test binaries link hil.c without rc_output.c, so the hook is weak. */
extern void rcOutputHilSetActive(bool active) __attribute__((weak));

/* The GNSS pipeline owns HIL source ownership; hil.c only signals session
 * boundaries.  Weak so narrow test binaries and other HIL users still link. */
extern void gnssSolutionHilReset(void) __attribute__((weak));

static bool s_active;
/* A timeout exit leaves the outputs untouched; the next live frame must resume
 * the session without driving the O3 disarm/rearm hook again. */
static bool s_resumeAfterTimeout;
static uint32_t s_lastLiveMs;
static uint32_t s_timeoutCount;
static hilStamp_t s_imuStamp;
static hilStamp_t s_baroStamp;
static hilStamp_t s_magStamp;
static hilStamp_t s_vbatStamp;
static hilStamp_t s_airspeedStamp;
static hilStamp_t s_rcStamp;
static hilStamp_t s_truthStamp;

static imuSample_t s_imu;
static baroSample_t s_baro;
static magNormalizedSample_t s_mag;
static hilAttitudeTruth_t s_truth;
static uint8_t s_vbatDeciVolt;
static uint16_t s_airspeedCms;
static uint16_t s_simulatorFlags;
static uint16_t s_rc[HIL_RC_CHANNELS];
static uint8_t s_rcCount;

static void clearSamples(void)
{
    memset(&s_imuStamp, 0, sizeof(s_imuStamp));
    memset(&s_baroStamp, 0, sizeof(s_baroStamp));
    memset(&s_magStamp, 0, sizeof(s_magStamp));
    memset(&s_vbatStamp, 0, sizeof(s_vbatStamp));
    memset(&s_airspeedStamp, 0, sizeof(s_airspeedStamp));
    memset(&s_rcStamp, 0, sizeof(s_rcStamp));
    memset(&s_truthStamp, 0, sizeof(s_truthStamp));
    memset(&s_imu, 0, sizeof(s_imu));
    memset(&s_baro, 0, sizeof(s_baro));
    memset(&s_mag, 0, sizeof(s_mag));
    memset(&s_truth, 0, sizeof(s_truth));
    s_vbatDeciVolt = 0;
    s_airspeedCms = 0;
    s_simulatorFlags = 0;
    memset(s_rc, 0, sizeof(s_rc));
    s_rcCount = 0;
}

static bool isFreshWithin(const hilStamp_t *stamp, uint32_t nowMs,
                          uint32_t maxAgeMs)
{
    return stamp->have && (uint32_t)(nowMs - stamp->timestampMs) <= maxAgeMs;
}

static bool isFresh(const hilStamp_t *stamp, uint32_t nowMs)
{
    return isFreshWithin(stamp, nowMs, HIL_SAMPLE_TIMEOUT_MS);
}

void hilInit(void)
{
    s_active = false;
    s_resumeAfterTimeout = false;
    s_lastLiveMs = 0;
    s_timeoutCount = 0;
    clearSamples();
}

static void notifyGnssHilReset(void)
{
    if (gnssSolutionHilReset != NULL) {
        gnssSolutionHilReset();
    }
}

bool hilSetActive(bool active)
{
    if (active) {
        s_lastLiveMs = platformMillis();
        if (!s_active) {
            bool resume = s_resumeAfterTimeout;

            clearSamples();
            s_active = true;
            s_resumeAfterTimeout = false;
            notifyGnssHilReset();
            /* An initial entry starts disarmed; a resume after a timeout must
             * preserve the arm state and not force a second disarm. */
            if (!resume && rcOutputHilSetActive != NULL) {
                rcOutputHilSetActive(true);
            }
        }
        return true;
    }

    /* An explicit disconnect always forces the O3 disarm/rearm latch, even
     * when a timeout already made the session inactive. */
    clearSamples();
    s_active = false;
    s_resumeAfterTimeout = false;
    notifyGnssHilReset();
    if (rcOutputHilSetActive != NULL) {
        rcOutputHilSetActive(false);
    }
    return s_active;
}

bool hilIsActive(void)
{
    return s_active;
}

void hilTick(uint32_t nowMs)
{
    if (!s_active ||
        (uint32_t)(nowMs - s_lastLiveMs) < HIL_TIMEOUT_MS) {
        return;
    }
    s_timeoutCount++;
    /* A transient frame gap must not disarm the aircraft: drop the injected
     * samples, leave the O3 arm state alone, and mark the next frame as a
     * resume. */
    clearSamples();
    s_active = false;
    s_resumeAfterTimeout = true;
    /* A timeout ends the session without a disconnect frame, so the GNSS
     * source must be released here or it would stay on the stale HIL fix. */
    notifyGnssHilReset();
}

uint32_t hilTimeoutCount(void)
{
    return s_timeoutCount;
}

void hilInjectImu(const imuSample_t *sample)
{
    if (sample == NULL) {
        return;
    }
    s_imu = *sample;
    s_imu.timestampMs = platformMillis();
    s_imuStamp.have = true;
    s_imuStamp.timestampMs = s_imu.timestampMs;
}

bool hilGetImu(imuSample_t *out)
{
    if (out == NULL || !s_active || !isFresh(&s_imuStamp, platformMillis())) {
        return false;
    }
    *out = s_imu;
    return true;
}

bool hilImuFresh(void)
{
    return s_active && isFreshWithin(&s_imuStamp, platformMillis(),
                                     HIL_MAX_SAMPLE_AGE_MS);
}

void hilInjectAttitudeTruth(int32_t rollCdeg, int32_t pitchCdeg,
                            int32_t yawCdeg)
{
    int32_t yaw = yawCdeg % 36000;

    if (yaw < 0) {
        yaw += 36000;
    }

    s_truth.rollCentideg = rollCdeg;
    s_truth.pitchCentideg = pitchCdeg;
    s_truth.yawCentideg = yaw;
    s_truth.timestampMs = platformMillis();
    s_truthStamp.have = true;
    s_truthStamp.timestampMs = s_truth.timestampMs;
}

bool hilGetAttitudeTruth(hilAttitudeTruth_t *out)
{
    if (out == NULL || !s_active ||
        !isFreshWithin(&s_truthStamp, platformMillis(),
                       HIL_MAX_SAMPLE_AGE_MS)) {
        return false;
    }
    *out = s_truth;
    return true;
}

void hilInjectBaro(const baroSample_t *sample)
{
    if (sample == NULL) {
        return;
    }
    s_baro = *sample;
    s_baro.timestampMs = platformMillis();
    s_baroStamp.have = true;
    s_baroStamp.timestampMs = s_baro.timestampMs;
}

bool hilGetBaro(baroSample_t *out)
{
    if (out == NULL || !s_active || !isFresh(&s_baroStamp, platformMillis())) {
        return false;
    }
    *out = s_baro;
    return true;
}

bool hilHasBaro(void)
{
    return s_active && s_baroStamp.have;
}

void hilInjectMag(const magNormalizedSample_t *sample)
{
    if (sample == NULL) {
        return;
    }
    s_mag = *sample;
    s_mag.timestampMs = platformMillis();
    s_magStamp.have = true;
    s_magStamp.timestampMs = s_mag.timestampMs;
}

bool hilGetMag(magNormalizedSample_t *out)
{
    if (out == NULL || !s_active || !isFresh(&s_magStamp, platformMillis())) {
        return false;
    }
    *out = s_mag;
    return true;
}

void hilInjectVbat(uint8_t deciVolt)
{
    s_vbatDeciVolt = deciVolt;
    s_vbatStamp.have = true;
    s_vbatStamp.timestampMs = platformMillis();
}

bool hilGetVbat(uint8_t *out)
{
    if (out == NULL || !s_active || !isFresh(&s_vbatStamp, platformMillis())) {
        return false;
    }
    *out = s_vbatDeciVolt;
    return true;
}

void hilInjectAirspeed(uint16_t airspeedCms)
{
    s_airspeedCms = airspeedCms;
    s_airspeedStamp.have = true;
    s_airspeedStamp.timestampMs = platformMillis();
}

bool hilGetAirspeed(uint16_t *out)
{
    if (out == NULL || !s_active ||
        !isFresh(&s_airspeedStamp, platformMillis())) {
        return false;
    }
    *out = s_airspeedCms;
    return true;
}

void hilSetSimulatorFlags(uint16_t flags)
{
    s_simulatorFlags = flags;
}

uint16_t hilGetSimulatorFlags(void)
{
    return s_simulatorFlags;
}

void hilInjectRc(const uint16_t *us, uint8_t count, uint32_t nowMs)
{
    if (us == NULL || count == 0 || count > HIL_RC_CHANNELS) {
        return;
    }
    memcpy(s_rc, us, count * sizeof(uint16_t));
    s_rcCount = count;
    s_rcStamp.have = true;
    s_rcStamp.timestampMs = nowMs;
}

bool hilGetRc(uint16_t *us, uint8_t *count)
{
    if (us == NULL || count == NULL || !s_active || s_rcCount == 0 ||
        !isFresh(&s_rcStamp, platformMillis())) {
        return false;
    }
    memcpy(us, s_rc, s_rcCount * sizeof(uint16_t));
    *count = s_rcCount;
    return true;
}
