#include "fc/hil.h"

#include <string.h>

#include "platform.h"

typedef struct {
    bool     have;
    uint32_t timestampMs;
} hilStamp_t;

static bool s_active;
static hilStamp_t s_imuStamp;
static hilStamp_t s_baroStamp;
static hilStamp_t s_magStamp;
static hilStamp_t s_vbatStamp;
static hilStamp_t s_airspeedStamp;
static hilStamp_t s_rcStamp;

static imuSample_t s_imu;
static baroSample_t s_baro;
static magSample_t s_mag;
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
    memset(&s_imu, 0, sizeof(s_imu));
    memset(&s_baro, 0, sizeof(s_baro));
    memset(&s_mag, 0, sizeof(s_mag));
    s_vbatDeciVolt = 0;
    s_airspeedCms = 0;
    s_simulatorFlags = 0;
    memset(s_rc, 0, sizeof(s_rc));
    s_rcCount = 0;
}

static bool isFresh(const hilStamp_t *stamp, uint32_t nowMs)
{
    return stamp->have && (uint32_t)(nowMs - stamp->timestampMs) <=
                              HIL_SAMPLE_TIMEOUT_MS;
}

void hilInit(void)
{
    s_active = false;
    clearSamples();
}

bool hilSetActive(bool active)
{
    if (s_active != active) {
        clearSamples();
        s_active = active;
    }
    return s_active;
}

bool hilIsActive(void)
{
    return s_active;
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

void hilInjectMag(const magSample_t *sample)
{
    if (sample == NULL) {
        return;
    }
    s_mag = *sample;
    s_mag.timestampMs = platformMillis();
    s_magStamp.have = true;
    s_magStamp.timestampMs = s_mag.timestampMs;
}

bool hilGetMag(magSample_t *out)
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
