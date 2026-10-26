/*
 * T3 - scenario input replay.
 *
 * CSV logs are loaded once, then sampled by a monotonically increasing fake
 * clock. A sample is held until the next row; a gap longer than the replay
 * period increments the missing counter without failing the scenario.
 *
 * imuFile columns (header required):
 *   time_ms, ax, ay, az, gx, gy, gz, truth_roll_cdeg, truth_pitch_cdeg,
 *   i2c_present[, baro_ut, baro_raw24, baro_truth_alt_cm]
 *
 * rcFile:   time_ms, ch1..ch16
 * gnssFile: time_ms, lat_e7, lon_e7, alt_mm, speed_cms, course_cdeg
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "sil.h"

#define SIL_IMU_PERIOD_MS  2U
#define SIL_RC_PERIOD_MS   20U
#define SIL_GNSS_PERIOD_MS 100U

typedef struct {
    uint32_t timeMs;
    int16_t ax, ay, az;
    int16_t gx, gy, gz;
    int32_t truthRollCdeg;
    int32_t truthPitchCdeg;
    bool i2cPresent;
    bool hasBaro;
    int32_t baroUt;
    int32_t baroRaw24;
    int32_t baroTruthAltCm;
} silImuRow_t;

typedef struct {
    uint32_t timeMs;
    uint16_t us[16];
    uint8_t count;
} silRcRow_t;

typedef struct {
    uint32_t timeMs;
    int32_t latE7;
    int32_t lonE7;
    int32_t altMm;
    int32_t speedCms;
    int32_t courseCdeg;
} silGnssRow_t;

typedef struct {
    silImuRow_t *imu;
    size_t imuCount;
    silRcRow_t *rc;
    size_t rcCount;
    silGnssRow_t *gnss;
    size_t gnssCount;

    size_t imuNext;
    size_t rcNext;
    size_t gnssNext;
    size_t gnssSent;

    const silImuRow_t *imuCurrent;
    const silRcRow_t *rcCurrent;
} silReplay_t;

bool silReplayLoad(silReplay_t *replay, const silScenario_t *scenario,
                   const char **failureFile);
void silReplayFree(silReplay_t *replay);

const silImuRow_t *silReplayImuAt(silReplay_t *replay, uint32_t nowMs);
const silRcRow_t *silReplayRcAt(silReplay_t *replay, uint32_t nowMs);
const silGnssRow_t *silReplayGnssDue(silReplay_t *replay, uint32_t nowMs);

void silReplayCountMissing(const silReplay_t *replay, uint32_t durationMs,
                           uint32_t *missingImu, uint32_t *missingRc,
                           uint32_t *missingGnss);

/* Render one GGA and one RMC sentence. Returns the byte count written. */
int silNmeaBuild(const silGnssRow_t *row, char *out, size_t cap);
