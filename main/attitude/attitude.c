/*
 * M4 - Attitude service implementation.
 *
 * One step consumes the latest S4 sensor bus IMU sample, feeds the normalized
 * sample to M3, normalises the quaternion and publishes a seqlock snapshot.
 * The service never accesses the I2C bus itself.
 */
#include "attitude.h"

#include <limits.h>
#include <stddef.h>

#include "mahony.h"
#include "platform.h"
#include "units.h"
#include "config/param.h"
#include "sensors/sensor_bus.h"

#define ATTITUDE_DEFAULT_DT_US 2000U
#define ATTITUDE_MAX_DT_US 10000U
#define ATTITUDE_DEADLINE_US 2000U
#define ATTITUDE_SAMPLE_MAX_AGE_MS 20U

#define ATTITUDE_KP_DEFAULT 32768
#define ATTITUDE_KI_DEFAULT 1311
#define ATTITUDE_ACCEL_LPF_DEFAULT 7282
#define ATTITUDE_ACCEL_SCALE_UNITY 32767

static mahonyState_t s_mahony;
static quat_t s_q;
static attitudeSnapshot_t s_snapshot;
static volatile uint32_t s_seq;

static bool s_initialized;
static bool s_imuPresent;
static bool s_haveSample;
static uint32_t s_lastGoodMs;
static uint32_t s_lastUpdateUs;
static uint32_t s_missedDeadlines;

static q15_t s_gyroBias[3];
static q15_t s_accelOffset[3];
static q15_t s_accelScale[3];

static q15_t satQ15(int64_t v)
{
    if (v > INT16_MAX) {
        return INT16_MAX;
    }
    if (v < INT16_MIN) {
        return INT16_MIN;
    }
    return (q15_t)v;
}

static q15_t physicalToQ15(q16_t value, int32_t fullScale)
{
    int64_t den = (int64_t)Q16_ONE * fullScale;
    int64_t num = (int64_t)value * Q15_ONE;

    if (num >= 0) {
        return satQ15((num + den / 2) / den);
    }
    return satQ15((num - den / 2) / den);
}

static int32_t paramOrDefault(const char *name, int32_t fallback)
{
    int32_t value;

    if (paramGet(name, &value)) {
        return value;
    }
    return fallback;
}

static void publishSnapshot(void)
{
    uint32_t nowMs = platformMillis();
    bool fresh = s_haveSample &&
                 (uint32_t)(nowMs - s_lastGoodMs) < ATTITUDE_SAMPLE_MAX_AGE_MS;
    attitudeSnapshot_t snap;

    quatToEuler(&s_q, &snap.rollCentideg, &snap.pitchCentideg,
                &snap.yawCentideg);
    snap.q = s_q;
    snap.timestampMs = s_lastGoodMs;
    snap.valid = s_imuPresent && fresh;

    s_seq++;
    s_snapshot = snap;
    s_seq++;
}

static void prepareSample(const imuSample_t *in, q15_t gyro[3],
                          q15_t accel[3])
{
    q15_t gyroRaw[3] = { in->gx, in->gy, in->gz };
    q15_t accelRaw[3] = { in->ax, in->ay, in->az };
    int i;

    for (i = 0; i < 3; i++) {
        gyro[i] = satQ15((int64_t)gyroRaw[i] - s_gyroBias[i]);
        accel[i] = q15Mul(satQ15((int64_t)accelRaw[i] - s_accelOffset[i]),
                          s_accelScale[i]);
    }
}

bool attitudeInit(void)
{
    q16_t kp = (q16_t)paramOrDefault("att_kp", ATTITUDE_KP_DEFAULT);
    q16_t ki = (q16_t)paramOrDefault("att_ki", ATTITUDE_KI_DEFAULT);
    q15_t accelLpf =
        (q15_t)paramOrDefault("att_accel_lpf", ATTITUDE_ACCEL_LPF_DEFAULT);
    const sensorHealth_t *health;
    imuSample_t probe;
    int i;

    s_seq = 0;
    s_initialized = false;
    s_imuPresent = false;
    s_haveSample = false;
    s_lastGoodMs = 0;
    s_missedDeadlines = 0;

    for (i = 0; i < 3; i++) {
        s_gyroBias[i] = 0;
        s_accelOffset[i] = 0;
        s_accelScale[i] = ATTITUDE_ACCEL_SCALE_UNITY;
    }

    mahonyInit(&s_mahony, kp, ki, accelLpf);
    quatIdentity(&s_q);
    s_lastUpdateUs = platformMicros();

    s_initialized = true;

    health = sensorBusHealth();
    s_imuPresent = health->imuPresent;
    if (sensorBusGetImu(&probe)) {
        s_haveSample = true;
        s_lastGoodMs = probe.timestampMs;
    }

    publishSnapshot();
    return s_imuPresent;
}

void attitudeUpdate(void)
{
    uint32_t startUs;
    uint32_t endUs;
    uint32_t dtUs;
    imuSample_t sample;
    q15_t gyro[3];
    q15_t accel[3];

    if (!s_initialized) {
        return;
    }

    if (!sensorBusGetImu(&sample)) {
        s_imuPresent = sensorBusHealth()->imuPresent;
        publishSnapshot();
        return;
    }

    s_imuPresent = true;
    if (s_haveSample && sample.timestampMs == s_lastGoodMs) {
        publishSnapshot();
        return;
    }

    startUs = platformMicros();
    dtUs = (uint32_t)(startUs - s_lastUpdateUs);
    s_lastUpdateUs = startUs;
    if (dtUs == 0 || dtUs > ATTITUDE_MAX_DT_US) {
        dtUs = ATTITUDE_DEFAULT_DT_US;
    }

    prepareSample(&sample, gyro, accel);
    s_haveSample = true;
    s_lastGoodMs = sample.timestampMs;
    mahonyUpdate(&s_mahony, gyro, accel, dtUs, &s_q);
    quatNormalize(&s_q);

    publishSnapshot();

    endUs = platformMicros();
    if ((uint32_t)(endUs - startUs) > ATTITUDE_DEADLINE_US) {
        s_missedDeadlines++;
    }
}

bool attitudeGetSnapshot(attitudeSnapshot_t *out)
{
    uint32_t seq1;
    uint32_t seq2;

    if (out == NULL || !s_initialized) {
        return false;
    }

    for (;;) {
        seq1 = s_seq;
        if ((seq1 & 1U) != 0U) {
            continue;
        }
        *out = s_snapshot;
        seq2 = s_seq;
        if (seq1 == seq2) {
            break;
        }
    }

    return true;
}

uint32_t attitudeMissedDeadlines(void)
{
    return s_missedDeadlines;
}

void attitudeApplyCalibration(const q16_t gyroBias[3],
                              const q16_t accelOffset[3],
                              const q15_t accelScale[3])
{
    int i;

    if (!s_initialized) {
        return;
    }

    for (i = 0; i < 3; i++) {
        if (gyroBias != NULL) {
            s_gyroBias[i] = physicalToQ15(gyroBias[i], GYRO_FS_DPS);
        }
        if (accelOffset != NULL) {
            s_accelOffset[i] = physicalToQ15(accelOffset[i], ACCEL_FS_G);
        }
        if (accelScale != NULL) {
            s_accelScale[i] = q15Clamp(accelScale[i], 0, INT16_MAX);
        }
    }
}
