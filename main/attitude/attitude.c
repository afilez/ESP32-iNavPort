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

#include "fc/hil.h"
#include "gyro_analysis.h"
#include "mahony.h"
#include "sensors/mag.h"
#include "sensors/mag_cal.h"
#include "platform.h"
#include "units.h"
#include "config/param.h"
#include "sensors/sensor_bus.h"

#define ATTITUDE_DEFAULT_DT_US 2000U
#define ATTITUDE_MAX_DT_US 10000U
#define ATTITUDE_HIL_MAX_DT_US 50000U
#define ATTITUDE_DEADLINE_US 2000U
#define ATTITUDE_SAMPLE_MAX_AGE_MS 20U

#define ATTITUDE_KP_DEFAULT 13107 /* ahrs_dcm_kp 2000 / 10000 = 0.20 */
#define ATTITUDE_KI_DEFAULT 328   /* ahrs_dcm_ki 50 / 10000 = 0.005 */
#define ATTITUDE_ACCEL_LPF_DEFAULT 7282
#define ATTITUDE_ACCEL_SCALE_UNITY 32767
#define ATTITUDE_MAG_DECLINATION_DEFAULT 0

static mahonyState_t s_mahony;
static quat_t s_q;
static attitudeSnapshot_t s_snapshot;
static volatile uint32_t s_seq;

/*
 * The exact body-frame sample handed to the last Mahony update: gyro bias,
 * accel calibration and board rotation applied (HIL samples stay direct).
 * iNav's gyro chain ends in gyroADCf after applySensorAlignment() /
 * applyBoardAlignment() (sensors/gyro.c:476-483), and control/MSP must read
 * that same prepared vector instead of the raw mount sample.
 */
static imuSample_t s_preparedImu;
static bool s_havePreparedImu;

static bool s_initialized;
static bool s_imuPresent;
static bool s_haveSample;
static bool s_haveInitialAttitude;
static bool s_hilWasActive;
static uint32_t s_lastGoodMs;
static uint32_t s_lastUpdateUs;
static uint32_t s_missedDeadlines;

static q15_t s_gyroBias[3];
static q15_t s_accelOffset[3];
static q15_t s_accelScale[3];

/*
 * Board alignment (align_board_roll/pitch/yaw, deci-degrees).
 *
 * The rotation is built once from the three parameters and applied as
 * v' = R^T v, exactly like iNav's rotationMatrixRotateVector() on the matrix
 * produced by rotationMatrixFromAngles() (inav-6.0 common/maths.c:226-252,
 * sensors/boardalignment.c:99-108).  R is the ZYX euler matrix, so
 * align_board_roll = 900 maps (x, y, z) to (x, z, -y): a board physically
 * rolled +90 degrees against the airframe reports the same vector as a level
 * board.  Angles are deci-degrees, converted to rad_t through
 * cdegToRad(angle * 10); sin/cos come from radSinCos(), later products from
 * q15Mul().  No floating point is involved.
 *
 * sensor_bus publishes the driver sample unchanged; this is the only
 * rotation layer, so a board mounted at 90 degrees is corrected exactly once.
 */
static q15_t s_boardRot[9];
static bool s_boardRotIdentity = true;

static bool s_gyroFilterEnabled;
static bool s_gyroFilterConfigured;
static gyroNotchConfig_t s_gyroFilterCfg;
static uint32_t s_gyroParamChange;
static uint32_t s_gyroRetunes;

#define ATTITUDE_NOTCH_ENABLED_DEFAULT 1
#define ATTITUDE_NOTCH_Q_DEFAULT       120
#define ATTITUDE_NOTCH_MIN_HZ_DEFAULT  50
#define ATTITUDE_NOTCH_MODE_DEFAULT    0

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

static q15_t q15RoundDiv(int64_t v)
{
    int64_t q = (v >= 0) ? ((v + 0x4000) >> 15)
                         : -(((-v) + 0x4000) >> 15);

    return satQ15(q);
}

static void boardRotationLoad(void)
{
    int32_t roll = 0;
    int32_t pitch = 0;
    int32_t yaw = 0;
    q15_t sr = 0;
    q15_t cr = 0;
    q15_t sp = 0;
    q15_t cp = 0;
    q15_t sy = 0;
    q15_t cy = 0;
    q15_t sinzcosx;
    q15_t coszsinx;
    q15_t sinzsinx;
    q15_t coszcosx;

    if (!paramGet("align_board_roll", &roll) ||
        !paramGet("align_board_pitch", &pitch) ||
        !paramGet("align_board_yaw", &yaw)) {
        roll = 0;
        pitch = 0;
        yaw = 0;
    }

    if (roll == 0 && pitch == 0 && yaw == 0) {
        s_boardRotIdentity = true;
        return;
    }

    radSinCos(cdegToRad(roll * 10), &sr, &cr);
    radSinCos(cdegToRad(pitch * 10), &sp, &cp);
    radSinCos(cdegToRad(yaw * 10), &sy, &cy);

    sinzcosx = q15Mul(sy, cr);
    coszsinx = q15Mul(cy, sr);
    sinzsinx = q15Mul(sy, sr);
    coszcosx = q15Mul(cy, cr);

    /* Transpose of iNav's rotationMatrixFromAngles() matrix. */
    s_boardRot[0] = q15Mul(cy, cp);
    s_boardRot[1] = q15Mac(sinzcosx, coszsinx, sp);
    s_boardRot[2] = satQ15((int64_t)sinzsinx -
                           (int64_t)q15Mul(coszcosx, sp));
    s_boardRot[3] = satQ15(-(int64_t)q15Mul(cp, sy));
    s_boardRot[4] = satQ15((int64_t)coszcosx -
                           (int64_t)q15Mul(sinzsinx, sp));
    s_boardRot[5] = q15Mac(coszsinx, sinzcosx, sp);
    s_boardRot[6] = sp;
    s_boardRot[7] = satQ15(-(int64_t)q15Mul(sr, cp));
    s_boardRot[8] = q15Mul(cp, cr);
    s_boardRotIdentity = false;
}

static FC_HOT_CODE void boardRotationApply(q15_t v[3])
{
    int64_t x = v[0];
    int64_t y = v[1];
    int64_t z = v[2];

    v[0] = q15RoundDiv(s_boardRot[0] * x + s_boardRot[1] * y +
                       s_boardRot[2] * z);
    v[1] = q15RoundDiv(s_boardRot[3] * x + s_boardRot[4] * y +
                       s_boardRot[5] * z);
    v[2] = q15RoundDiv(s_boardRot[6] * x + s_boardRot[7] * y +
                       s_boardRot[8] * z);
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

static q15_t gyroRawToDps(q15_t raw)
{
    int64_t scaled = (int64_t)raw * GYRO_RATE_Q15_SCALE;
    int64_t dps;

    if (scaled >= 0) {
        dps = (scaled + Q15_ONE / 2) / Q15_ONE;
    } else {
        dps = (scaled - Q15_ONE / 2) / Q15_ONE;
    }
    return satQ15(dps);
}

static q15_t gyroDpsToRaw(q15_t dps)
{
    int64_t scaled = (int64_t)dps * Q15_ONE;
    int64_t raw;

    if (scaled >= 0) {
        raw = (scaled + GYRO_RATE_Q15_SCALE / 2) / GYRO_RATE_Q15_SCALE;
    } else {
        raw = (scaled - GYRO_RATE_Q15_SCALE / 2) / GYRO_RATE_Q15_SCALE;
    }
    return satQ15(raw);
}

static bool gyroFilterConfigEquals(const gyroNotchConfig_t *a,
                                   const gyroNotchConfig_t *b)
{
    return a->enabled == b->enabled && a->is3d == b->is3d &&
           a->minHz == b->minHz && a->maxHz == b->maxHz &&
           a->notchQ == b->notchQ && a->peakCount == b->peakCount;
}

static gyroNotchConfig_t gyroFilterConfigFromParams(void)
{
    gyroNotchConfig_t cfg;

    cfg.enabled = paramOrDefault("dynamic_gyro_notch_enabled",
                                 ATTITUDE_NOTCH_ENABLED_DEFAULT) != 0;
    cfg.is3d = paramOrDefault("dynamic_gyro_notch_mode",
                              ATTITUDE_NOTCH_MODE_DEFAULT) != 0;
    cfg.minHz = (uint16_t)paramOrDefault("dynamic_gyro_notch_min_hz",
                                         ATTITUDE_NOTCH_MIN_HZ_DEFAULT);
    cfg.maxHz = (uint16_t)GYRO_ANALYSIS_MAX_HZ;
    cfg.notchQ = (uint16_t)paramOrDefault("dynamic_gyro_notch_q",
                                          ATTITUDE_NOTCH_Q_DEFAULT);
    cfg.peakCount = GYRO_NOTCH_PEAK_COUNT;
    return cfg;
}

static void gyroFilterApply(bool force)
{
    gyroNotchConfig_t cfg = gyroFilterConfigFromParams();

    if (!force && s_gyroFilterConfigured &&
        gyroFilterConfigEquals(&cfg, &s_gyroFilterCfg)) {
        return;
    }

    /*
     * gyroAnalysisConfigure() cannot retune the Q of already-tuned biquads, so
     * a configuration change resets the analysis state before applying the new
     * values.  The Mahony state and published quaternion are untouched.
     */
    if (!force && s_gyroFilterConfigured) {
        gyroAnalysisReset();
        s_gyroRetunes++;
    }

    if (gyroAnalysisConfigure(&cfg)) {
        s_gyroFilterCfg = cfg;
        s_gyroFilterEnabled = cfg.enabled;
    } else {
        s_gyroFilterEnabled = false;
    }
    s_gyroFilterConfigured = true;
}

static void gyroFilterProcess(q15_t gyro[3])
{
    q15_t dps[3];
    int i;

    for (i = 0; i < 3; i++) {
        dps[i] = gyroRawToDps(gyro[i]);
    }
    for (i = 0; i < 3; i++) {
        gyroAnalysisPush((uint8_t)i, dps[i]);
    }
    gyroAnalysisStep();
    for (i = 0; i < 3; i++) {
        gyro[i] = gyroDpsToRaw(gyroAnalysisApply((uint8_t)i, dps[i]));
    }
}

static void storeSnapshot(const attitudeSnapshot_t *snap)
{
    s_seq++;
    s_snapshot = *snap;
    s_seq++;
}

static bool sampleFresh(uint32_t nowMs)
{
    uint32_t age;

    if (!s_haveSample) {
        return false;
    }
    age = (uint32_t)(nowMs - s_lastGoodMs);
    if (hilIsActive()) {
        return age <= HIL_MAX_SAMPLE_AGE_MS;
    }
    return age < ATTITUDE_SAMPLE_MAX_AGE_MS;
}

/*
 * Publication boundary: internal quaternion -> iNav internal Euler.
 *
 * iNav flight/imu.c:568,571-572 extracts and wraps the angles as
 *   roll  =  atan2(rMat[2][1], rMat[2][2])
 *   pitch =  pi/2 - acos(-rMat[2][0])
 *   yaw   = -atan2(rMat[1][0], rMat[0][0])
 *   if (yaw < 0) yaw += 3600
 * quatToEuler() already applies exactly that convention and wraps into
 * 0..35999, so its yaw is the iNav compass heading.  roll, pitch and yaw are
 * published exactly as extracted; no frame reflection and no extra sign flip
 * is applied.
 */
static void publishEuler(const quat_t *q, int32_t *rollCdeg,
                         int32_t *pitchCdeg, int32_t *yawCdeg)
{
    quatToEuler(q, rollCdeg, pitchCdeg, yawCdeg);
}


static void publishSnapshot(void)
{
    attitudeSnapshot_t snap;

    publishEuler(&s_q, &snap.rollCentideg, &snap.pitchCentideg,
                 &snap.yawCentideg);
    snap.q = s_q;
    snap.timestampMs = s_lastGoodMs;
    snap.valid = s_imuPresent && s_haveInitialAttitude &&
                 sampleFresh(platformMillis());
    storeSnapshot(&snap);
}

/*
 * The HIL wire truth is already iNav internal Euler (iNav fc_msp.c:4031
 * consumes the simulator pitch directly), and quatFromEuler() uses iNav's
 * -yaw half-angle (imu.c:244-245), so the truth Euler is passed through
 * unchanged.
 */
static void publishTruthSnapshot(const hilAttitudeTruth_t *truth)
{
    attitudeSnapshot_t snap;

    quatFromEuler(truth->rollCentideg, truth->pitchCentideg,
                  truth->yawCentideg, &s_q);
    snap.rollCentideg = truth->rollCentideg;
    snap.pitchCentideg = truth->pitchCentideg;
    snap.yawCentideg = truth->yawCentideg;
    snap.q = s_q;
    snap.timestampMs = truth->timestampMs;
    snap.valid = true;
    storeSnapshot(&snap);
}

static void publishInvalidSnapshot(void)
{
    attitudeSnapshot_t snap;

    publishEuler(&s_q, &snap.rollCentideg, &snap.pitchCentideg,
                 &snap.yawCentideg);
    snap.q = s_q;
    snap.timestampMs = s_lastGoodMs;
    snap.valid = false;
    storeSnapshot(&snap);
}

static FC_HOT_CODE void prepareSample(const imuSample_t *in, q15_t gyro[3],
                          q15_t accel[3])
{
    q15_t gyroRaw[3] = { in->gx, in->gy, in->gz };
    q15_t accelRaw[3] = { in->ax, in->ay, in->az };
    int i;

    /*
     * HITL samples are already in the body frame and free of sensor bias:
     * INAV writes acc.accADCf / gyro.gyroADCf straight from the simulator
     * (fc_msp.c:4038-4052), so the airframe calibration and the board
     * rotation must not be applied on top of them.
     */
    if (hilIsActive()) {
        for (i = 0; i < 3; i++) {
            gyro[i] = gyroRaw[i];
            accel[i] = accelRaw[i];
        }
        return;
    }

    for (i = 0; i < 3; i++) {
        gyro[i] = satQ15((int64_t)gyroRaw[i] - s_gyroBias[i]);
        accel[i] = q15Mul(satQ15((int64_t)accelRaw[i] - s_accelOffset[i]),
                          s_accelScale[i]);
    }

    if (!s_boardRotIdentity) {
        boardRotationApply(gyro);
        boardRotationApply(accel);
    }
}

static void storePreparedImu(const imuSample_t *in, const q15_t gyro[3],
                             const q15_t accel[3])
{
    s_preparedImu = *in;
    s_preparedImu.ax = accel[0];
    s_preparedImu.ay = accel[1];
    s_preparedImu.az = accel[2];
    s_preparedImu.gx = gyro[0];
    s_preparedImu.gy = gyro[1];
    s_preparedImu.gz = gyro[2];
    s_havePreparedImu = true;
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
    s_havePreparedImu = false;
    s_haveInitialAttitude = false;
    s_hilWasActive = false;
    s_lastGoodMs = 0;
    s_missedDeadlines = 0;

    for (i = 0; i < 3; i++) {
        s_gyroBias[i] = 0;
        s_accelOffset[i] = 0;
        s_accelScale[i] = ATTITUDE_ACCEL_SCALE_UNITY;
    }

    mahonyInit(&s_mahony, kp, ki, accelLpf);
    mahonySetMagDeclination(
        &s_mahony,
        paramOrDefault("mag_declination", ATTITUDE_MAG_DECLINATION_DEFAULT));
    quatIdentity(&s_q);
    s_lastUpdateUs = platformMicros();

    s_gyroFilterEnabled = false;
    s_gyroFilterConfigured = false;
    s_gyroRetunes = 0;
    gyroAnalysisInit();
    gyroFilterApply(true);
    boardRotationLoad();
    s_gyroParamChange = paramChangeCount();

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

FC_HOT_CODE void attitudeUpdate(void)
{
    uint32_t startUs;
    uint32_t endUs;
    uint32_t dtUs;
    imuSample_t sample;
    q15_t gyro[3];
    q15_t accel[3];
    bool hilActive;

    if (!s_initialized) {
        return;
    }

    hilActive = hilIsActive();
    if (s_hilWasActive && !hilActive) {
        /*
         * HIL -> hardware handoff.  The truth quaternion belongs to the
         * simulator, so feeding it into the hardware Mahony integration would
         * produce a violent rotation.  Reset the filter and publish an invalid
         * snapshot; the normal hardware path below rebuilds from a real sample.
         */
        quatIdentity(&s_q);
        s_haveSample = false;
        s_havePreparedImu = false;
        s_haveInitialAttitude = false;
        s_lastGoodMs = 0;
        s_lastUpdateUs = platformMicros();
        mahonyReset(&s_mahony);
        s_imuPresent = sensorBusHealth()->imuPresent;
        publishInvalidSnapshot();
    }
    s_hilWasActive = hilActive;

    /*
     * iNav fc_msp.c:4031-4037: when HITL_USE_IMU is clear the simulator
     * attitude is the airframe truth, so Mahony must not run.  The quaternion
     * is rebuilt from the truth Euler so every snapshot consumer agrees.
     */
    if (hilIsActive() &&
        (hilGetSimulatorFlags() & HIL_FLAG_USE_IMU) == 0) {
        hilAttitudeTruth_t truth;

        if (hilGetAttitudeTruth(&truth)) {
            s_imuPresent = true;
            s_haveSample = true;
            s_haveInitialAttitude = true;
            s_lastGoodMs = truth.timestampMs;
            if (sensorBusGetImu(&sample)) {
                prepareSample(&sample, gyro, accel);
                storePreparedImu(&sample, gyro, accel);
            }
            publishTruthSnapshot(&truth);
        } else {
            publishInvalidSnapshot();
        }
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
    if (dtUs == 0 ||
        dtUs > (hilIsActive() ? ATTITUDE_HIL_MAX_DT_US
                              : ATTITUDE_MAX_DT_US)) {
        dtUs = ATTITUDE_DEFAULT_DT_US;
    }

    uint32_t paramChange = paramChangeCount();
    if (paramChange != s_gyroParamChange) {
        s_gyroParamChange = paramChange;
        gyroFilterApply(false);
        boardRotationLoad();
        mahonySetMagDeclination(
            &s_mahony,
            paramOrDefault("mag_declination",
                           ATTITUDE_MAG_DECLINATION_DEFAULT));
    }

    prepareSample(&sample, gyro, accel);
    if (s_gyroFilterEnabled) {
        gyroFilterProcess(gyro);
    }
    storePreparedImu(&sample, gyro, accel);

    s_haveSample = true;
    s_lastGoodMs = sample.timestampMs;

    if (!hilIsActive()) {
        magNormalizedSample_t mag;
        int32_t magVector[3];
        bool haveMag = sensorBusGetMagNormalized(&mag) &&
                       (mag.x != 0 || mag.y != 0 || mag.z != 0);

        if (haveMag) {
            magVector[0] = mag.x;
            magVector[1] = mag.y;
            magVector[2] = mag.z;
        }
        if (!s_haveInitialAttitude) {
            if (accel[0] == 0 && accel[1] == 0 && accel[2] == 0) {
                publishInvalidSnapshot();
                return;
            }
            s_haveInitialAttitude = true;
            mahonyReset(&s_mahony);
        }
        mahonyUpdateWithMag(&s_mahony, gyro, accel,
                            haveMag ? magVector : NULL, dtUs, &s_q);
    } else {
        if (!s_haveInitialAttitude) {
            if (accel[0] == 0 && accel[1] == 0 && accel[2] == 0) {
                publishInvalidSnapshot();
                return;
            }
            s_haveInitialAttitude = true;
            mahonyReset(&s_mahony);
        }
        mahonyUpdate(&s_mahony, gyro, accel, dtUs, &s_q);
    }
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

bool attitudeGetPreparedImu(imuSample_t *out)
{
    if (out == NULL || !s_havePreparedImu) {
        return false;
    }
    *out = s_preparedImu;
    return true;
}

bool attitudeHeadingValid(void)
{
    const sensorHealth_t *health = sensorBusHealth();
    magCalib_t calib;

    if (!health->magPresent) {
        return false;
    }
    return magCalibLoadParams(&calib) && calib.valid;
}

uint32_t attitudeMissedDeadlines(void)
{
    return s_missedDeadlines;
}

uint32_t attitudeGyroFilterRetunes(void)
{
    return s_gyroRetunes;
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
    s_haveInitialAttitude = false;
}
