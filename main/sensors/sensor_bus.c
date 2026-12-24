/*
 * S4 - Sensor bus implementation.
 *
 * S4 is the orchestrator: it builds the candidate bus addresses for each class,
 * runs the driver_registry detect chain, and owns the schedule. Scheduling uses
 * platformMicros(); drivers use platformMillis() for sample timestamps. No
 * busy-wait and no retry loop: a failed device is retried at most once per
 * second from the next service call.
 *
 * The public surface in sensor_bus.h is unchanged; the typed device records
 * (sensor_dev.h) stay private to this file.
 */
#include "sensor_bus.h"

#include <limits.h>
#include <stddef.h>
#include <string.h>

#include "accgyro_mpu_common.h"
#include "baro_bmp180.h"
#include "barometer.h"
#include "config/param.h"
#include "driver_registry.h"
#include "fixed.h"
#include "hal_i2c.h"
#include "fc/hil.h"
#include "mag_cal.h"
#include "platform.h"

/*
 * The firmware and the logger-aware host tests provide fcLogPrintf.  Some host
 * test binaries build the bus without fc_log.c, so the reference is weak and
 * the call is guarded; the same weak-symbol pattern is used in msp_fc.c.
 */
extern void fcLogPrintf(const char *fmt, ...) __attribute__((weak));

#define SENSOR_BUS_BARO_PERIOD_US 100000U
#define SENSOR_BUS_MAG_PERIOD_US 20000U
#define SENSOR_BUS_MAG_STALE_TIMEOUT_MS 1000U
#define SENSOR_BUS_IMU_FROZEN_SAMPLES 10U

typedef struct {
    sensorProbeStatus_t status;
    uint8_t address;
    uint8_t whoAmI;
    bool whoAmIValid;
    const char *driverName;
} probeSummary_t;

static sensorHealth_t s_health;
static bool s_initialized;
static bool s_initResult;

/*
 * Hardware selection from the C1 table, loaded once in sensorBusInit() so the
 * retry path in the services does not re-read the table.
 */
static uint8_t s_accHardware;
static uint8_t s_baroHardware;
static uint8_t s_magHardware;

static imuSample_t s_imu;
static baroSample_t s_baro;
static magRawSample_t s_magRaw;
static magSample_t s_magPhysical;
static magNormalizedSample_t s_magNormalized;
static bool s_haveImu;
static bool s_haveBaro;
static bool s_haveMagRaw;
static bool s_haveMagPhysical;
static bool s_haveMagNormalized;

/*
 * Magnetometer pipeline state.  A raw driver sample (already in the iNav chip
 * convention) is calibrated, then rotated into the airframe at the single
 * place the published sample is produced, magService().
 *
 * Order and override follow iNav sensors/compass.c:465-486:
 *   - align_mag (90-degree steps) then the board rotation when the compass is
 *     on board;
 *   - when any of align_mag_roll/pitch/yaw is non-zero the compass is treated
 *     as externally mounted: only that continuous rotation is applied and both
 *     align_mag and the board alignment are ignored, never stacked.
 * align_mag follows iNav's sensorAlignment_e table (settings.yaml:2-3);
 * 0 = DEFAULT adds no extra 90-degree rotation.  There is no project mount-map
 * layer: the chip axes feed this pipeline and the iNav mount rules above are
 * the only rotation source.
 */
static magCalib_t s_magCalib;
static int32_t s_magAlignSteps;
static uint8_t s_magAlignParam;
static int32_t s_magAlignRoll;
static int32_t s_magAlignPitch;
static int32_t s_magAlignYaw;
static int32_t s_alignBoardRoll;
static int32_t s_alignBoardPitch;
static int32_t s_alignBoardYaw;
static bool s_magExternalMount;
static q15_t s_magExternalRot[9];
static bool s_magExternalRotIdentity = true;
static q15_t s_magBoardRot[9];
static bool s_magBoardRotIdentity = true;
static uint32_t s_magConfigChange;

static gyroDev_t s_gyroDev;
static baroDev_t s_baroDev;
static magDev_t s_magDev;
static probeSummary_t s_probeSummary[SENSOR_CLASS_COUNT];

static uint32_t s_baroLastStartUs;
static uint32_t s_magLastUs;

static uint32_t s_imuSoakLastUs;
static bool s_imuSoakHaveLastUs;
static uint32_t s_imuSoakMaxGapUs;
static imuSample_t s_imuSoakPrev;
static bool s_imuSoakHavePrev;
static uint32_t s_imuSoakIdentical;
static bool s_imuSoakFrozen;

static void imuSoakReset(void)
{
    s_imuSoakLastUs = 0U;
    s_imuSoakHaveLastUs = false;
    s_imuSoakMaxGapUs = 0U;
    memset(&s_imuSoakPrev, 0, sizeof(s_imuSoakPrev));
    s_imuSoakHavePrev = false;
    s_imuSoakIdentical = 0U;
    s_imuSoakFrozen = false;
}

static bool imuPayloadEqual(const imuSample_t *a, const imuSample_t *b)
{
    return a->ax == b->ax && a->ay == b->ay && a->az == b->az &&
           a->gx == b->gx && a->gy == b->gy && a->gz == b->gz &&
           a->tempCentiC == b->tempCentiC;
}

static void imuSoakUpdate(const imuSample_t *sample, uint32_t nowUs)
{
    if (s_imuSoakHaveLastUs) {
        uint32_t gapUs = (uint32_t)(nowUs - s_imuSoakLastUs);

        if (gapUs > s_imuSoakMaxGapUs) {
            s_imuSoakMaxGapUs = gapUs;
        }
    }
    s_imuSoakLastUs = nowUs;
    s_imuSoakHaveLastUs = true;

    if (s_imuSoakHavePrev && imuPayloadEqual(&s_imuSoakPrev, sample)) {
        if (s_imuSoakIdentical < UINT32_MAX) {
            s_imuSoakIdentical++;
        }
    } else {
        s_imuSoakIdentical = 1U;
        s_imuSoakFrozen = false;
    }

    if (s_imuSoakIdentical >= SENSOR_BUS_IMU_FROZEN_SAMPLES) {
        s_imuSoakFrozen = true;
    }

    s_imuSoakPrev = *sample;
    s_imuSoakHavePrev = true;
}

static bool due(uint32_t nowUs, uint32_t lastUs, uint32_t periodUs)
{
    return (uint32_t)(nowUs - lastUs) >= periodUs;
}

static q15_t magSatQ15(int64_t v)
{
    if (v > INT16_MAX) {
        return INT16_MAX;
    }
    if (v < INT16_MIN) {
        return INT16_MIN;
    }
    return (q15_t)v;
}

static q15_t magRoundQ15(int64_t v)
{
    int64_t q = (v >= 0) ? ((v + 0x4000) >> 15)
                         : -(((-v) + 0x4000) >> 15);

    return magSatQ15(q);
}

/*
 * Same rotation convention as main/attitude/attitude.c: R is iNav's ZYX euler
 * matrix from rotationMatrixFromAngles() (common/maths.c:226-252) and the
 * matrix stored here is its transpose, so v' = M v equals iNav's
 * rotationMatrixRotateVector().  Deci-degrees become rad_t through
 * cdegToRad(angle * 10); all arithmetic stays in Q15.
 */
static void magRotationBuild(q15_t m[9], bool *identity, int32_t roll,
                             int32_t pitch, int32_t yaw)
{
    q15_t sr;
    q15_t cr;
    q15_t sp;
    q15_t cp;
    q15_t sy;
    q15_t cy;
    q15_t sinzcosx;
    q15_t coszsinx;
    q15_t sinzsinx;
    q15_t coszcosx;

    if (roll == 0 && pitch == 0 && yaw == 0) {
        *identity = true;
        return;
    }

    radSinCos(cdegToRad(roll * 10), &sr, &cr);
    radSinCos(cdegToRad(pitch * 10), &sp, &cp);
    radSinCos(cdegToRad(yaw * 10), &sy, &cy);

    sinzcosx = q15Mul(sy, cr);
    coszsinx = q15Mul(cy, sr);
    sinzsinx = q15Mul(sy, sr);
    coszcosx = q15Mul(cy, cr);

    m[0] = q15Mul(cy, cp);
    m[1] = q15Mac(sinzcosx, coszsinx, sp);
    m[2] = magSatQ15((int64_t)sinzsinx - (int64_t)q15Mul(coszcosx, sp));
    m[3] = magSatQ15(-(int64_t)q15Mul(cp, sy));
    m[4] = magSatQ15((int64_t)coszcosx - (int64_t)q15Mul(sinzsinx, sp));
    m[5] = q15Mac(coszsinx, sinzcosx, sp);
    m[6] = sp;
    m[7] = magSatQ15(-(int64_t)q15Mul(sr, cp));
    m[8] = q15Mul(cp, cr);
    *identity = false;
}

static void magRotationApply(const q15_t m[9], int16_t v[3])
{
    int64_t x = v[0];
    int64_t y = v[1];
    int64_t z = v[2];

    v[0] = magRoundQ15(m[0] * x + m[1] * y + m[2] * z);
    v[1] = magRoundQ15(m[3] * x + m[4] * y + m[5] * z);
    v[2] = magRoundQ15(m[6] * x + m[7] * y + m[8] * z);
}

static int16_t magMapValue(int16_t value, bool invert)
{
    if (!invert) {
        return value;
    }
    return (value == INT16_MIN) ? INT16_MAX : (int16_t)(-(int32_t)value);
}

/* iNav applySensorAlignment() (sensors/boardalignment.c:112-150). */
static void magApplyAlignSteps(int32_t align, int16_t v[3])
{
    int16_t x = v[0];
    int16_t y = v[1];
    int16_t z = v[2];

    switch (align) {
    case 2: /* CW90 */
        v[0] = y;
        v[1] = magMapValue(x, true);
        v[2] = z;
        break;
    case 3: /* CW180 */
        v[0] = magMapValue(x, true);
        v[1] = magMapValue(y, true);
        v[2] = z;
        break;
    case 4: /* CW270 */
        v[0] = magMapValue(y, true);
        v[1] = x;
        v[2] = z;
        break;
    case 5: /* CW0FLIP */
        v[0] = magMapValue(x, true);
        v[1] = y;
        v[2] = magMapValue(z, true);
        break;
    case 6: /* CW90FLIP */
        v[0] = y;
        v[1] = x;
        v[2] = magMapValue(z, true);
        break;
    case 7: /* CW180FLIP */
        v[0] = x;
        v[1] = magMapValue(y, true);
        v[2] = magMapValue(z, true);
        break;
    case 8: /* CW270FLIP */
        v[0] = magMapValue(y, true);
        v[1] = magMapValue(x, true);
        v[2] = magMapValue(z, true);
        break;
    case 0: /* DEFAULT */
    case 1: /* CW0 */
    default:
        break;
    }
}

static int32_t magSatI32(int64_t v)
{
    if (v > INT32_MAX) {
        return INT32_MAX;
    }
    if (v < INT32_MIN) {
        return INT32_MIN;
    }
    return (int32_t)v;
}

/* Q15 matrix times int32 vector: int64 accumulation, round half away from zero
 * at the Q15 shift, then int32 saturation.  This is the normalized-view
 * counterpart of magRotationApply(); the q15 helper stays int16. */
static int32_t magRoundI32(int64_t v)
{
    if (v >= 0) {
        return magSatI32((v + 0x4000) >> 15);
    }
    return magSatI32(-(((-v) + 0x4000) >> 15));
}

static void magRotationApplyI32(const q15_t m[9], int32_t v[3])
{
    int64_t x = v[0];
    int64_t y = v[1];
    int64_t z = v[2];

    v[0] = magRoundI32(m[0] * x + m[1] * y + m[2] * z);
    v[1] = magRoundI32(m[3] * x + m[4] * y + m[5] * z);
    v[2] = magRoundI32(m[6] * x + m[7] * y + m[8] * z);
}

static int32_t magMapValueI32(int32_t value, bool invert)
{
    if (!invert) {
        return value;
    }
    return (value == INT32_MIN) ? INT32_MAX : -value;
}

static void magApplyAlignStepsI32(int32_t align, int32_t v[3])
{
    int32_t x = v[0];
    int32_t y = v[1];
    int32_t z = v[2];

    switch (align) {
    case 2: /* CW90 */
        v[0] = y;
        v[1] = magMapValueI32(x, true);
        v[2] = z;
        break;
    case 3: /* CW180 */
        v[0] = magMapValueI32(x, true);
        v[1] = magMapValueI32(y, true);
        v[2] = z;
        break;
    case 4: /* CW270 */
        v[0] = magMapValueI32(y, true);
        v[1] = x;
        v[2] = z;
        break;
    case 5: /* CW0FLIP */
        v[0] = magMapValueI32(x, true);
        v[1] = y;
        v[2] = magMapValueI32(z, true);
        break;
    case 6: /* CW90FLIP */
        v[0] = y;
        v[1] = x;
        v[2] = magMapValueI32(z, true);
        break;
    case 7: /* CW180FLIP */
        v[0] = x;
        v[1] = magMapValueI32(y, true);
        v[2] = magMapValueI32(z, true);
        break;
    case 8: /* CW270FLIP */
        v[0] = magMapValueI32(y, true);
        v[1] = magMapValueI32(x, true);
        v[2] = magMapValueI32(z, true);
        break;
    case 0: /* DEFAULT */
    case 1: /* CW0 */
    default:
        break;
    }
}

static void hardwareParamsBind(void)
{
    s_accHardware = SENSOR_HARDWARE_AUTODETECT;
    s_baroHardware = SENSOR_HARDWARE_AUTODETECT;
    s_magHardware = SENSOR_HARDWARE_AUTODETECT;
    (void)paramBind("acc_hardware", &s_accHardware);
    (void)paramBind("baro_hardware", &s_baroHardware);
    (void)paramBind("mag_hardware", &s_magHardware);
}

static void magPipelineBind(void)
{
    (void)paramBind("align_mag", &s_magAlignParam);
    (void)paramBind("align_mag_roll", &s_magAlignRoll);
    (void)paramBind("align_mag_pitch", &s_magAlignPitch);
    (void)paramBind("align_mag_yaw", &s_magAlignYaw);
    (void)paramBind("align_board_roll", &s_alignBoardRoll);
    (void)paramBind("align_board_pitch", &s_alignBoardPitch);
    (void)paramBind("align_board_yaw", &s_alignBoardYaw);
}

static void magPipelineLoad(void)
{
    magCalib_t calib;

    memset(&calib, 0, sizeof(calib));
    for (int axis = 0; axis < 3; ++axis) {
        calib.gain[axis] = MAG_CAL_GAIN_UNITY;
    }
    calib.valid = true;
    /* magCalibLoadParams() only assigns on success, so the neutral default
     * above survives a missing parameter table. */
    (void)magCalibLoadParams(&calib);
    s_magCalib = calib;

    s_magAlignSteps = s_magAlignParam;
    s_magExternalMount = s_magAlignRoll != 0 || s_magAlignPitch != 0 ||
                         s_magAlignYaw != 0;
    if (s_magExternalMount) {
        magRotationBuild(s_magExternalRot, &s_magExternalRotIdentity,
                         s_magAlignRoll, s_magAlignPitch, s_magAlignYaw);
    } else {
        s_magExternalRotIdentity = true;
    }

    magRotationBuild(s_magBoardRot, &s_magBoardRotIdentity, s_alignBoardRoll,
                     s_alignBoardPitch, s_alignBoardYaw);
}

/*
 * Runtime updates of align_mag (MSP_SET_SENSOR_ALIGNMENT).  The pipeline reads
 * the parameter once during init, so the cached step count must be refreshed
 * here as well; otherwise the request would persist but never take effect.
 */
bool sensorBusSetMagAlign(int32_t align)
{
    int32_t applied = 0;

    if (!paramSet("align_mag", align, &applied)) {
        return false;
    }
    s_magAlignParam = (uint8_t)applied;
    s_magAlignSteps = applied;
    return true;
}

/*
 * Free-space zero/gain first, then the configured mount exactly once.  The
 * physical view is Q15 gauss with round-half-away q15FromRat(); the normalized
 * view is int32 with int64 truncation toward zero, matching iNav integer
 * division.  No per-axis int16 clamp is applied to the normalized value.
 */
static void magPipelineApplyRaw(const magRawSample_t *raw)
{
    int16_t phys[3];
    int32_t norm[3];
    int32_t rawAxis[3];
    int32_t lsb = s_magDev.lsbPerGauss;

    if (raw == NULL || lsb <= 0) {
        s_haveMagPhysical = false;
        s_haveMagNormalized = false;
        return;
    }

    rawAxis[0] = raw->mx;
    rawAxis[1] = raw->my;
    rawAxis[2] = raw->mz;

    for (int axis = 0; axis < 3; ++axis) {
        int64_t delta = (int64_t)rawAxis[axis] - s_magCalib.zero[axis];
        int32_t gain = s_magCalib.gain[axis];

        phys[axis] = q15FromRat((int32_t)delta, lsb);
        if (gain < 1) {
            gain = MAG_CAL_GAIN_UNITY;
        }
        norm[axis] = magSatI32((delta * MAG_CAL_GAIN_UNITY) / gain);
    }

    if (s_magExternalMount) {
        if (!s_magExternalRotIdentity) {
            magRotationApply(s_magExternalRot, phys);
            magRotationApplyI32(s_magExternalRot, norm);
        }
    } else {
        magApplyAlignSteps(s_magAlignSteps, phys);
        magApplyAlignStepsI32(s_magAlignSteps, norm);
        if (!s_magBoardRotIdentity) {
            magRotationApply(s_magBoardRot, phys);
            magRotationApplyI32(s_magBoardRot, norm);
        }
    }

    s_magPhysical.mx = phys[0];
    s_magPhysical.my = phys[1];
    s_magPhysical.mz = phys[2];
    s_magPhysical.timestampMs = raw->timestampMs;
    s_haveMagPhysical = true;

    s_magNormalized.x = norm[0];
    s_magNormalized.y = norm[1];
    s_magNormalized.z = norm[2];
    s_magNormalized.timestampMs = raw->timestampMs;
    s_haveMagNormalized = true;
}

static busDevice_t busDeviceFor(uint8_t address)
{
    busDevice_t bus;

    bus.type = SENSOR_BUS_I2C;
    bus.instance = SENSOR_I2C_BUS_INSTANCE;
    bus.address = address;
    return bus;
}

static int probeRank(sensorProbeStatus_t status)
{
    switch (status) {
    case SENSOR_PROBE_OK:
        return 4;
    case SENSOR_PROBE_INIT_FAILED:
        return 3;
    case SENSOR_PROBE_WRONG_ID:
        return 2;
    case SENSOR_PROBE_ABSENT:
    default:
        return 1;
    }
}

static void probeRecord(probeSummary_t *summary, uint8_t address,
                        const sensorDetectResult_t *result)
{
    /*
     * The chain is only called after halI2cProbe() acknowledged, so an ABSENT
     * result here means the address ACKed but no detector could read an id.
     * That is reported as wrong-id, keeping absent for "no ACK at all".
     */
    sensorProbeStatus_t effective =
        (result->status == SENSOR_PROBE_ABSENT) ? SENSOR_PROBE_WRONG_ID
                                               : result->status;

    if (probeRank(effective) > probeRank(summary->status)) {
        summary->status = effective;
        summary->address = address;
    }
    if (result->whoAmIValid) {
        summary->whoAmI = result->whoAmI;
        summary->whoAmIValid = true;
    }
    if (result->driverName != NULL) {
        summary->driverName = result->driverName;
    }
}

static void probeStore(sensorClass_t sensorClass, const probeSummary_t *summary)
{
    s_probeSummary[sensorClass] = *summary;
}

static uint8_t hardwareParam(const char *name, uint8_t fallback)
{
    int32_t value = fallback;

    if (!paramGet(name, &value) || value < 0 || value > (int32_t)UINT8_MAX) {
        return fallback;
    }
    return (uint8_t)value;
}

/*
 * An id outside the supported set is a configuration error, not a missing
 * device: record it as a probe failure so `sensors` prints the row as
 * not usable instead of reporting the class as merely absent.
 */
static bool hardwareUnsupported(sensorClass_t sensorClass, const char *name,
                                uint8_t hardware)
{
    probeSummary_t summary = { SENSOR_PROBE_WRONG_ID, 0U, 0U, false, NULL };

    (void)name;
    (void)hardware;
    probeStore(sensorClass, &summary);
    return false;
}

static imuType_t accHardwareType(uint8_t hardware)
{
    switch (hardware) {
    case SENSOR_ACC_MPU6000:
    case SENSOR_ACC_MPU6050:
        return IMU_TYPE_MPU6050;
    case SENSOR_ACC_MPU6500:
        return IMU_TYPE_MPU6500;
    case SENSOR_ACC_MPU9250:
        return IMU_TYPE_MPU9250;
    default:
        return IMU_TYPE_UNKNOWN;
    }
}

static bool accgyroInitDev(void)
{
    size_t count = 0U;
    const uint8_t *addresses =
        sensorCandidateAddresses(SENSOR_CLASS_ACCGYRO, &count);
    probeSummary_t summary = { SENSOR_PROBE_ABSENT, 0U, 0U, false, NULL };
    imuType_t requested;

    if (s_accHardware == SENSOR_HARDWARE_NONE) {
        probeStore(SENSOR_CLASS_ACCGYRO, &summary);
        return false;
    }
    if (!sensorHardwareAccSupported(s_accHardware)) {
        return hardwareUnsupported(SENSOR_CLASS_ACCGYRO, "acc_hardware",
                                   s_accHardware);
    }
    /* acc_hardware is the sole selector, as in iNav.  imu_type is a legacy
     * local parameter and must not override AUTO; only a non-AUTO
     * acc_hardware narrows the detector chain. */
    requested = (s_accHardware == SENSOR_HARDWARE_AUTODETECT)
                    ? IMU_TYPE_AUTO
                    : accHardwareType(s_accHardware);

    if (addresses == NULL) {
        probeStore(SENSOR_CLASS_ACCGYRO, &summary);
        return false;
    }

    for (size_t i = 0; i < count; ++i) {
        busDevice_t bus;
        sensorDetectResult_t result;

        if (!halI2cProbe(addresses[i])) {
            continue;
        }
        bus = busDeviceFor(addresses[i]);
        if (requested == IMU_TYPE_AUTO) {
            if (sensorDetectAndInitChain(SENSOR_CLASS_ACCGYRO, &bus, &s_gyroDev,
                                         &result)) {
                probeRecord(&summary, addresses[i], &result);
                probeStore(SENSOR_CLASS_ACCGYRO, &summary);
                return true;
            }
        } else if (sensorAccgyroInitForType(&s_gyroDev, &bus, requested,
                                            &result)) {
            probeRecord(&summary, addresses[i], &result);
            probeStore(SENSOR_CLASS_ACCGYRO, &summary);
            return true;
        }
        probeRecord(&summary, addresses[i], &result);
    }

    probeStore(SENSOR_CLASS_ACCGYRO, &summary);
    return false;
}

static bool baroInitBmp180(uint8_t address, probeSummary_t *summary)
{
    busDevice_t bus = busDeviceFor(address);
    sensorDetectResult_t result = { SENSOR_PROBE_ABSENT, 0U, false, NULL };

    sensorDevSetBus(&s_baroDev.dev, &bus);
    s_baroDev.dev.healthy = false;
    if (!bmp180BaroDetect(&s_baroDev)) {
        result.status = s_baroDev.dev.whoAmIValid ? SENSOR_PROBE_WRONG_ID
                                                 : SENSOR_PROBE_ABSENT;
        result.whoAmI = s_baroDev.dev.whoAmI;
        result.whoAmIValid = s_baroDev.dev.whoAmIValid;
        probeRecord(summary, address, &result);
        return false;
    }
    if (!bmp180BaroInit(&s_baroDev)) {
        result.status = SENSOR_PROBE_INIT_FAILED;
        result.whoAmI = s_baroDev.dev.whoAmI;
        result.whoAmIValid = s_baroDev.dev.whoAmIValid;
        probeRecord(summary, address, &result);
        return false;
    }

    result.status = SENSOR_PROBE_OK;
    result.whoAmI = s_baroDev.dev.whoAmI;
    result.whoAmIValid = s_baroDev.dev.whoAmIValid;
    result.driverName = "BMP085";
    probeRecord(summary, address, &result);
    return true;
}

static bool baroInitDev(void)
{
    size_t count = 0U;
    const uint8_t *addresses = sensorCandidateAddresses(SENSOR_CLASS_BARO, &count);
    probeSummary_t summary = { SENSOR_PROBE_ABSENT, 0U, 0U, false, NULL };

    if (s_baroHardware == SENSOR_HARDWARE_NONE) {
        probeStore(SENSOR_CLASS_BARO, &summary);
        return false;
    }
    if (!sensorHardwareBaroSupported(s_baroHardware)) {
        return hardwareUnsupported(SENSOR_CLASS_BARO, "baro_hardware",
                                   s_baroHardware);
    }

    if (addresses == NULL) {
        probeStore(SENSOR_CLASS_BARO, &summary);
        return false;
    }

    for (size_t i = 0; i < count; ++i) {
        busDevice_t bus;
        sensorDetectResult_t result;

        if (!halI2cProbe(addresses[i])) {
            continue;
        }
        bus = busDeviceFor(addresses[i]);
        if (s_baroHardware == SENSOR_BARO_BMP180) {
            if (baroInitBmp180(addresses[i], &summary)) {
                probeStore(SENSOR_CLASS_BARO, &summary);
                return true;
            }
            continue;
        }
        if (sensorDetectAndInitChain(SENSOR_CLASS_BARO, &bus, &s_baroDev,
                                     &result)) {
            probeRecord(&summary, addresses[i], &result);
            probeStore(SENSOR_CLASS_BARO, &summary);
            return true;
        }
        probeRecord(&summary, addresses[i], &result);
    }

    probeStore(SENSOR_CLASS_BARO, &summary);
    return false;
}

/*
 * A forced compass id has one directly addressed part (mag.c QMC_ADDR 0x0D and
 * HMC_ADDR 0x1E), so the other candidates are skipped instead of relying on the
 * part detectors rejecting a foreign id.
 */
static uint8_t magHardwareAddress(uint8_t hardware)
{
    switch (hardware) {
    case SENSOR_MAG_QMC5883:
        return 0x0DU;
    case SENSOR_MAG_HMC5883:
        return 0x1EU;
    default:
        return 0U;
    }
}

static bool magInitDev(void)
{
    size_t count = 0U;
    const uint8_t *addresses =
        sensorCandidateAddresses(SENSOR_CLASS_COMPASS, &count);
    probeSummary_t summary = { SENSOR_PROBE_ABSENT, 0U, 0U, false, NULL };

    if (s_magHardware == SENSOR_HARDWARE_NONE) {
        probeStore(SENSOR_CLASS_COMPASS, &summary);
        return false;
    }
    if (!sensorHardwareMagSupported(s_magHardware)) {
        return hardwareUnsupported(SENSOR_CLASS_COMPASS, "mag_hardware",
                                   s_magHardware);
    }

    if (addresses == NULL) {
        probeStore(SENSOR_CLASS_COMPASS, &summary);
        return false;
    }

    /*
     * An AK8963 at 0x0C is only visible after the MPU aux I2C bus is routed
     * to the package pins. The MPU part owns INT_PIN_CFG and the compass part
     * cannot know the MPU address, so the orchestrator - the only owner of
     * both busDevice_t records - enables the bypass before probing. Without
     * an IMU there is nothing to enable and the directly addressed compass
     * parts are still probed below.
     */
    if (s_health.imuPresent) {
        (void)mpuSetI2cBypass(&s_gyroDev.dev.busDev, true);
    }

    for (size_t i = 0; i < count; ++i) {
        busDevice_t bus;
        sensorDetectResult_t result;

        if (s_magHardware != SENSOR_HARDWARE_AUTODETECT &&
            addresses[i] != magHardwareAddress(s_magHardware)) {
            continue;
        }
        if (!halI2cProbe(addresses[i])) {
            continue;
        }
        bus = busDeviceFor(addresses[i]);
        if (magDetectAndInit(&s_magDev, &bus, &result)) {
            probeRecord(&summary, addresses[i], &result);
            probeStore(SENSOR_CLASS_COMPASS, &summary);
            return true;
        }
        probeRecord(&summary, addresses[i], &result);
    }

    probeStore(SENSOR_CLASS_COMPASS, &summary);
    return false;
}

static FC_HOT_CODE void imuService(void)
{
    uint32_t nowUs = platformMicros();
    imuSample_t sample;

    /* iNav probes the IMU once at boot.  A failed read must not re-run the
     * address scan or the detector chain; the next scheduled read may recover
     * the same part, and a replacement part requires a reboot. */
    if (!s_health.imuPresent || s_accHardware == SENSOR_HARDWARE_NONE) {
        return;
    }

    if (s_gyroDev.readFn != NULL && s_gyroDev.readFn(&s_gyroDev, &sample)) {
        s_imu = sample;
        s_haveImu = true;
        s_health.imuSamples++;
        imuSoakUpdate(&sample, nowUs);
        return;
    }

    s_health.imuErrors++;
    s_haveImu = false;
}

static void baroService(void)
{
    uint32_t nowUs = platformMicros();
    baroSample_t sample;
    uint32_t errorsBefore;

    if (!s_health.baroPresent || s_baroHardware == SENSOR_HARDWARE_NONE) {
        return;
    }

    errorsBefore = s_baroDev.dev.errors;

    if (due(nowUs, s_baroLastStartUs, SENSOR_BUS_BARO_PERIOD_US)) {
        if (s_baroDev.startFn != NULL && s_baroDev.startFn(&s_baroDev)) {
            s_baroLastStartUs = nowUs;
        }
    }

    if (s_baroDev.readFn != NULL && s_baroDev.readFn(&s_baroDev, &sample)) {
        s_baro = sample;
        s_haveBaro = true;
        s_health.baroSamples++;
        baroUpdate(&sample);
        (void)baroCalculateAltitude();
    }

    uint32_t errors = s_baroDev.dev.errors - errorsBefore;
    if (errors != 0U) {
        /* Count the error but keep the device usable: the driver abandons the
         * in-flight conversion and returns to idle, so the next start retries.
         * Latching healthy = false here stopped every later start. */
        s_health.baroErrors += errors;
    }
}

static void magService(void)
{
    uint32_t nowUs = platformMicros();
    uint32_t paramChange;
    magRawSample_t raw;

    if (!s_health.magPresent || s_magHardware == SENSOR_HARDWARE_NONE) {
        return;
    }

    /* Recompute the cached views as soon as the parameter table changes, even
     * when no new conversion is due yet. */
    paramChange = paramChangeCount();
    if (paramChange != s_magConfigChange) {
        s_magConfigChange = paramChange;
        magPipelineLoad();
        if (s_haveMagRaw) {
            magPipelineApplyRaw(&s_magRaw);
        }
    }

    if (!due(nowUs, s_magLastUs, SENSOR_BUS_MAG_PERIOD_US)) {
        return;
    }
    s_magLastUs = nowUs;

    if (magReadDeviceRaw(&s_magDev, &raw)) {
        s_magRaw = raw;
        s_haveMagRaw = true;
        magPipelineApplyRaw(&raw);
        s_health.magSamples++;
        return;
    }

    s_health.magErrors++;
    /* A missing DRDY or a failed transfer is transient; only an init failure
     * latches dev.healthy false. Keep the last sample visible until it is
     * older than the stale timeout instead of invalidating the compass. */
    if (s_haveMagPhysical &&
        (uint32_t)(platformMillis() - s_magPhysical.timestampMs) >=
            SENSOR_BUS_MAG_STALE_TIMEOUT_MS) {
        s_haveMagRaw = false;
        s_haveMagPhysical = false;
        s_haveMagNormalized = false;
    }
}

bool sensorBusInit(void)
{
    uint32_t nowUs;

    if (s_initialized) {
        return s_initResult;
    }

    memset(&s_health, 0, sizeof(s_health));
    memset(s_probeSummary, 0, sizeof(s_probeSummary));
    s_haveImu = false;
    s_haveBaro = false;
    s_haveMagRaw = false;
    s_haveMagPhysical = false;
    s_haveMagNormalized = false;
    imuSoakReset();

    (void)magCalibInit();
    magPipelineBind();
    hardwareParamsBind();
    magPipelineLoad();
    s_magConfigChange = paramChangeCount();

    /*
     * IMU detection is a boot-time step, not a runtime service.  The part can
     * still be in its power-on reset when the I2C bus is first usable, so give
     * it a bounded settle window (20 x 100 ms) and then commit to the result.
     * Once the scheduler runs, a missing IMU stays missing until reboot.
     */
    s_health.imuPresent = false;
    for (uint8_t attempt = 0; attempt < 20U; attempt++) {
        sensorProbeStatus_t probe = SENSOR_PROBE_ABSENT;

        if (accgyroInitDev()) {
            s_health.imuPresent = true;
            break;
        }
        /* Only a truly silent bus is worth waiting for.  An answer with a
         * wrong id, a failed init or an unsupported forced type is final. */
        (void)sensorBusProbeStatus(SENSOR_CLASS_ACCGYRO, &probe, NULL, NULL,
                                   NULL, NULL);
        if (probe != SENSOR_PROBE_ABSENT) {
            break;
        }
        if (attempt + 1U < 20U) {
            platformDelayMs(100U);
        }
    }
    s_health.imuType = s_health.imuPresent ? s_gyroDev.type : IMU_TYPE_UNKNOWN;
    s_health.baroPresent = baroInitDev();
    s_health.magPresent = magInitDev();

    /*
     * Applies once, after the probe chain: the part drivers switch the clock
     * themselves while initialising, so setting the configured rate last is
     * what the sample reads actually run at. A failed switch is logged and
     * does not abort the sensors that are already up.
     */
    {
        uint8_t i2cSpeed = hardwareParam("i2c_speed", SENSOR_I2C_SPEED_400KHZ);
        uint32_t i2cHz = sensorHardwareI2cSpeedHz(i2cSpeed);

        if (!halI2cSetSpeed(i2cHz) && fcLogPrintf != NULL) {
            fcLogPrintf("sensor: i2c_speed=%u (%lu Hz) not applied\n",
                        (unsigned)i2cSpeed, (unsigned long)i2cHz);
        }
    }

    nowUs = platformMicros();
    s_baroLastStartUs = nowUs - SENSOR_BUS_BARO_PERIOD_US;
    s_magLastUs = nowUs - SENSOR_BUS_MAG_PERIOD_US;

    s_initResult = s_health.imuPresent || s_health.baroPresent ||
                   s_health.magPresent;
    s_initialized = true;
    return s_initResult;
}

FC_HOT_CODE void sensorBusProcessImu(void)
{
    if (!s_initialized) {
        return;
    }

    /*
     * INAV sensors/gyro.c:581-586 and sensors/acceleration.c:557-562 return
     * before touching the hardware while HITL owns the sensors.  Sampling the
     * real IMU here would let its bias reach the attitude loop again through
     * the cached sample, which is exactly what HITL must avoid.
     */
    if (hilIsActive()) {
        return;
    }

    imuService();
}

void sensorBusProcessSlow(void)
{
    if (!s_initialized) {
        return;
    }

    /* Same init/HIL gate as sensorBusProcessImu(): the injected samples are
     * the only sensor source while HITL owns them. */
    if (hilIsActive()) {
        return;
    }

    baroService();
    magService();
}

void sensorBusProcess500Hz(void)
{
    /* Compatibility entry point: keeps the historical single-callback order
     * (IMU first, then the slow devices) for existing host tests and callers.
     * The firmware runs the two halves from separate scheduled tasks. */
    sensorBusProcessImu();
    sensorBusProcessSlow();
}

void sensorBusProcess10Hz(void)
{
    /* Retired: baroService() only advances a conversion that the 250 Hz slot
     * already polls inside its 5-27 ms read window
     * (docs/archive/fc/sensor-sampling-loop-decoupling.md section 2 and decision 2). */
}

bool sensorBusGetImu(imuSample_t *out)
{
    if (hilIsActive()) {
        /* A stale HIL sample must never fall through to the physical IMU. */
        return hilGetImu(out);
    }
    if (out == NULL || !s_health.imuPresent || !s_haveImu) {
        return false;
    }
    *out = s_imu;
    return true;
}

bool sensorBusGetBaro(baroSample_t *out)
{
    if (hilIsActive()) {
        if (!hilGetBaro(out)) {
            return false;
        }
        /* HIL samples bypass baroService(); feed the service here so the
         * estimator fusion path sees the injected pressure. */
        baroUpdate(out);
        (void)baroCalculateAltitude();
        return true;
    }
    if (out == NULL || !s_health.baroPresent || !s_haveBaro) {
        return false;
    }
    *out = s_baro;
    return true;
}

bool sensorBusBaroDetected(void)
{
    return s_health.baroPresent || hilHasBaro();
}

bool sensorBusGetMagRaw(magRawSample_t *out)
{
    if (hilIsActive()) {
        return false;
    }
    if (out == NULL || !s_health.magPresent || !s_haveMagRaw ||
        s_magDev.lsbPerGauss == 0) {
        return false;
    }
    *out = s_magRaw;
    return true;
}

bool sensorBusGetMagPhysical(magSample_t *out)
{
    if (hilIsActive()) {
        return false;
    }
    if (out == NULL || !s_health.magPresent || !s_haveMagPhysical ||
        s_magDev.lsbPerGauss == 0) {
        return false;
    }
    *out = s_magPhysical;
    return true;
}

bool sensorBusGetMagNormalized(magNormalizedSample_t *out)
{
    if (hilIsActive()) {
        return hilGetMag(out);
    }
    if (out == NULL || !s_health.magPresent || !s_haveMagNormalized ||
        s_magDev.lsbPerGauss == 0) {
        return false;
    }
    *out = s_magNormalized;
    return true;
}

const sensorHealth_t *sensorBusHealth(void)
{
    return &s_health;
}

bool sensorBusHardwareHealthy(void)
{
    if (hilIsActive()) {
        return true;
    }
    if (s_accHardware != SENSOR_HARDWARE_NONE && !s_health.imuPresent) {
        return false;
    }
    if (s_baroHardware != SENSOR_HARDWARE_NONE && !s_health.baroPresent) {
        return false;
    }
    if (s_magHardware != SENSOR_HARDWARE_NONE && !s_health.magPresent) {
        return false;
    }
    return true;
}

bool sensorBusGetStatus(sensorDevice_t device, sensorStatus_t *out)
{
    if (out == NULL) {
        return false;
    }

    memset(out, 0, sizeof(*out));
    out->imuType = IMU_TYPE_UNKNOWN;
    out->imuName = imuTypeName(IMU_TYPE_UNKNOWN);
    switch (device) {
    case SENSOR_DEVICE_IMU:
        out->present = s_health.imuPresent;
        out->valid = s_health.imuPresent && s_haveImu;
        out->samples = s_health.imuSamples;
        out->errors = s_health.imuErrors;
        out->imuType = s_health.imuType;
        out->imuName = imuTypeName(s_health.imuType);
        out->maxGapUs = s_imuSoakMaxGapUs;
        out->frozen = s_imuSoakFrozen;
        if (out->valid) {
            out->ageMs = platformMillis() - s_imu.timestampMs;
        }
        return true;
    case SENSOR_DEVICE_BARO:
        out->present = s_health.baroPresent;
        out->valid = s_health.baroPresent && s_haveBaro;
        out->samples = s_health.baroSamples;
        out->errors = s_health.baroErrors;
        if (out->valid) {
            out->ageMs = platformMillis() - s_baro.timestampMs;
        }
        return true;
    case SENSOR_DEVICE_MAG:
        out->present = s_health.magPresent;
        out->valid = s_health.magPresent && s_haveMagPhysical;
        out->samples = s_health.magSamples;
        out->errors = s_health.magErrors;
        if (out->valid) {
            out->ageMs = platformMillis() - s_magPhysical.timestampMs;
        }
        return true;
    default:
        return false;
    }
}

bool sensorBusProbeStatus(sensorClass_t sensorClass, sensorProbeStatus_t *status,
                          uint8_t *address, uint8_t *whoAmI, bool *whoAmIValid,
                          const char **driverName)
{
    if (sensorClass < 0 || sensorClass >= SENSOR_CLASS_COUNT || status == NULL) {
        return false;
    }

    *status = s_probeSummary[sensorClass].status;
    if (address != NULL) {
        *address = s_probeSummary[sensorClass].address;
    }
    if (whoAmI != NULL) {
        *whoAmI = s_probeSummary[sensorClass].whoAmI;
    }
    if (whoAmIValid != NULL) {
        *whoAmIValid = s_probeSummary[sensorClass].whoAmIValid;
    }
    if (driverName != NULL) {
        *driverName = s_probeSummary[sensorClass].driverName;
    }
    return true;
}

#if defined(TEST_MODE)
void sensorBusTestReset(void)
{
    memset(&s_health, 0, sizeof(s_health));
    memset(&s_imu, 0, sizeof(s_imu));
    memset(&s_baro, 0, sizeof(s_baro));
    memset(&s_magRaw, 0, sizeof(s_magRaw));
    memset(&s_magPhysical, 0, sizeof(s_magPhysical));
    memset(&s_magNormalized, 0, sizeof(s_magNormalized));
    memset(&s_gyroDev, 0, sizeof(s_gyroDev));
    memset(&s_baroDev, 0, sizeof(s_baroDev));
    memset(&s_magDev, 0, sizeof(s_magDev));
    memset(s_probeSummary, 0, sizeof(s_probeSummary));
    s_initialized = false;
    s_initResult = false;
    s_haveImu = false;
    s_haveBaro = false;
    s_haveMagRaw = false;
    s_haveMagPhysical = false;
    s_haveMagNormalized = false;
    s_health.imuType = IMU_TYPE_UNKNOWN;
    s_baroLastStartUs = 0;
    s_magLastUs = 0;
    s_accHardware = SENSOR_HARDWARE_AUTODETECT;
    s_baroHardware = SENSOR_HARDWARE_AUTODETECT;
    s_magHardware = SENSOR_HARDWARE_AUTODETECT;
    s_magAlignParam = 0U;
    s_magAlignRoll = 0;
    s_magAlignPitch = 0;
    s_magAlignYaw = 0;
    s_alignBoardRoll = 0;
    s_alignBoardPitch = 0;
    s_alignBoardYaw = 0;
    imuSoakReset();
}
#endif
