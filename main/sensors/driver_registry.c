/*
 * S1/S2/S3 - Driver registry implementation.
 */
#include "driver_registry.h"

#include <stddef.h>
#include <string.h>

#include "accgyro_icm20602.h"
#include "accgyro_mpu6050.h"
#include "accgyro_mpu6500.h"
#include "accgyro_mpu9250.h"
#include "baro_bmp180.h"
#include "baro_bmp280.h"
#include "compass_ak8963.h"
#include "compass_qmc5883p.h"
#include "compass_hmc5883l.h"
#include "compass_qmc5883l.h"

#define SENSOR_ARRAY_LEN(array) (sizeof(array) / sizeof((array)[0]))

/*
 * Chain order is the current precedence and is documented, not incidental:
 *   accgyro: MPU6050, MPU6500, MPU9250, ICM20602. MPU9250 sits after MPU6500
 *            because 0x71 and 0x70 are the two ids of the same MPU-6500-family
 *            register map (iNav accgyro_mpu.h:22-24) and the detector must
 *            claim each exact id once; 0x73 (MPU9255) is also claimed by the
 *            MPU9250 detector, as in iNav accgyro_mpu9250.c:110-117. All the
 *            ids are disjoint, so the order only documents intent.
 *   compass: QMC5883L before HMC5883L, then AK8963. The AK8963 is only
 *            reachable through the MPU bypass and lives at 0x0C, so it is
 *            tried last and cannot outrank a directly addressed part.
 *   baro:    BMP280 before BMP180. Both can sit at 0x77 (or 0x76), so order
 *            plus chip id distinguishes them; BMP280 goes first because the
 *            GY-91 class module carries a BMP280 and iNav treats it as the
 *            newer part of the family.
 */
static const accgyroDriver_t s_accgyroDrivers[] = {
    { "MPU6050", MPU6050_WHO_AM_I, IMU_TYPE_MPU6050, mpu6050GyroDetect },
    { "MPU6500", MPU6500_WHO_AM_I, IMU_TYPE_MPU6500, mpu6500GyroDetect },
    { "MPU9250", MPU9250_WHO_AM_I, IMU_TYPE_MPU9250, mpu9250GyroDetect },
    { "ICM20602", ICM20602_WHO_AM_I, IMU_TYPE_ICM20602, icm20602GyroDetect },
};

static const compassDriver_t s_compassDrivers[] = {
    { "QMC5883L", qmc5883lMagDetect },
    { "HMC5883L", hmc5883lMagDetect },
    { "AK8963", ak8963MagDetect },
    { "QMC5883P", qmc5883pMagDetect },
};

static const baroDriver_t s_baroDrivers[] = {
    { "BMP280", bmp280BaroDetect },
    { "BMP085", bmp180BaroDetect },
};

/*
 * Probe candidates, with the source of every address:
 *   accgyro 0x68 / 0x69: InvenSense AD0 strap (0x68 with AD0 low, 0x69 with
 *       AD0 high). mpu6050.c only probed 0x68; the bench module ACKs at 0x68.
 *   baro 0x77 / 0x76: BMP180/BMP280 SDO strap (0x77 with SDO high, 0x76 with
 *       SDO low). The old bmp180.c probed 0x77 only; the bench also ACKed
 *       0x76, so 0x77 stays first to preserve the proven precedence. Both
 *       parts are tried at each address, BMP280 first.
 *   compass 0x0D / 0x1E: QMC5883L and HMC5883L addresses used by the old
 *       mag.c. 0x0C: AK8963 addendum address, reviewed by iNav
 *       drivers/compass/compass_ak8963.c:42. It is reachable only after the
 *       MPU INT_PIN_CFG bypass is enabled (sensor_bus.c magInitDev()) and
 *       stays last so it cannot outrank the proven addresses.
 */
static const uint8_t s_accgyroAddresses[] = { 0x68U, 0x69U };
static const uint8_t s_baroAddresses[] = { 0x77U, 0x76U };
/* 0x2C: QST QMC5883P (chip id 0x80). Not an iNav part; added as an extra
 * autodetect candidate so the bench board's magnetometer is reachable. */
static const uint8_t s_compassAddresses[] = { 0x0DU, 0x1EU, 0x0CU, QMC5883P_ADDRESS };

void sensorDevSetBus(sensorDev_t *dev, const busDevice_t *bus)
{
    if (dev == NULL || bus == NULL) {
        return;
    }
    dev->busDev = *bus;
    dev->whoAmI = 0U;
    dev->whoAmIValid = false;
    dev->healthy = false;
}

const accgyroDriver_t *sensorAccgyroDrivers(size_t *count)
{
    if (count != NULL) {
        *count = SENSOR_ARRAY_LEN(s_accgyroDrivers);
    }
    return s_accgyroDrivers;
}

const compassDriver_t *sensorCompassDrivers(size_t *count)
{
    if (count != NULL) {
        *count = SENSOR_ARRAY_LEN(s_compassDrivers);
    }
    return s_compassDrivers;
}

const baroDriver_t *sensorBaroDrivers(size_t *count)
{
    if (count != NULL) {
        *count = SENSOR_ARRAY_LEN(s_baroDrivers);
    }
    return s_baroDrivers;
}

const uint8_t *sensorCandidateAddresses(sensorClass_t sensorClass, size_t *count)
{
    if (count != NULL) {
        *count = 0U;
    }
    switch (sensorClass) {
    case SENSOR_CLASS_ACCGYRO:
        if (count != NULL) {
            *count = SENSOR_ARRAY_LEN(s_accgyroAddresses);
        }
        return s_accgyroAddresses;
    case SENSOR_CLASS_COMPASS:
        if (count != NULL) {
            *count = SENSOR_ARRAY_LEN(s_compassAddresses);
        }
        return s_compassAddresses;
    case SENSOR_CLASS_BARO:
        if (count != NULL) {
            *count = SENSOR_ARRAY_LEN(s_baroAddresses);
        }
        return s_baroAddresses;
    default:
        return NULL;
    }
}

static void resultReset(sensorDetectResult_t *result)
{
    if (result == NULL) {
        return;
    }
    result->status = SENSOR_PROBE_ABSENT;
    result->whoAmI = 0U;
    result->whoAmIValid = false;
    result->driverName = NULL;
}

static void resultNoteId(sensorDetectResult_t *result, const sensorDev_t *dev)
{
    if (result == NULL || dev == NULL || !dev->whoAmIValid) {
        return;
    }
    result->whoAmI = dev->whoAmI;
    result->whoAmIValid = true;
}

static void resultFinishMiss(sensorDetectResult_t *result)
{
    if (result->status == SENSOR_PROBE_INIT_FAILED) {
        return;
    }
    result->status = result->whoAmIValid ? SENSOR_PROBE_WRONG_ID
                                         : SENSOR_PROBE_ABSENT;
}

static bool accgyroWalk(busDevice_t *bus, gyroDev_t *gyro, bool runInit,
                        sensorDetectResult_t *result)
{
    sensorDetectResult_t local;
    const accgyroDriver_t *table = sensorAccgyroDrivers(NULL);

    if (gyro == NULL || bus == NULL) {
        resultReset(result);
        return false;
    }
    if (result == NULL) {
        result = &local;
    }
    resultReset(result);

    for (size_t i = 0; i < SENSOR_ARRAY_LEN(s_accgyroDrivers); ++i) {
        sensorDevSetBus(&gyro->dev, bus);
        gyro->type = IMU_TYPE_UNKNOWN;
        gyro->initFn = NULL;
        gyro->readFn = NULL;
        if (!table[i].detect(gyro)) {
            resultNoteId(result, &gyro->dev);
            continue;
        }
        resultNoteId(result, &gyro->dev);
        if (runInit) {
            if (gyro->initFn == NULL || !gyro->initFn(gyro)) {
                gyro->dev.healthy = false;
                result->status = SENSOR_PROBE_INIT_FAILED;
                continue;
            }
        }
        result->status = SENSOR_PROBE_OK;
        result->driverName = table[i].name;
        return true;
    }

    resultFinishMiss(result);
    return false;
}

static bool compassWalk(busDevice_t *bus, magDev_t *mag, bool runInit,
                        sensorDetectResult_t *result)
{
    sensorDetectResult_t local;
    const compassDriver_t *table = sensorCompassDrivers(NULL);

    if (mag == NULL || bus == NULL) {
        resultReset(result);
        return false;
    }
    if (result == NULL) {
        result = &local;
    }
    resultReset(result);

    for (size_t i = 0; i < SENSOR_ARRAY_LEN(s_compassDrivers); ++i) {
        sensorDevSetBus(&mag->dev, bus);
        mag->type = MAG_NONE;
        mag->initFn = NULL;
        mag->readFn = NULL;
        if (!table[i].detect(mag)) {
            resultNoteId(result, &mag->dev);
            continue;
        }
        resultNoteId(result, &mag->dev);
        if (runInit) {
            if (mag->initFn == NULL || !mag->initFn(mag)) {
                mag->dev.healthy = false;
                result->status = SENSOR_PROBE_INIT_FAILED;
                continue;
            }
        }
        result->status = SENSOR_PROBE_OK;
        result->driverName = table[i].name;
        return true;
    }

    resultFinishMiss(result);
    return false;
}

static bool baroWalk(busDevice_t *bus, baroDev_t *baro, bool runInit,
                     sensorDetectResult_t *result)
{
    sensorDetectResult_t local;
    const baroDriver_t *table = sensorBaroDrivers(NULL);

    if (baro == NULL || bus == NULL) {
        resultReset(result);
        return false;
    }
    if (result == NULL) {
        result = &local;
    }
    resultReset(result);

    for (size_t i = 0; i < SENSOR_ARRAY_LEN(s_baroDrivers); ++i) {
        sensorDevSetBus(&baro->dev, bus);
        baro->initFn = NULL;
        baro->startFn = NULL;
        baro->readFn = NULL;
        if (!table[i].detect(baro)) {
            resultNoteId(result, &baro->dev);
            continue;
        }
        resultNoteId(result, &baro->dev);
        if (runInit) {
            if (baro->initFn == NULL || !baro->initFn(baro)) {
                baro->dev.healthy = false;
                result->status = SENSOR_PROBE_INIT_FAILED;
                continue;
            }
        }
        result->status = SENSOR_PROBE_OK;
        result->driverName = table[i].name;
        return true;
    }

    resultFinishMiss(result);
    return false;
}

bool sensorDetectChain(sensorClass_t sensorClass, busDevice_t *bus,
                       void *device, sensorDetectResult_t *result)
{
    switch (sensorClass) {
    case SENSOR_CLASS_ACCGYRO:
        return accgyroWalk(bus, (gyroDev_t *)device, false, result);
    case SENSOR_CLASS_COMPASS:
        return compassWalk(bus, (magDev_t *)device, false, result);
    case SENSOR_CLASS_BARO:
        return baroWalk(bus, (baroDev_t *)device, false, result);
    default:
        resultReset(result);
        return false;
    }
}

bool sensorDetectAndInitChain(sensorClass_t sensorClass, busDevice_t *bus,
                              void *device, sensorDetectResult_t *result)
{
    switch (sensorClass) {
    case SENSOR_CLASS_ACCGYRO:
        return accgyroWalk(bus, (gyroDev_t *)device, true, result);
    case SENSOR_CLASS_COMPASS:
        return compassWalk(bus, (magDev_t *)device, true, result);
    case SENSOR_CLASS_BARO:
        return baroWalk(bus, (baroDev_t *)device, true, result);
    default:
        resultReset(result);
        return false;
    }
}

bool sensorAccgyroDetectForType(gyroDev_t *gyro, const busDevice_t *bus,
                                imuType_t type, sensorDetectResult_t *result)
{
    sensorDetectResult_t local;
    const accgyroDriver_t *table = sensorAccgyroDrivers(NULL);

    resultReset(result);
    if (gyro == NULL || bus == NULL) {
        return false;
    }
    if (result == NULL) {
        result = &local;
        resultReset(result);
    }

    for (size_t i = 0; i < SENSOR_ARRAY_LEN(s_accgyroDrivers); ++i) {
        if (table[i].type != type) {
            continue;
        }
        sensorDevSetBus(&gyro->dev, bus);
        gyro->type = IMU_TYPE_UNKNOWN;
        gyro->initFn = NULL;
        gyro->readFn = NULL;
        if (!table[i].detect(gyro)) {
            resultNoteId(result, &gyro->dev);
            result->status = result->whoAmIValid ? SENSOR_PROBE_WRONG_ID
                                                 : SENSOR_PROBE_ABSENT;
            return false;
        }
        resultNoteId(result, &gyro->dev);
        result->status = SENSOR_PROBE_OK;
        result->driverName = table[i].name;
        return true;
    }
    return false;
}

bool sensorAccgyroInitForType(gyroDev_t *gyro, const busDevice_t *bus,
                              imuType_t type, sensorDetectResult_t *result)
{
    if (!sensorAccgyroDetectForType(gyro, bus, type, result)) {
        return false;
    }
    if (gyro->initFn == NULL || !gyro->initFn(gyro)) {
        gyro->dev.healthy = false;
        if (result != NULL) {
            result->status = SENSOR_PROBE_INIT_FAILED;
        }
        return false;
    }
    return true;
}

const char *sensorProbeStatusName(sensorProbeStatus_t status)
{
    switch (status) {
    case SENSOR_PROBE_OK:
        return "ok";
    case SENSOR_PROBE_WRONG_ID:
        return "wrong-id";
    case SENSOR_PROBE_INIT_FAILED:
        return "init-failed";
    case SENSOR_PROBE_ABSENT:
    default:
        return "absent";
    }
}
