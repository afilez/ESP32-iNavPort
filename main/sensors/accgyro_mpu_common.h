/*
 * S1 - Shared MPU-family layer.
 *
 * Holds what is genuinely common to the MPU/ICM parts: register access through
 * a busDevice_t, the WHO_AM_I read, the shared init sequence and the 14-byte
 * accel/temperature/gyro burst. Follows iNav
 * drivers/accgyro/accgyro_mpu.c:75-140 (mpuGyroRead/mpuAccReadScratchpad).
 * There is no part number and no I2C address in this file.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "sensor_dev.h"

#define MPU_REG_SMPLRT_DIV      0x19U
#define MPU_REG_CONFIG          0x1AU
#define MPU_REG_GYRO_CONFIG     0x1BU
#define MPU_REG_ACCEL_CONFIG    0x1CU
#define MPU_REG_INT_PIN_CFG     0x37U
#define MPU_REG_ACCEL_XOUT_H    0x3BU
#define MPU_REG_PWR_MGMT_1      0x6BU
#define MPU_REG_WHO_AM_I        0x75U

#define MPU_INT_PIN_CFG_BYPASS_EN 0x02U

/* Scale constants for the configuration written by mpuConfigure():
 * GYRO_CONFIG 0x18 is FS_SEL=3 (+/-2000 dps, 16.4 LSB/dps) and
 * ACCEL_CONFIG 0x18 is AFS_SEL=3 (+/-16 g, 2048 LSB/g). */
#define MPU_GYRO_LSB_PER_DPS_X10 164
#define MPU_ACCEL_LSB_PER_G      2048

bool mpuRegisterWrite(const busDevice_t *bus, uint8_t reg, uint8_t value);
bool mpuRegisterRead(const busDevice_t *bus, uint8_t reg, uint8_t *data,
                     size_t len);
bool mpuWhoAmIRead(const busDevice_t *bus, uint8_t *whoAmI);
bool mpuConfigure(const busDevice_t *bus);
bool mpuReadSample(const busDevice_t *bus, imuSample_t *out);

/* Set or clear INT_PIN_CFG.I2C_BYPASS_EN (bit 1). iNav enables it in the MPU
 * init sequence (drivers/accgyro/accgyro_mpu6050.c:100-101) so that the aux
 * I2C bus is routed to the package pins and the AK8963 at 0x0C becomes
 * reachable (drivers/compass/compass_ak8963.c:35-38). Read-modify-write keeps
 * the other INT_PIN_CFG bits intact. The MPU part owns the register, so this
 * lives in the shared layer; the caller is the only owner of the MPU bus
 * handle (see sensor_bus.c magInitDev()). */
bool mpuSetI2cBypass(const busDevice_t *bus, bool enable);
