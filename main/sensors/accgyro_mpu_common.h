/*
 * S1 - Shared MPU-family layer.
 *
 * Holds what is genuinely common to the MPU/ICM parts: register access through
 * a busDevice_t, the WHO_AM_I read, the per-part init sequences and the 14-byte
 * accel/temperature/gyro burst. Follows iNav
 * drivers/accgyro/accgyro_mpu.c:75-140 (mpuGyroRead/mpuAccReadScratchpad).
 * There is no part number and no I2C address in this file.
 *
 * mpuPartInit() is the only implementation of the MPU-family register
 * sequences: both the sensor-bus registry chain (accgyro_mpu*.c) and the
 * legacy mpu6050.c entry points call it, so the two paths cannot diverge.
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

/* iNav bus speeds: BUS_SPEED_INITIALIZATION and BUS_SPEED_FAST. Units: Hz.
 *
 * The C6 board keeps the MPU init at 400 kHz: halI2cSetSpeed() tears down and
 * recreates the device handle for a 100 kHz init phase, and on this target the
 * MPU6050 NACKs the first configuration write after that transition (WHO_AM_I
 * still reads 0x68, but the part never becomes healthy).  The MPU6050 supports
 * 400 kHz, so init and steady state both run at BUS_SPEED_FAST here. */
#define MPU_INIT_SPEED_HZ 400000U
#define MPU_FAST_SPEED_HZ 400000U

/* iNav accgyro_mpu6050.c:80: settle after the PWR_MGMT_1 soft reset. */
#define MPU6050_RESET_SETTLE_MS 150U

/* Scale constants for the configuration written by mpuPartInit():
 * GYRO_CONFIG 0x18 is FS_SEL=3 (+/-2000 dps, 16.4 LSB/dps) and
 * ACCEL_CONFIG 0x18 is AFS_SEL=3 (+/-16 g, 2048 LSB/g). */
#define MPU_GYRO_LSB_PER_DPS_X10 164
#define MPU_ACCEL_LSB_PER_G      2048

bool mpuRegisterWrite(const busDevice_t *bus, uint8_t reg, uint8_t value);
bool mpuRegisterRead(const busDevice_t *bus, uint8_t reg, uint8_t *data,
                     size_t len);
bool mpuWhoAmIRead(const busDevice_t *bus, uint8_t *whoAmI);
bool mpuReadSample(const busDevice_t *bus, imuSample_t *out);

/*
 * Run the per-part initialization sequence for one MPU-family device.
 *
 * The sequence follows iNav: the bus is lowered to MPU_INIT_SPEED_HZ
 * (100 kHz, BUS_SPEED_INITIALIZATION), the part is reset and configured, and
 * the bus is raised to MPU_FAST_SPEED_HZ (400 kHz, BUS_SPEED_FAST) before
 * returning - on success and on every failure path, so a failed probe never
 * leaves the shared bus at the slow clock.
 *
 * Settle times use platformDelayMs(), the same seam the firmware platform and
 * the host fake clock provide: MPU6050 150 ms after the soft reset; MPU6500,
 * ICM20602 and MPU9250 100 ms after reset, after the signal-path reset and
 * after the wake write. MPU6500/ICM20602 add 15 ms after each configuration
 * write and a final 100 ms settle (iNav accgyro_mpu6500.c:77-109); MPU9250
 * uses the same reset/signal-path prologue before its configuration
 * (accgyro_mpu9250.c:78-95). SMPLRT_DIV is derived from the 20 Hz DLPF choice
 * at the 500 Hz sample rate (iNav accgyro_mpu.c:63-64), not hard-coded.
 *
 * INT_PIN_CFG.I2C_BYPASS_EN is written by the MPU6050/MPU9250 sequences, as in
 * iNav, so the GY-87 AK8963 behind the aux bus is reachable; mpuSetI2cBypass()
 * remains the runtime read-modify-write owner of that bit.
 *
 * Returns true only when every register write acknowledged and the fast clock
 * was restored. bus must be a valid I2C busDevice_t; type must name a part
 * this layer implements.
 */
bool mpuPartInit(const busDevice_t *bus, imuType_t type);

/* Set or clear INT_PIN_CFG.I2C_BYPASS_EN (bit 1). iNav enables it in the MPU
 * init sequence (drivers/accgyro/accgyro_mpu6050.c:100-101) so that the aux
 * I2C bus is routed to the package pins and the AK8963 at 0x0C becomes
 * reachable (drivers/compass/compass_ak8963.c:35-38). Read-modify-write keeps
 * the other INT_PIN_CFG bits intact. The MPU part owns the register, so this
 * lives in the shared layer; the caller is the only owner of the MPU bus
 * handle (see sensor_bus.c magInitDev()). */
bool mpuSetI2cBypass(const busDevice_t *bus, bool enable);
