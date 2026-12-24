/*
 * C4 - magnetometer calibration.
 *
 * Contract: docs/fc/components/c4-mag-calibration.md sections 3 and 4.
 *
 * Axes: magnetometer drivers report raw chip axes (S3).  Calibration removes
 * hard-iron zero and applies a per-axis raw gain in that chip frame.  Runtime
 * mounting is owned by sensor_bus.c and follows iNav's align_mag,
 * align_mag_roll/pitch/yaw and board alignment rules; there is no project
 * mount-map parameter layer.
 *
 * Numeric format: both arrays are raw chip counts.  zero is the hard-iron
 * centre and gain is the iNav magGain with 1024 unity
 * (compass.c:455-475).  Physical and normalized views are derived later.
 *
 * C1 parameters (all persisted by C2):
 *   magzero_x/y/z    I16 raw counts    hard-iron zero
 *   maggain_x/y/z    I16 raw counts    per-axis gain, 1024 unity
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/* iNav stores magGain with 1024 as unity and applies (raw - zero) * 1024 /
 * gain (compass.c:76, compass.c:460-462). */
#define MAG_CAL_GAIN_UNITY 1024

typedef struct {
    int16_t zero[3];
    int16_t gain[3];
    bool    valid;
} magCalib_t;

bool magCalibInit(void);

/* iNav COMPASS_CALIBRATED is the inverse of the neutral config: all zero
 * offsets and all 1024 gains (compass.c:373-381). */
bool magCalibIsNeutral(const magCalib_t *c);

bool magCalibLoadParams(magCalib_t *c);
bool magCalibStoreParams(const magCalib_t *c);

/* Live non-neutral check from the bound zero/gain fields.  No parameter
 * lookup or table scan is performed; returns false before magCalibInit()
 * bound the table. */
bool magCalibValid(void);
