/*
 * C4 - magnetometer calibration and mounting.
 *
 * Contract: docs/fc/components/c4-mag-calibration.md sections 3, 4 and 5.
 * Extension required by the generation task: the C1-backed mounting map that
 * replaces the old per-driver "mz = -z" assumption.
 *
 * Axes: magnetometer drivers report raw chip axes (S3).  Calibration removes
 * hard-iron offset and applies a soft-iron matrix in that chip frame.  The
 * mount layer then maps the calibrated vector into the body frame
 * (X forward, Y right, Z down, see docs/fc/02-coordinate-and-units.md).
 *
 * Numeric formats: all values are integers.  magSample_t and every
 * magCalib_t/magMount_t term are Q15; offsets and fieldMagnitude are gauss,
 * matrix terms are ratios.
 *
 * C1 parameters (all persisted by C2):
 *   mag_ofs_x/y/z    Q15 gauss     hard-iron offset
 *   mag_scale_x/y/z  Q15 ratio     soft-iron diagonal scale
 *   mag_axis_perm    I32 0..5      one of six axis permutations
 *   mag_axis_sign    I32 0..7      bit i negates body axis i; default 4 (Z down)
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "fixed.h"
#include "mag.h"

#define MAG_CAL_SAMPLES 300

typedef struct {
    q15_t offset[3];
    q15_t matrix[9];
    q15_t fieldMagnitude;
    bool  valid;
} magCalib_t;

typedef struct {
    uint8_t perm[3]; /* body axis i takes chip axis perm[i] */
    uint8_t sign;    /* bit i negates body axis i */
} magMount_t;

/* Axis permutation codes for mag_axis_perm. */
#define MAG_AXIS_PERM_XYZ 0u
#define MAG_AXIS_PERM_XZY 1u
#define MAG_AXIS_PERM_YXZ 2u
#define MAG_AXIS_PERM_YZX 3u
#define MAG_AXIS_PERM_ZXY 4u
#define MAG_AXIS_PERM_ZYX 5u

/* mag_axis_sign bit for body axis i. */
#define MAG_AXIS_SIGN_X 0x01u
#define MAG_AXIS_SIGN_Y 0x02u
#define MAG_AXIS_SIGN_Z 0x04u

bool magCalibInit(void);
void magCalibStart(void);
void magCalibSample(const magSample_t *s);
bool magCalibFinish(magCalib_t *out);
void magCalibAbort(void);
void magCalibApply(const magCalib_t *c, magSample_t *inout);

/* Default mount: identity permutation with Z negated (Z-down body frame). */
void magMountDefault(magMount_t *m);
void magMountApply(const magMount_t *m, const magSample_t *in, magSample_t *out);
void magCalibApplyMounted(const magCalib_t *c, const magMount_t *m,
                          magSample_t *inout);

bool magMountFromParams(magMount_t *m);
bool magMountToParams(const magMount_t *m);
bool magCalibLoadParams(magCalib_t *c);
bool magCalibStoreParams(const magCalib_t *c);
