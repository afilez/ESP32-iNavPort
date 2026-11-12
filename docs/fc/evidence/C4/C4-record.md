# C4 / magnetometer calibration and mounting

> **Superseded (v31 raw magzero/maggain).** The q15/scale observations in this
> record belong to the pre-v31 pipeline and are invalid for v31. v31 stores raw
> `magzero_*`/`maggain_*` I16 counts (1024 unity); see
> `docs/fc/evidence/C4/mag-bench-2026-11-11.md` for the invalidated 2026-11-11
> session and the required re-capture. The history below is kept unchanged.

> Historical record. The project `magMount*` API and `mag_axis_*` rows were
> removed by OPEN-039 (storage v29). Runtime mounting now uses only iNav
> `align_mag` / `align_mag_roll/pitch/yaw` and board alignment in
> `sensor_bus.c`.

Input revision: `docs/fc/components/c4-mag-calibration.md` (draft),
`docs/fc/02-coordinate-and-units.md` (body frame and Q15 rules), frozen
`main/sensors/mag.h`, `main/sensors/qmc5883l.c`, `main/sensors/hmc5883l.c`,
`main/config/param.h`, `main/config/param_defaults.h`, `main/config/storage.h`.

Produced:
- `main/sensors/mag_cal.h`, `main/sensors/mag_cal.c`
- `main/sensors/qmc5883l.c`, `main/sensors/hmc5883l.c` (raw chip Z output)
- `main/config/param_defaults.c` (8 C4 entries), `main/config/param.c`
  (table version 1 -> 2)
- `main/CMakeLists.txt` (`sensors/mag_cal.c`)
- `test/spec/test_mag_cal.c`, `test/CMakeLists.txt` (`test_mag_cal`)
- `test/spec/test_mag.c`, `test/spec/test_param.c`,
  `test/spec/test_param_defaults.c` (expectations)

Build:
`cmake -S test -B test/build && cmake --build test/build -j` -> exit 0

Tests: `cd test/build && ctest --output-on-failure` -> 35/35 passed, 0 failed.
`./test_mag_cal` -> 16 Tests 0 Failures 0 Ignored.
`./test_mag` -> 6 Tests 0 Failures 0 Ignored.
`./test_param` -> 14 Tests 0 Failures 0 Ignored.
`./test_param_defaults` -> 5 Tests 0 Failures 0 Ignored.
`./test_console` -> 48 Tests 0 Failures 0 Ignored.

FC firmware:
`. $IDF_PATH/export.sh && idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_gy87 build`
-> exit 0, no warnings from the changed files.
`sensor_converter.bin binary size 0x4ef50 bytes`, 69% of the app partition
free.

## Implementation notes

Path: the task allowed `main/sensors/mag_cal.*` or the document path
`main/calibration/mag_calib.*`; this segment uses the task's first path so the
mount layer sits beside the S3 drivers it consumes.

Interface: `magCalib_t`, `magCalibInit`, `magCalibStart`, `magCalibSample`,
`magCalibFinish`, `magCalibAbort`, `magCalibApply` follow §3 exactly.
Additions required by the generation task:

```
magMount_t { uint8_t perm[3]; uint8_t sign; }
magMountDefault / magMountApply / magCalibApplyMounted
magMountFromParams / magMountToParams
magCalibLoadParams / magCalibStoreParams
```

Calibration runs in raw chip axes. `magCalibApply` subtracts `offset`, applies
the row-major Q15 `matrix`, and saturates each axis to int16. `magMountApply`
then applies `out[i] = sign_i * calibrated[perm[i]]`; the default is
`perm = {0,1,2}` with `sign = 4` (negate Z), i.e. identity with Z down.

## C1 parameters (persisted through C2)

| Name | Type | Default | Meaning |
|---|---|---|---|
| `mag_ofs_x/y/z` | Q15 | 0 | hard-iron offset, gauss |
| `mag_scale_x/y/z` | Q15 | 32767 | soft-iron diagonal scale (0.99997 = 1.0) |
| `mag_axis_perm` | I32 0..5 | 0 | one of the six axis permutations |
| `mag_axis_sign` | I32 0..7 | 4 | bit i negates body axis i; bit 2 = Z down |

Permutation codes are `XYZ=0, XZY=1, YXZ=2, YZX=3, ZXY=4, ZYX=5`. The C4
entries are inside the existing `PARAM_DEFAULTS_NO_MIXER` guard because the
host console fixture pins its expected `get` listing to the four attitude
entries; the production table is untouched by that guard. The table version is
bumped to 2 so old blobs are rejected on layout change.

## Algorithm

- Exactly 300 samples are buffered; later samples are discarded.
- `magCalibFinish` rejects fewer than 300 samples and rejects coverage that
  does not touch all eight octants. These failures leave `out` untouched.
- Sphere centre: least squares on the centred moments
  `M = sum((p-u)(p-u)^T)`, `M*c = b/2`; rows are normalised by the diagonal
  and solved in Q16.16 by Gauss-Seidel (M is symmetric positive definite).
  No 128-bit type is required.
- `fieldMagnitude` is the mean sample radius in Q15 gauss.
- If the raw radius spread `(max-min)/mean` exceeds 10%, a diagonal soft-iron
  scale `minExtent/extent_i` is fitted and the residual is re-evaluated. The
  result is `valid` only when the resulting spread is at most 10%.
- A completed fit with residual over 10% returns `true` with `valid == false`
  so the caller can keep yaw gyro-only; it is not a structural failure.
- Soft iron is diagonal only. A full ellipsoid fit is optional in §4 and is
  not implemented; matrix off-diagonals are always zero.

## Driver change

`qmc5883lRead` and `hmc5883lRead` now return the chip Z axis without the old
`mz = -z` software inversion. `test_mag` asserts positive and negative raw Z
for both chips, and the default mount reproduces the previous Z-down result
at the calibration/mount boundary.

## Deviations

- `magCalibStart` is `void` per §3. §5 says "start returns false" when there
  is no magnetometer; that cannot be represented by the §3 signature. The
  caller still detects a missing device through `magRead`/`magInit`.
- Full ellipsoid fit is not implemented (optional in §4). The task requires
  hard-iron, soft-iron diagonal and mounting only.
- `magCalibStoreParams` persists only the matrix diagonal because C1 exposes
  only `mag_scale_x/y/z`; off-diagonal matrix terms have no parameter.
- For a non-spherical field the reported `fieldMagnitude` is the corrected
  radius after the min-extent normalisation, not an absolute gauss value.
- Mounting parameters are a task extension beyond the C4 document, which has
  no mounting section.

Next: component complete.

Open questions:
- Bench validation of the raw-chip-axis change on a real QMC5883L/HMC5883L
  (the previous Z inversion was board-specific).
- Whether a full 3x3 soft-iron fit is needed once C1 has cross-term slots.
- Wiring `magCalibApplyMounted` into the sensor/attitude path is outside C4
  (attitude service was not modified).

Process note: one read-only `git status` was issued during initial file
inspection; no git write operation was performed.
