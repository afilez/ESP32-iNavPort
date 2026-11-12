# iNav-native sign contract — 2026-11-11

Recorded: 2026-11-11
Reference: iNav 8.0.0 at `/home/felix/Downloads/inav`
Scope: sign-contract correction in the working tree; documentation and evidence.

**Status: host-tested and build-tested. The C6 image with no sensor alignment
is flashed; the intentional inverted mounting is preserved. Hardware motion
verification is pending.** Attitude startup truthfulness is still the open
Mahony identity-initialization defect; a measured multi-axis motion check has
not been performed.

## 1. Internal contract

- Body frame: **X forward, Y left, Z up**, right-handed.
- Euler: roll positive **right-wing-down**; pitch positive **nose-down**; yaw
  is the **compass heading**, clockwise positive, wrapped 0..35999
  centidegrees.
- `quatToEuler()` extracts iNav `imuUpdateEulerAngles()`:
  `roll = atan2(R21, R22)`, `pitch = pi/2 - acos(-R20)`,
  `yaw = -atan2(R10, R00)`, then adds 3600 to a negative yaw.
- `quatFromEuler()` uses the `-yaw / 2` half-angle, matching
  `imuComputeQuaternionFromRPY()`.
- Publication is direct; there is no frame reflection.
- Control reads the prepared (calibrated + board-rotated) sample and uses
  `+gx`, `+gy`, `+gz` unchanged.
- `MSP_RAW_IMU` and HIL transmit the internal body values with no extra axis
  negation.
- The invented `imu_axis_perm` / `imu_axis_sign` mount layer was removed on
  2026-11-11 (storage v28). No sensor alignment is applied, so the intentional
  inverted chip mounting is preserved; only `align_board_roll/pitch/yaw`
  remains in `attitude.c`.

The INAV-X-Plane-HITL plugin signs used by the earlier audit are the
**simulator wire protocol**, not iNav's internal body frame.

## 2. iNav source citations

| Concern | Citation | What it shows |
|---|---|---|
| Euler extraction | `src/main/flight/imu.c:566-568` | `roll = atan2(rMat[2][1], rMat[2][2])`; `pitch = pi/2 - acos(-rMat[2][0])`; `yaw = -atan2(rMat[1][0], rMat[0][0])` |
| Yaw wrap | `src/main/flight/imu.c:570-571` | negative yaw gets `+3600`, giving 0..3599 deci-degrees |
| Quaternion yaw half-angle | `src/main/flight/imu.c:244-247` | the `imuComputeQuaternionFromRPY()` half-angle block; the yaw terms are `cos/sin(-initialYaw * 0.5)` at 246-247 |
| Aligned gyro | `src/main/sensors/gyro.c:476-483` | zero calibration, then `applySensorAlignment()` and `applyBoardAlignment()`, then `gyroADCf` |
| Control rates | `src/main/flight/pid.c:1189-1192` | the rate loop; `pidState[axis].gyroRate = gyro.gyroADCf[axis]` at 1192 with no negation |
| `MSP_RAW_IMU` | `src/main/fc/fc_msp.c:480-495` | `lrintf(acc.accADCf[i] * 512)` and `gyroRateDps(i)` as stored |
| HIL sample ingest | `src/main/fc/fc_msp.c:4040-4050` | wire accel `/1000` into `acc.accADCf`, wire gyro `/16` into `gyro.gyroADCf`; no sign conversion |
| Proper rotations only | `src/main/sensors/boardalignment.c:112-160` | `applySensorAlignment()` has exactly the eight `det = +1` cases; `applyBoardAlignment()` is a rotation matrix |

## 3. Exact code changes

### 3.1 Yaw formula and quaternion build

- `main/math/fixed.c` `q30ToYawCdeg()` now returns
  `-radToCdeg(radAtan2(...))`, matching iNav's
  `yaw = -atan2(R10, R00)`.
- `main/attitude/quat.c` `quatFromEuler()` now uses
  `radSinCos(cdegToRad(-(yawCdeg / 2)), ...)`, matching
  `flight/imu.c:246-247`.

### 3.2 Publication

- `main/attitude/attitude.c` adds `publishEuler()` and publishes
  `quatToEuler()` unchanged from both `publishSnapshot()` and
  `publishInvalidSnapshot()`.
- `publishTruthSnapshot()` passes the HIL truth Euler through unchanged and
  rebuilds the quaternion from the same triple.

### 3.3 Prepared sample and control

- `main/attitude/attitude.c` stores `s_preparedImu` after gyro bias,
  accelerometer calibration and board rotation, and exposes it through
  `attitudeGetPreparedImu()`.
- `main/control/control.c` `controlRunAttitudeLoop()` reads that prepared
  sample through `attitudeGetPreparedImu()` and uses
  `rollRate = +gx`, `pitchRate = +gy`, `yawRate = +gz`.

### 3.4 MSP and HIL

- `main/fc_main.c` `mspFcSnapshotImu()` returns
  `attitudeGetPreparedImu()` instead of the raw mount sample.
- `main/protocol/msp/msp_fc.c` `writeRawImu()` keeps only accel `/4` and gyro
  `/16` scaling; no axis is negated.
- `main/protocol/msp/msp_fc.c` `handleSimulator()` keeps only accel `/1000`
  and gyro `/16` conversion; the `ay`, `gy` and `gz` negations were removed.

### 3.5 Mount

- The custom `imu_axis_perm` / `imu_axis_sign` parameters and the
  `sensor_bus.c` `imuMountLoad/Apply` layer were deleted. They are not iNav
  parameters and were a project invention.
- No sensor alignment is applied; the intentional inverted chip mounting is
  preserved. Only `align_board_roll/pitch/yaw` in `attitude.c` remains.
  `STORAGE_VERSION` is 28; old v27/v26 and v25-and-older blobs drop the removed
  rows while preserving all other parameters. `test_storage` loads a real v27
  blob and checks that the post-removal parameters survive.

### 3.6 Removed patches

- `-roll`, `-pitch`, `36000 - yaw` publication reflection.
- `pitchRate = -gy`, `yawRate = -gz`.
- `ay`, `gy`, `gz` negations in `MSP_RAW_IMU` and HIL ingest.
- `det(M)` gyro factor.
- Reflection mount maps.

## 4. Tests and builds

- Host tests: `ctest` in `test/build` → **89/89 passed, 0 failed**.
- ESP-IDF C6 build: **598672** bytes (`build_fc/sensor_converter.bin`).
- ESP-IDF S3 build: **576064** bytes (`build_s3/sensor_converter.bin`).
- The C6 image with no sensor alignment was flashed and the boot banner
  `TARGET: FC_C6_GY87` was observed. The intentional inverted mounting is
  preserved; startup attitude truthfulness remains the open Mahony
  initialization defect.

| Claim | Evidence | Status |
|---|---|---|
| Host test suite | `ctest` → 89/89, 0 failed | verified |
| C6 build size | `build_fc/sensor_converter.bin` = 598672 bytes | verified |
| S3 build size | `build_s3/sensor_converter.bin` = 576064 bytes | verified |
| C6 flash and boot banner | v28 + sensor alignment image flashed | verified |
| Storage v28 migration | real v27 blob load in `test_storage` | verified |
| Physical roll/pitch/yaw directions | none after the final build | **not verified** |
| Configurator motion checks | none | **not verified** |
| Physical sensor axis mapping | none | **not verified** |

## 4.1 SIL regression baseline

`tools/sil_run.sh` was run on the current working tree and on a pristine
`git archive HEAD` tree (with the untracked `test/vendor/unity` copied in so
the host build could link).

| Tree | Unexpected scenarios | Notes |
|---|---|---|
| Current iNav-native working tree | 7 | `manual_no_imu`, `gnss_track`, `nav_4wp_2km`, `angle_step`, `closed_loop_nav`, `nav_autoland`, `nav_emergency` |
| Pristine `HEAD` | 9 | the same 7 plus `imu_tilt` and `axis_steps` |

The sign correction therefore introduced **no new SIL regression**; it fixed
`imu_tilt` and `axis_steps`. The remaining 7 failures pre-date this change.
`closed_loop_nav` and `nav_4wp_2km` are the pre-existing SIL-harness gap
recorded in `docs/fc/altitude-z-estimator-gap.md`; the other five remain open
and are not claimed as fixed by this sign contract.

## 5. Explicitly not verified

- Physical roll/pitch/yaw motion directions after the final build. The board
  has not been checked for correct motion response.
- Configurator motion checks.
- Real sensor axis mapping: the custom `imu_axis_*` layer is gone and no
  sensor alignment is applied; the intentional inverted mounting is preserved.
  Attitude data at startup remains untrustworthy because Mahony starts at
  identity; that implementation defect is still open. A measured multi-axis
  motion check is also outstanding.
- `main/fc_main.c` `fcBuildLaunchInput()` still reads `s_imu` without board
  rotation. This is a source mismatch with the prepared sample, **not** a sign
  inversion, and it is unchanged by this correction.
- Navigation cross-track left/right and the traditional
  `nav_fw_land_dive_angle` path remain open, as recorded in
  `docs/fc/sign-direction-audit.md` §11.3.
