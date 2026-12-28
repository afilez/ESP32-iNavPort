# C3 / accelerometer and gyroscope calibration

Input revision: `docs/fc/components/c3-calibration.md` (draft), `main/sensors/mpu6050.h`,
`main/sensors/sensor_bus.h`, `main/config/param.h`, `main/config/param_defaults.c`,
`main/cli/console.c`, `main/fc_main.c`.

Produced:
- `main/sensors/calibration.h`, `main/sensors/calibration.c`
- `main/config/param_defaults.c` (9 C3 entries), `main/config/param.c`
  (table version 3 -> 4)
- `main/cli/console.c` (`calib` command)
- `main/fc_main.c` (raw/corrected IMU split, 100 Hz calibration service,
  attitude/calibration install at boot and on `CALIB_DONE`)
- `main/CMakeLists.txt` (`sensors/calibration.c`)
- `test/spec/test_calibration.c`, `test/CMakeLists.txt` (`test_calibration`,
  `test_console` source list)
- `test/spec/test_console.c` (help row, 4 command tests, capacity probe)
- `test/spec/test_param.c`, `test/spec/test_param_defaults.c` (count 66 -> 75)
- `docs/fc/evidence/C3/C3-record.md`

## Build and test evidence

Host:

```
$ cmake -S test -B test/build && cmake --build test/build -j
...
[100%] Built target sil_runner
exit 0

$ cd test/build && ctest --output-on-failure
100% tests passed, 0 tests failed out of 44
Total Test time (real) =   2.74 sec
```

Focused executables:

```
./test_calibration -> 10 Tests 0 Failures 0 Ignored
./test_console     -> 52 Tests 0 Failures 0 Ignored
./test_param       -> 15 Tests 0 Failures 0 Ignored
./test_param_defaults -> 6 Tests 0 Failures 0 Ignored
```

FC firmware:

```
$ . tools/reference/esp-idf/export.sh
$ idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_gy87 build
...
[12/12] check_sizes.py ...
sensor_converter.bin binary size 0x50550 bytes. Smallest app partition is
0x100000 bytes. 0xafab0 bytes (69%) free.

Project build complete.
exit 0
```

`grep -i warning` on the FC build log: no matches.

## Interface

`main/sensors/calibration.h` implements the §3 names and types:
`calibState_t`, `calibResult_t`, `calibInit`, `calibStart`, `calibAbort`,
`calibProcess`, `calibGetState`, `calibGetProgress`, `calibGetResult`.
Additions required by the generation task:

```
calibLoadParams / calibStoreParams
calibApplyImu
calibFillAttitude
calibRejectCount
calibLastReason
```

`calibResult_t` keeps the §3 shape. All numeric fields are q15 normalised to
the configured full scale (2000 dps, 16 g): 1 g is 2048 LSB, 2 dps is about
33 LSB, so a raw MPU6050 sample is already in the same scale to within 0.1%.
`calibApplyImu` performs `gyro = raw - bias` and
`accel = ((raw - offset) * scale + 0x4000) >> 15`, with int16 saturation.

## C1 parameters (persisted through C2)

| Name | Type | Default | Meaning |
|---|---|---|---|
| `gyro_bias_x/y/z` | Q15 | 0 | normalised dps; stored after clamping to +-5 dps |
| `accel_ofs_x/y/z` | Q15 | 0 | normalised g; stored after clamping to +-1 g |
| `accel_scale_x/y/z` | Q15 | 32767 | ratio; 32767 is unity (no 32768 in q15) |

The nine entries sit inside `PARAM_DEFAULTS_NO_MIXER`, like C4/O5, so the
console golden fixture still sees only the four attitude entries. The table
version is bumped to 4 because the payload layout changed; an old blob is
rejected by C2 and defaults are restored.

## Behaviour

- Six-face order is `+Z, -Z, +Y, -Y, +X, +X`. A face is defined by the axis
  that reads +1 g (or -1 g): `+Z` means the sensor +Z axis reports +1 g.
  200 samples per face.
- A sample is accumulated for the current face only when the expected axis is
  dominant, its value is 0.9..1.1 g, the other axes are within 0.5 g, and all
  gyro axes are below 2 dps. A wrong pose stalls progress instead of poisoning
  a mean.
- Per axis, `offset = (posMean + negMean) / 2` and
  `scale = 134217728 / (posMean - negMean)` (2 * 1 g * 32768), saturated to
  32767. Any non-positive denominator or out-of-range offset fails the run.
- Gyro bias is the rounded mean of 200 stationary samples, clamped to
  +-5 dps.
- `calibStart` refuses when the last raw sample is missing or moving
  (any gyro axis >= 2 dps, or |accel| outside 0.9..1.1 g). The refusal reason
  is available through `calibLastReason()`.
- The 60 s window starts at `calibStart`; expiry sets `CALIB_ERROR`, clears
  progress, and leaves the previous result and `validMask` untouched.
- Results are written to C1 only when both the solve and the parameter store
  succeed; `CALIB_DONE` follows.
- `calibAbort` returns to `CALIB_IDLE` and keeps the previous result.
- On load, a group outside its range is replaced by identity and increments
  `calibRejectCount()`; the valid bit for that group is cleared.

## Apply path

`fc_main` keeps both `s_imuRaw` and the corrected `s_imu`:

- `calibProcess` receives `s_imuRaw` so calibration never feeds back its own
  correction.
- `s_imu` is `calibApplyImu(raw)` and is what `mspFcSnapshotImu` exposes.
- After `attitudeInit` and on every `CALIB_DONE` transition,
  `calibFillAttitude` converts the normalised q15 group to the physical
  Q16.16 arrays expected by the existing M4 `attitudeApplyCalibration()`
  (`gyro * 4000`, `accel * 32`). The M4 service therefore applies the same
  correction to the samples used by control, nav and telemetry.

## CLI

`calib` is registered in the iNav-style command table after `bootlog`:

```
calib status          -> calibration: <state>, progress <n>%
calib accel|accelcal  -> start six-face accelerometer calibration
calib gyro|gyrocal    -> start stationary gyro bias calibration
calib abort           -> abort the active run
```

This is the documented non-interactive variant. iNav's `accelcal` prompts for
six separate confirmations; the current console is line-based and runs
commands from the 100 Hz control slot, so the six faces are identified from
the sample itself and the operator simply holds each face in turn. Status is
queried with `calib status`; progress is also visible there.

## Deviations

1. **Path.** The task allows `main/sensors/calibration.*`; §3 names
   `main/calibration/calib.h`. The task path is used so the component sits
   beside the S4 bus and S1 driver it consumes.
2. **`attitudeApplyCalibration` name collision.** §3 lists
   `attitudeApplyCalibration(const calibResult_t *)`, but M4 already exports
   `attitudeApplyCalibration(const q16_t[3], const q16_t[3], const q15_t[3])`
   and the task forbids modifying the attitude service. C3 therefore exposes
   `calibFillAttitude` and `calibApplyImu`, and `fc_main` bridges to M4.
3. **Sampling rate.** §4 says `calibProcess` runs in housekeeping at 10 Hz.
   At 10 Hz, 200 samples x 6 faces is 120 s, which cannot finish inside the
   fixed 60 s window. The service is called from the 100 Hz control slot with
   the latest raw sample (never from the 500 Hz callback), so a six-face run
   takes about 12 s of sample time. The timeout remains 60 s from start.
4. **Gyro sample count.** §3.1 leaves the stationary count open; C3 uses the
   same 200 samples as one accel face (about 2 s at 100 Hz).
5. **No automatic boot gyro bias.** L1 describes a boot-time bias. This
   generation task requires a user-invoked command, so calibration is started
   explicitly with `calib gyro`; the persisted result is loaded at boot.
6. **C4 fields present but unused.** `magOffset`, `magMatrix` and
   `CALIB_VALID_MAG` remain in `calibResult_t` per §3 but are not written by
   C3; C4 owns them.
7. **Face definition.** "Up" is defined by a +1 g reading on the named axis,
   matching the driver/coordinate convention. Opposite faces are what matter
   for offset and scale; the absolute sign convention is documented here.

## Hardware status

The board currently has no IMU ACK (hardware disconnected), so no bench
calibration was possible. Host tests and both builds are the evidence. Real
six-face residuals, gyro bias drift, the 100 Hz service duration and a
power-cycle capture remain bench work.

Open questions:
- Six-face residual acceptance bound is still `TBD` in §9; this
  implementation gates each face and the solved scale, not the residual.
- Whether the CLI should print the next expected face after each 200-sample
  block.
- Bench verification of `attitudeApplyCalibration` conversion with a live MPU.
