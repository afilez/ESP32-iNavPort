# M4 / Attitude service

Input revision: `docs/fc/components/m4-attitude-service.md` (draft),
`main/attitude/quat.h`, `main/attitude/mahony.h`, `main/sensors/mpu6050.h`,
`main/protocol/msp/msp_fc.h`, `main/fc_main.c`,
`docs/fc/02-coordinate-and-units.md` §3.1/§3.2.

Produced:
- `main/attitude/attitude.h`
- `main/attitude/attitude.c`
- `test/spec/test_attitude.c`
- `test/CMakeLists.txt` (`test_attitude`)
- `main/CMakeLists.txt` (`attitude/attitude.c` in SRCS)
- `main/fc_main.c` (`attitudeInit`/`attitudeUpdate`, strong
  `mspFcSnapshotAttitude`)
- `docs/fc/evidence/M4/M4-record.md`

## Interface

`attitude.h` matches §3: `attitudeSnapshot_t`, `attitudeInit`,
`attitudeUpdate`, `attitudeGetSnapshot`, `attitudeMissedDeadlines`,
`attitudeApplyCalibration`. Units are centidegrees/Q1.30/milliseconds as
required by `02-coordinate-and-units.md`.

## Behaviour

- Publication is a seqlock: `seq` is incremented before the snapshot copy and
  again after it. `attitudeGetSnapshot` retries while `seq` is odd or changed
  between the two reads.
- `valid` is true only when the IMU has been detected (`attitudeInit` probe or
  a successful read) and `(platformMillis() - timestampMs) < 20`. A transient
  read failure therefore stays valid while the last good sample is younger
  than 20 ms; after that the age check clears `valid`.
- `timestampMs` freezes at the last good sample when the read fails.
- A failed read leaves the last attitude untouched and publishes it with
  `valid = false`, so MSP keeps the last good angles.
- `attitudeInit` loads `att_kp`/`att_ki`/`att_accel_lpf` with `paramGet` and
  falls back to 32768/1311/7282. It probes the IMU once; a failed probe
  returns `false` while the getter remains usable and reports `valid = false`.
- Deadline measurement: `platformMicros()` at entry and exit, 2000 us limit,
  one increment per overrun, snapshot still published.
- Per update: `mpu6050Read` -> normalise raw int16 to Q15 -> `mahonyUpdate`
  (integrate + correct + normalise) -> `quatNormalize` -> `quatToEuler` ->
  seqlock publish.

## Deviations

1. **S4 sensor bus absent.** The document calls `sensorBusProcess500Hz`;
   S4 does not exist, so `attitudeUpdate` calls `mpu6050Read()` directly.
   Recorded I2C read time: 0.39 ms per read (figure from the generation task;
   not re-measured in this session).
2. **Callback rate.** `fc_main` keeps its 1 ms loop and calls
   `attitudeUpdate()` every iteration, not at a fixed 500 Hz. `dtUs` is
   measured with `platformMicros`; 0 or >10000 us falls back to the documented
   2000 us period. The 2 ms deadline check is unchanged.
3. **Call order.** M3 `mahonyUpdate` performs the quaternion integration and
   normalisation internally. A separate `quatIntegrate` before it would
   integrate twice, so the implemented order is
   read -> `mahonyUpdate` (integrate) -> `quatNormalize` -> Euler -> publish.
4. **Seqlock stress.** The public interface exposes no writer seam, so a forced
   reader/writer interleave cannot be scheduled in the single-threaded Unity
   harness. The test reads the snapshot 1000 times after updates and asserts
   that the copied quaternion and the copied Euler angles are always
   bit-consistent and range-valid; a torn copy would break that equality.
   True preemption interleaving remains covered by inspection only.
5. **IMU sampling duplication.** `fc_main` still runs its 10 ms `imuPoll` for
   `MSP_RAW_IMU` while the attitude service reads the IMU every loop
   iteration. Both use S1; the extra bus load is part of deviation 1.
6. **Snapshot on boot.** `attitudeInit` publishes an identity snapshot so
   `attitudeGetSnapshot` works before the first `attitudeUpdate`; `valid` is
   false until a sample is read.

## Build and test evidence

```
$ cmake -S test -B test/build && cmake --build test/build -j
[100%] Built target test_attitude

$ cd test/build && ctest --output-on-failure
      Start  1: test_units
 1/16 Test  #1: test_units .......................   Passed    0.00 sec
 2/16 Test  #2: test_fixed_primitives ............   Passed    0.63 sec
 3/16 Test  #3: test_fixed_transcendental ........   Passed    0.56 sec
 4/16 Test  #4: test_fixed_composition ...........   Passed    0.33 sec
 5/16 Test  #5: test_fc_log ......................   Passed    0.00 sec
 6/16 Test  #6: test_param_defaults ..............   Passed    0.00 sec
 7/16 Test  #7: test_mpu6050 .....................   Passed    0.00 sec
 8/16 Test  #8: test_bmp180 ......................   Passed    0.00 sec
 9/16 Test  #9: test_mag .........................   Passed    0.00 sec
10/16 Test #10: test_msp_fc ......................   Passed    0.00 sec
11/16 Test #11: test_console .....................   Passed    0.00 sec
12/16 Test #12: test_param .......................   Passed    0.00 sec
13/16 Test #13: test_quat ........................   Passed    0.20 sec
14/16 Test #14: test_mahony ......................   Passed    0.01 sec
15/16 Test #15: test_attitude ....................   Passed    0.00 sec
16/16 Test #16: test_storage .....................   Passed    0.00 sec

100% tests passed, 0 tests failed out of 16

Total Test time (real) =   1.94 sec
```

`test_attitude`: 6 tests, 0 failures.

- `test_identity_level_stays_level` — level accel/zero gyro stays at 0 cdeg,
  `valid = true`, no missed deadlines.
- `test_tilt_converges_and_matches_m2_conversion` — 90 deg right-wing-down
  accel converges to roll 9000 cdeg (+-200) after 1000 steps; snapshot Euler
  equals `quatToEuler(snapshot.q)`.
- `test_missing_imu_reports_invalid` — `attitudeInit` returns false, getter
  returns a snapshot with `valid = false`; `attitudeGetSnapshot(NULL)` false.
- `test_sample_older_than_twenty_ms_is_stale` — failed read after 21 ms gives
  `valid = false`, frozen timestamp and frozen angles.
- `test_deadline_overrun_counts_once_and_publishes` — a simulated 3000 us
  callback increments `attitudeMissedDeadlines` by exactly one and still
  publishes a valid snapshot.
- `test_seqlock_snapshot_is_never_internally_torn` — 1000 reads, quaternion
  and Euler fields consistent, angles in range, stable snapshot.

Strict host compile of the new module:

```
$ gcc -std=c11 -Wall -Wextra -Werror -I main -I main/math -I main/attitude \
      -I main/sensors -I main/config -I hw -I third_party/libfixmath \
      -c main/attitude/attitude.c -o /tmp/opencode/attitude_strict.o
STRICT_OK
```

Firmware build:

```
$ . $IDF_PATH/export.sh
$ idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_gy87 build
[3/8] Building C object esp-idf/main/CMakeFiles/__idf_main.dir/attitude/attitude.c.obj
[4/8] Linking C static library esp-idf/main/libmain.a
[6/8] Linking CXX executable sensor_converter.elf
[7/8] Generating binary image from built executable
Successfully created esp32c6 image.
Generated /home/felix/Downloads/sensor_converter/build_fc/sensor_converter.bin
[8/8] ... check_sizes.py ...
sensor_converter.bin binary size 0x38fe0 bytes. Smallest app partition is 0x100000 bytes. 0xc7020 bytes (78%) free.

Project build complete.
```

Exit code 0. Not verified on hardware: `MSP_ATTITUDE` over the USB
Serial/JTAG console, GY-87 orientation and the 20 ms validity age still need
bench work.
