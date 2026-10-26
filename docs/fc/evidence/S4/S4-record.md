# S4 / Sensor bus

Input revision: `docs/fc/components/s4-sensor-bus.md` (draft),
`main/sensors/mpu6050.h`, `main/sensors/bmp180.h`, `main/sensors/mag.h`,
`hw/hal_i2c.h`, `main/fc_main.c`,
`docs/fc/02-coordinate-and-units.md` §3.1/§3.2.

Produced:
- `main/sensors/sensor_bus.h`
- `main/sensors/sensor_bus.c`
- `test/spec/test_sensor_bus.c`
- `test/CMakeLists.txt` (`test_sensor_bus`)
- `main/CMakeLists.txt` (`sensors/sensor_bus.c` in SRCS)
- `main/fc_main.c` (bus init, 500 Hz/10 Hz polling, MSP snapshot from the bus)
- `docs/fc/evidence/S4/S4-record.md`

## Interface

`main/sensors/sensor_bus.h` matches §3 exactly: `sensorHealth_t`,
`sensorBusInit`, `sensorBusProcess500Hz`, `sensorBusProcess10Hz`,
`sensorBusGetImu`, `sensorBusGetBaro`, `sensorBusGetMag`,
`sensorBusHealth`. Samples reuse `imuSample_t`, `baroSample_t` and
`magSample_t` from S1/S2/S3.

## Behaviour

- `sensorBusInit` probes S1, S2, S3 in that order, once each, with no retry
  loop. It returns true when at least one device responded and false when all
  three are absent. It is idempotent for the process lifetime; a `TEST_MODE`
  reset is the only way to force a second probe (the symbol is not declared
  in the production header).
- `sensorBusProcess500Hz` reads the IMU first, advances the barometer state
  machine, then services the 20 ms magnetometer slot.
- Barometer conversion starts on a 100 ms (10 Hz) deadline measured with
  `platformMicros`; the BMP180 temperature/pressure state machine is advanced
  on every 500 Hz call so the 5-9 ms conversion windows are not missed.
  `sensorBusProcess10Hz` advances the same state machine for a housekeeping
  caller; it does not start a second conversion inside the deadline.
- Absent devices are not touched until 1 s has elapsed since the failure.
  A retry calls the driver init once and, on success, resumes sampling in the
  same call. IMU read failures and retry failures increment `imuErrors`;
  barometer errors use the delta of `bmp180ErrorCount()` so the bus counts
  exactly the driver-reported failures; magnetometer failures increment
  `magErrors`.
- Getters return false for NULL, an absent device or before the first sample
  and leave the caller buffer untouched. The last sample is retained
  internally across a failure and is replaced after recovery.
- All counters are `uint32_t` and wrap modulo 2^32 without affecting
  scheduling.

## Deviations

1. **Attitude file untouched.** The task's MUST NOT list forbids changes to
   `main/attitude/*`. `attitudeUpdate` still reads S1 directly, so `fc_main`
   calls `sensorBusProcess500Hz` first and invokes `attitudeUpdate` only when
   `sensorBusGetImu` reports a timestamp not seen before. The bus remains the
   MSP/snapshot source, and the attitude callback is skipped while no new IMU
   sample is available. A later M4 change can replace the driver call with
   `sensorBusGetImu`; no bus API change is needed.
2. **Duplicate IMU read.** Because of deviation 1, each 500 Hz cycle performs
   one bus read and one attitude read. The bus read is the one published to
   MSP; the attitude read remains inside M4.
3. **`sensorBusInit` return value.** §7 only fixes the all-absent case
   (`false`). The implementation returns `true` for any surviving device so a
   missing IMU does not hide a working barometer or magnetometer; attitude
   health is still reported through `imuPresent` and M4 validity.
4. **10 Hz entry point.** §3 requires `sensorBusProcess10Hz`; §4 assigns the
   barometer state machine to the 500 Hz path. Both entry points advance the
   same state machine, while conversion starts remain gated by the 100 ms
   deadline, so calling either path cannot exceed 10 Hz starts.
5. **Deadline measurement.** The host test uses a deterministic fake clock;
   wall-clock worst-case cycle timing and the 10-minute HIL sample count were
   not measured in this session.
6. **Test-only reset.** `sensorBusTestReset` is compiled only with `TEST_MODE`
   so each Unity case starts from clean bus state without adding a production
   reset API.

## Build and test evidence

Host:

```
$ cmake -S test -B test/build && cmake --build test/build -j
[100%] Built target test_sensor_bus

$ ctest --test-dir test/build --output-on-failure
100% tests passed, 0 tests failed out of 17
Total Test time (real) =   1.96 sec
```

`test_sensor_bus`: 11 tests, 0 failures.

Covered: probe order (0x68 before 0x77 before 0x0D), all devices absent,
missing device degrades without blocking the others, barometer conversion
started once per 100 ms while the state machine is serviced every call, IMU
sample/timestamp freshness, NULL getters, absent getters leaving the buffer
untouched, mid-run IMU failure -> `imuPresent = false` + `imuErrors++`, no
retry before 1 s, one retry after 1 s followed by recovery, barometer and
magnetometer error counters, no second init, and counter wrap at `UINT32_MAX`.

FC build:

```
$ . $IDF_PATH/export.sh
$ idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_gy87 build
Project build complete.
sensor_converter.bin binary size 0x39c00 bytes
exit 0
```

Next: S4 component complete; HIL timing and 10-minute sample count remain open.
Open questions: none beyond the deviations above.

## Follow-up resolution: attitude consumes the bus

Deviations 1 and 2 above are resolved.

- `main/attitude/attitude.c` no longer includes `sensors/mpu6050.h` and no
  longer calls `mpu6050Read` or any `halI2c*` function. It includes only
  `sensors/sensor_bus.h` for the getter and sample types.
- `attitudeUpdate` calls `sensorBusGetImu`. An unchanged sample timestamp
  publishes the current snapshot for validity but does not integrate, does not
  read I2C and does not increment the deadline counter. A new sample drives
  the Mahony step exactly as before. A missing sample publishes `valid =
  false` through the existing age/presence rule.
- `attitudeInit` derives IMU presence from `sensorBusHealth()` instead of
  probing I2C; `fc_main` now initialises the bus before the attitude service
  and calls `sensorBusProcess500Hz()` plus `attitudeUpdate()` on every 500 Hz
  cycle. The extra freshness gate around `attitudeUpdate` is removed; MSP
  `imuPoll` still uses the bus getter for its own snapshot.
- `test/spec/test_attitude.c` now injects IMU bursts through
  `sensorBusProcess500Hz` and the mock I2C HAL. `test_attitude` links
  `sensor_bus.c` and the S1/S2/S3 drivers and defines `TEST_MODE`. A new case
  asserts that an unchanged sample does not touch I2C and does not bump
  `attitudeMissedDeadlines`.

Verification:

```
$ ctest --test-dir test/build --output-on-failure
100% tests passed, 0 tests failed out of 17
Total Test time (real) =   1.83 sec

$ idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_gy87 build
Project build complete.
sensor_converter.bin binary size 0x39c40 bytes
exit 0
```

`test_attitude`: 7 tests, 0 failures. No FC build warnings.

## Hardware regression: MSP_ATTITUDE = 0,0,0

Observed on `/dev/ttyACM0`, `build_fc`, `sdkconfig.fc_gy87`:

```
MSP_STATUS  -> 24 4d 3e 0b 65 d0 07 00 00 00 00 00 00 00 00 00 b9
               cycle 2000 us, sensor mask 0x0000
MSP_RAW_IMU -> nine zero int16
MSP_ATTITUDE-> 24 4d 3e 06 6c 00 00 00 00 00 00 6a
               roll 0.0, pitch 0.0, yaw 0.0
```

Temporary diagnostics (since removed) printed once per second:

```
DIAG ms=1000 imu=0 baro=0 mag=0 samples=0 ierr=0 got=0 ... sv=0
DIAG ms=2000 imu=0 baro=0 mag=0 samples=0 ierr=1 got=0 ... sv=0
DIAG ms=3000 imu=0 baro=0 mag=0 samples=0 ierr=2 got=0 ... sv=0
```

`ierr` increments exactly once per second: `sensorBusInit` returned false and the
documented one-per-second retry also failed. Additional diagnostics run on the
same firmware:

- `halI2cInit` returned 1 (`i2cReady = true`); `sensorBusInit` returned 0.
- Full 0x08..0x77 probe with the ESP-IDF I2C master: `found = 0`;
  `halI2cRead(0x68, 0x75, ...)` returned false.
- SDA GPIO20 and SCL GPIO19 idle high (1/1) before and after bus init, so the
  lines are not held low and the bus is not stuck.
- A bit-banged 0x08..0x77 scan (GPIO20/19, open drain, 5 us half-period) also
  found 0 devices.
- Fallback pins GPIO14/18: `found = 0`. Swapped assignment SDA19/SCL20:
  `found = 0`.
- Moving `halI2cInit`/`sensorBusInit` before `uartInit`, PWM and control init
  did not change the result: `early count=0`, `late count=0`.

Root cause: no I2C device is electrically present on the documented bus or on
the fallback pins. The GY-87 is either unpowered, disconnected, or its supply/IO
rail is off. This is upstream of S4/M4/H3: the bus correctly marks the IMU
absent, `attitudeUpdate` correctly publishes `valid = false`, and MSP correctly
returns the cached 0/0/0. The 20 ms freshness rule was not loosened and no
sensor driver or scheduler code was changed.

Action required: restore the GY-87 supply and SDA/SCL wiring at GPIO20/19,
then re-run this test. A hardware power cycle (not just an MCU reset) is
recommended if the module is powered but silent.

Regression state after removing diagnostics:

```
$ ctest --test-dir test/build --output-on-failure
100% tests passed, 0 tests failed out of 35
Total Test time (real) =   2.17 sec

$ idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_gy87 build
Project build complete.
exit 0
```

All temporary `printf`/GPIO scan code was removed; `main/fc_main.c`,
`main/target_config.h` and the S4/M4/H3 modules are back to the production
state. The clean image was flashed and still reports MSP_ATTITUDE 0/0/0 because
the bus has no device to read.
