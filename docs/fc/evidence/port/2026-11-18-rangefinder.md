# 2026-11-18 — iNav rangefinder subsystem port

Scope: port `third_party/inav-8.0.0/src/main` `sensors/rangefinder`,
`drivers/rangefinder`, `io/rangefinder_msp`, `io/rangefinder_fake` and the
rangefinder half of `sensors/diagnostics` without adding a project-specific
API. Names, enum order, sentinel values, timings and filtering are unchanged.

## Files

| Project file | iNav source | Content |
|---|---|---|
| `main/sensors/rangefinder_dev.h` | `drivers/rangefinder/rangefinder.h` | sentinels -1/-2/-3, `rangefinderDev_t` (delay, range, cone, init/update/read). `busDevice_t` and the I2C/ultrasonic drivers are omitted; the comment lists them. |
| `main/sensors/rangefinder_virtual.h/.c` | `drivers/rangefinder/rangefinder_virtual.[ch]` | 250 cm range, 900 ddeg cone, 30 ms driver delay, vtable, detect |
| `main/sensors/rangefinder.h/.c` | `sensors/rangefinder.[ch]` | `rangefinderType_e` (0..11), config, detect switch, init, 70 ms update/process, 5-sample median, tilt cosine, 500 ms health |
| `main/sensors/rangefinder_msp.c` | `io/rangefinder_msp.c` | `distanceMm/10`, <=0 -> `OUT_OF_RANGE`, one sample per read |
| `main/sensors/rangefinder_fake.c` | `io/rangefinder_fake.c` | SIL/test driver, `fakeRangefindersSetData` |
| `main/sensors/diagnostics.h/.c` | `sensors/diagnostics.[ch]:11-15,130-147` | `hardwareSensorStatus_e`, `getHwRangefinderStatus` |

## Wiring

- `rangefinderConfig` lives in `main/config/pg.c` and resets from
  `rangefinder_hardware` (pre-existing row) and the new
  `rangefinder_median_filter`; the latter was appended at the then-current
  table tail (later rx threshold rows follow it, keeping the prefix stable).
- PG group 1006 (`rangefinder`) is registered; `param_inav_index` row 1116.
- `fc_main.c`: `rangefinderInit()` in bring-up; the 100 Hz control slot runs
  `rangefinderUpdate()` + `rangefinderProcess(cosTiltAngle)` every
  `FC_RANGEFINDER_TASK_PERIOD_MS` = 70 ms, with the cosine computed as
  `1 - 2*qx^2 - 2*qy^2` in q16 (iNav `flight/imu.c:886-889`).
- `main/nav/fw_autoland.c`: `getLandAltitude()` is the iNav
  `navigation.c:5313-5327` port (healthy rangefinder wins, else the absolute
  altitude; this tree has no EST_USABLE AGL branch). GLIDE -> FLARE is gated on
  `getHwRangefinderStatus() == HW_SENSOR_OK`, i.e. `navigation.c:2526-2529`.
- MSP: `MSP2_SENSOR_RANGEFINDER` (0x1F01) decoded at the `mspFcHandle` entry and
  in the runtime MSP sensor dispatch; payload `{u8 quality; i32 distanceMm}`.
- `packSensorStatus` bit 4 now follows a detected rangefinder
  (iNav `sensors(SENSOR_RANGEFINDER)`).

## HIL

iNav's HITL frame (`fc_msp.c:4152-4206`) has no rangefinder field, so HIL
provides one only when the simulator also sends `MSP2_SENSOR_RANGEFINDER` with
`rangefinder_hardware = MSP`. This matches iNav; no simulator-frame extension
was added.

## Verification

- Host: `100% tests passed, 0 tests failed out of 104`
  (`test_rangefinder`: NONE, MSP frame, non-positive distance, 500 ms timeout,
  median on/off, q16 tilt correction, FLARE opens/closes in autoland,
  `mspFcHandle` decode).
- Firmware: C6 `0xa4390` (672656 B, chip id 13); S3 `0x9bd00` (638208 B,
  chip id 9). Both targets build.