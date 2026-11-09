# Altitude Z-axis gap — analysis (2026-11-09)

Status: implemented 2026-11-09 (host tests + C6 build); see the
implementation record at the end.

## Symptom

HIL test: the aircraft climbs, the HIL barometer pressure falls, but the
altitude read from the system does not follow.  In closed loop the aircraft can
be below the intended altitude and still command a descent; descending then
makes the measured altitude rise, so the loop becomes positive feedback.

This is not a pitch-sign symptom.  A wrong pitch sign would break the inner
attitude loop and manual/STAB flight immediately.  The inner loop is not the
suspect here.

## What iNav 8.0 does

1. The barometer is ground-calibrated.  `sensors/barometer.c:312-333` computes
   `baro.BaroAlt = pressureToAltitude(pressure) - baroGroundAltitude`, so
   `baroGetLatestAltitude()` is relative to ground, not absolute ISA altitude.
2. The Z axis is fused.  `navigation/navigation_pos_estimator.c:286-307` stores
   `posEstimator.baro.alt`, tracks `baroAltRate`, and
   `estimationCalculateCorrection_Z()` (`:585-640`) corrects
   `posEstimator.est.pos.z` and `est.vel.z` from the baro/GPS residuals.
3. The fused value is published once.
   `navigation_pos_estimator.c:835-838` calls
   `updateActualAltitudeAndClimbRate(true, est.pos.z, est.vel.z, ...)`, which
   writes `posControl.actualState.abs.pos.z` (`navigation.c:2665-2668`).
4. Every consumer uses the fused Z:
   - `getEstimatedActualPosition(Z)` / `getEstimatedActualVelocity(Z)`
     (`navigation.c:4808-4815`);
   - `MSP_ALTITUDE` first field (`fc_msp.c:634`);
   - NAV targets and the fixed-wing altitude controller.

The MSP_ALTITUDE barometer-altitude word is `baroGetLatestAltitude()`
(`fc_msp.c:638`), i.e. the ground-relative barometric altitude, not an absolute
pressure altitude.

## What this project did before this port

This is the pre-implementation analysis, kept for the record.  The current
ownership is in the implementation record below.

Three independent altitude values existed:

| Value | Owner | Source | Consumers |
|---|---|---|---|
| `position.altMm` | `main/nav/position.c:238` | GNSS fix minus origin altitude only | MSP_ALTITUDE estimated-position word; NAV waypoint/RTH/loiter targets |
| `altHold.filteredAltCm` | `main/nav/alt_hold.c:182-187` | linear pressure conversion minus the first baro sample | fixed-wing climb command; OSD/IBUS use a separate absolute conversion |
| absolute baro altitude | `main/sensors/baro_altitude.h` (removed by this port) | ISA absolute from pressure | MSP_ALTITUDE barometer-altitude word, OSD, IBUS |

There is no Z-axis estimator.  `position.altMm` is not corrected by the
barometer and `altHold.filteredAltCm` is not published to navigation or
telemetry.  In HIL, the GPS altitude can stay fixed while the injected baro
pressure changes, so the "system altitude" (the GPS-only `position.altMm`) does
not move even though the pressure does.

The project also exports the absolute ISA barometric altitude where iNav uses
the ground-relative value.  At the bench this can be a large non-zero number;
iNav's `baroGetLatestAltitude()` is zeroed at ground calibration.

## Relationship to the earlier MSP_ALTITUDE change

`writeAltitude()` previously negated `position.altMm` and forwarded NED
`vDown` unchanged.  iNav's estimator Z and velocity are positive up, so that
was a real telemetry conformance defect (already recorded in
`docs/fc/alignment/msp-a2-result.md:48`).  Fixing it does not create a fused
altitude and does not fix the altitude loop.  It must not be presented as the
altitude-hold fix.

## Correct port order

1. Port the barometer ground calibration: capture ground pressure/altitude
   before flight and expose a ground-relative barometric altitude.
2. Port the Z part of `navigation_pos_estimator`:
   `est.pos.z`, `est.vel.z`, `baro.alt`, `baroAltRate`, GPS Z, the
   `w_z_baro_p/v` and `w_z_gps_p/v` corrections, EPV and validity flags.
3. Publish one altitude estimate (`altitudeCm`, `climbCms`, valid) and make
   NAV targets, `alt_hold`, MSP_ALTITUDE, OSD and IBUS consume it.
4. Only then re-test altitude hold and the HIL descent/climb direction.

## Evidence still required

- HIL or bench capture of `baro.pressurePa`, ground-relative baro altitude,
  fused `est.pos.z`, `position.altMm`, `altHold.filteredAltCm`, `climbCmd`
  and `pitchDeg` in one run.
- Confirmation that HIL GPS altitude updates independently of the barometer.
- Flight/HIL acceptance for the fused estimator before closing the item.

## Implementation record (2026-11-09)

The Z subset is implemented in `main/nav/alt_estimator.c/.h`.

- The barometer service `main/sensors/barometer.c/.h` is the iNav
  `sensors/barometer.c` layer: `baroUpdate()` receives each raw sample from
  `sensorBus`, `baroStartCalibration()` opens the 2000 ms ground window,
  `baroCalculateAltitude()` applies the iNav ISA relation
  `(1 - (p/101325)^0.190295) * 4433000` minus `baroGroundAltitude`, and
  `baroGetLatestAltitude()` returns the ground-relative centimetres.
- `altEstimatorUpdate()` runs once per 10 Hz housekeeping step from
  `navUpdate()` after `positionUpdate()`.  It consumes the raw GNSS fields now
  kept in `position_t.gpsAltMm` / `gpsVDown` and `baroGetLatestAltitude()`
  (exactly the iNav `updatePositionEstimator_BaroTopic()` input), and it
  publishes the fused value back through `positionSetAltitude()`, so
  `position.altMm` is no longer an independent GPS-only height.
- Published state: `altEstimate_t { altitudeCm, climbCms, epvCm, valid }`,
  positive up.  `altEstimatorGet()` is the single source for NAV targets, the
  fixed-wing altitude loop, `MSP_ALTITUDE`, OSD and IBUS.  Because the
  estimator writes `position.altMm`, the existing NAV/RTH/WP/autoland
  consumers read the same frame without a second height model.
- Prediction before correction: `altEstimatorUpdate()` integrates
  `est.pos.z += est.vel.z * dt` (the iNav `estimationPredict` Z term) after the
  10 Hz `dt` is established and before the baro/GPS corrections.  Only the
  velocity is integrated; the IMU vertical acceleration term is unavailable
  (deviation 1 below).  `test_velocity_prediction_moves_position` fails if the
  integration is removed.
- The estimator keeps only the estimator-level reference.  iNav
  `initialBaroAltitudeOffset` with `reset_altitude_type = NAV_RESET_ON_FIRST_ARM`
  is reproduced by `s_initialBaroAltitudeOffsetCm`: re-zeroed while disarmed
  and never armed, frozen at the first armed sample, so the fused Z stays at
  ground zero before arming and then follows the service altitude.  The
  service ground pressure/altitude is the only sensor-level calibration; the
  estimator holds no pressure conversion and no duplicate ground reference.
  A pressure decrease produces a positive increase in
  `baroGetLatestAltitude()` and in the fused Z.
- `MSP_ALTITUDE` writes `altitudeCm`, `climbCms`, then the direct
  `baroGetLatestAltitude()` return (iNav `fc_msp.c:638`), not a wrapper and not
  an absolute ISA value.  The estimated-position word keeps the positive-up
  correction from commit `8534934`; it is not negated and not reverted.
- Failure paths: baro older than 200 ms and GNSS older than 1500 ms are not
  used; with neither source the estimate is `valid = false` and climb is 0.
  The published EPV is the validity gate, mirroring iNav's
  `est.epv < max_eph_epv`.

### Records and deviations

`REFERENCE_BEHAVIOR`: `navigation/navigation_pos_estimator.c:286-307`,
`:585-640`, `:835-838`; `sensors/barometer.c:312-333`;
`navigation/navigation.c:2665-2668`, `:4808-4815`;
`fc/fc_msp.c:633-639`; defaults in `settings.yaml:2585-2648`.

Recorded deviations from the reference (all deliberate, smallest faithful Z
subset):

1. **No IMU vertical acceleration.**  `IMPLEMENTATION`: this tree does not
   expose an earth-frame acceleration (`accelNEU`) and `main/attitude` only
   publishes attitude.  The prediction therefore integrates velocity only; the
   iNav `imu.accelNEU.z * dt^2 / 2` and `vel.z += accelNEU.z * dt` terms are
   absent.
2. **No accelerometer bias / acc-weight correction.**  Same missing input;
   `w_acc_bias` and `navGetAccelerometerWeight()` are not modelled.
3. **No surface/rangefinder air-cushion term.**  `TARGET_FACT`: the target has
   no rangefinder, so the `EST_SURFACE_VALID` / `isAirCushionEffectDetected`
   branch cannot run.
4. **GNSS EPV is the iNav default 500 cm.**  `IMPLEMENTATION`: `gnssFix_t`
   carries HDOP but no EPE, matching iNav's `validEPE == false` path
   (`INAV_GPS_DEFAULT_EPV`).  Baro EPV is the default 100 cm.
5. **Barometer layer split, matching iNav.**  The sensor-level ground
   calibration (`baroGroundPressure` / `baroGroundAltitude`, ISA conversion)
   lives in `main/sensors/barometer.c`; the estimator owns only
   `initialBaroAltitudeOffset` and the baro altitude rate, as
   `navigation_pos_estimator.c:286-307` does.  `main/nav` no longer converts
   pressure.
6. **Calibration window without deviation rejection.**  `baroStartCalibration()`
   averages the sample pressure over the iNav 2000 ms
   `CALIBRATING_BARO_TIME_MS` window.  This tree has no `zeroCalibration`
   helper, so the standard-deviation rejection is absent; failed conversions
   are already discarded by the part drivers.
7. **EPV growth only without a correction source.**  iNav grows the EPE by
   `(1 + dt)` on every estimator step.  At the 10 Hz task rate that discrete
   growth outruns the `updateEPE` correction and makes validity flicker; the
   growth is applied only while neither baro nor GNSS is available, which
   preserves the intent (uncertainty grows without a fix).

`Verification required` remains flight/HIL acceptance: one run logging
`baro.pressurePa`, ground-relative baro altitude, fused `altitudeCm`,
`position.altMm`, `altHold.climbCmd` and `pitchDeg` is still needed before
closing the item at the airframe level.  Host coverage is
`test_alt_estimator`, `test_alt_hold`, `test_msp_fc`, `test_nav` and
`test_ibus_telemetry`.

## SIL finding (2026-11-10)

`test/build/sil_runner closed_loop_nav` and `nav_4wp_2km` report
`RESULT ... UNEXPECTED`, `failure=16 reason=mission did not reach every
waypoint`.  This is **pre-existing and unrelated to the Z estimator**:

- `TEST_EVIDENCE`, current `559d505`: `gnssGetFix()` never receives a fix;
  `uartReadGNSS()` returns 0 because `main/nav/gnss_uart.c` `s_ready` is false.
- `TEST_EVIDENCE`, gdb on `sil_runner closed_loop_nav`: breakpoint
  `gnssUartInit`, `uartReady=true`, return value `false`,
  `serialFindFirstByFunction(PORT_FUNCTION_GNSS)` is `NULL`, `s_ready=false`.
- Root cause: in `main/fc_main.c` the `#if defined(SIL_HOST)` branch calls
  `portConfigDefaults()` but skips the `#if !defined(SIL_HOST)` block that runs
  `serialInit()`, `rxApplyConfig()` and the serial port open.  The runtime usage
  table therefore has no `PORT_FUNCTION_GNSS` slot with a live handle, so
  `gnssUartInit()` fails before `gnssInit()`.  The SIL harness injects NMEA
  bytes (`silTakeGnss`), but nothing ever reads them on this path.
- Control: a clean worktree at parent `ba07cad` produces the identical
  `failure=16 reason=mission did not reach every waypoint` for
  `closed_loop_nav` and `nav_4wp_2km`; `baro_step` is `EXPECTED` in both.  The
  only worktree difference is the untracked `test/vendor/unity` submodule
  content, which is not part of the firmware build.

This is left as a separate SIL-harness finding; no assertion or scenario was
weakened, and the altitude estimator is not a cause.  `baro_step` passes and
its report was regenerated by this run.

## Explicit non-actions

- Do not flip the `fwAltitudeUpdate()` output sign.
- Do not flip the pitch setpoint again.
- Do not replace the fused estimator with a direct "use baro for everything"
  shortcut; that would be another invented height source.
