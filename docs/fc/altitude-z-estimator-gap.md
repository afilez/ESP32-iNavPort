# Altitude Z-axis gap — analysis (2026-11-09)

Status: analysis recorded; no implementation yet.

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

`MSP_ALTITUDE` field 3 is `baroGetLatestAltitude()` (`fc_msp.c:638`), i.e. the
ground-relative barometric altitude, not an absolute pressure altitude.

## What this project does

Three independent altitude values exist:

| Value | Owner | Source | Consumers |
|---|---|---|---|
| `position.altMm` | `main/nav/position.c:238` | GNSS fix minus origin altitude only | MSP_ALTITUDE field 0; NAV waypoint/RTH/loiter targets |
| `altHold.filteredAltCm` | `main/nav/alt_hold.c:182-187` | linear pressure conversion minus the first baro sample | fixed-wing climb command; OSD/IBUS use a separate absolute conversion |
| absolute baro altitude | `main/sensors/baro_altitude.h:25-43` | ISA absolute from pressure | MSP_ALTITUDE field 2, OSD, IBUS |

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

## Explicit non-actions

- Do not flip the `fwAltitudeUpdate()` output sign.
- Do not flip the pitch setpoint again.
- Do not replace the fused estimator with a direct "use baro for everything"
  shortcut; that would be another invented height source.
