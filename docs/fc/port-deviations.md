# Port deviation register

This register is the plan gate for `docs/fc/inav-port-scheme.md` §1: every
hardware-forced substitution of an INAV source must carry its reason and the
test that demonstrates equivalence, and the gate refuses to close while a
recorded deviation has no test. A row with `none` is an alignment, not a
deviation, and must not invent a reason. Status is `pending` until the item is
ported and its tests pass, then `implemented`.

| Item | Deviation | Hardware reason | Equivalence test | Settings groups | Status |
|---|---|---|---|---|---|
| P1 | none | - | - | - | pending |
| P2 | voltage sample read from the existing `analog` snapshot (and the HIL vbat) instead of `getVBatSample()` under `USE_ADC` | no ADC driver/HAL in this firmware | `test_battery` injected-voltage equivalence, task 2.1 | - | pending |
| P3 | none | - | - | - | pending |
| P4 | none | - | - | - | pending |
| P5 | PIFF rate controller and angle outer loop evaluated in fixed point instead of float | fixed-point control contract (`docs/fc/components/o1-pid.md`) | `test_pid` fixed vector vs the float reference, task 5.2 | fw | pending |
| P6 | deferred to 6.1 | - | task 6.1 equivalence test | - | pending |
| P7 | none | - | - | - | pending |
| P8 | none | - | - | nav_fw | pending |
| P9 | none | - | - | - | pending |
| P10 | none | - | - | nav_fw, nav_fw_land, nav_land | pending |
| P11 | NE velocity projected from `speedCms`/`courseCdeg`; vertical velocity gated by validity; heading from `attitudeSnapshot_t` yaw instead of `HeadVecEFFiltered` | no GNSS `velNED`/fused heading | task 11.1 projection tests | - | pending |
| P12 | none | - | - | nav_fw, nav_fw_launch | pending |

## Removed features

| Feature | Reason | Status |
|---|---|---|
| `KILLSWITCH` | Removed in INAV 8.0 (commit `46ae6ff7`); the project's box, permanent id 38, arming flag and kill branch were deleted in task 0.2. This is a removed safety action, not a kept deviation. | removed |
