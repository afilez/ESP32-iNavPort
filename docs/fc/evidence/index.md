# Evidence index — geozone / control-config remediation

Plan: `.sisyphus/plans/fc-control-config-geozone-remediation.md`
Last updated: 2026-11-17

The layout and rules are in `README.md`. This file lists only the records that
close (or explicitly block) items of this plan.

| Record | Closes | Verdict |
|---|---|---|
| `partition/p01-c6-4mb.md` | Task 0.1 (C6) | partition table and 4 MiB flash verified on the board |
| `partition/p02-s3-4mb.md` | Task 0.1 (S3) | partition table verified by build; S3 not flashed |
| `storage/p01-container-freeze.md` | Task 4 | 12288-byte container, 22 PG blocks, version 31 only, host 103/103, C6 + S3 builds |
| `storage/p02-firmware-linkage.md` | Task V (linkage) | four module objects were missing from the image; anchored with `-Wl,-u`; remaining orphan objects listed |
| `bench/2026-11-17-c6-geozone-bringup.md` | §4 bench (partial) | provisioning, persistence, CLI/MSP geozone readback and the 5 Hz task verified; every position-dependent check recorded BLOCKED on a GNSS fix (GZ-05) |
| `G8/G8-configurator.md` | G8 | page acceptance NOT RUN (no Configurator session); byte-level CLI/MSP readback attached; CFG-006/CFG-010 remain open |
| `G2/` .. `G5/` | G2–G5 | host/SIL records from the implementation round |

## Open items with a named owner

| Item | Owner plan |
|---|---|
| Injected GNSS solutions do not persist, so geozone detection/avoidance, the `0x40` arming flag and the OSD fence messages cannot be exercised on the bench | `gnss-8.0-alignment` |
| Configurator Advanced Tuning / Mission Control page acceptance (CFG-006, CFG-010) | this plan, Task G8 |
| Weak-seam linkage hazard (`pin_plan`, `gps_fix_estimator`, `gps_msp`, `gps_fake`) | follow-up, see `storage/p02-firmware-linkage.md` |