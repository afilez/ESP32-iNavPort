# storage / firmware object-linkage audit

> **Historical record (2026-11-17).** The geozone modules quoted below have
> since been removed from the tree. The record is retained as the linkage
> audit that found the weak-reference defect; it does not describe the current
> module set.

Board: ESP32-C6FH4 on `/dev/ttyACM0` (read only: `esptool.py flash_id`)
Date: 2026-11-17

## Defect

`main/CMakeLists.txt` lists `control/rate_dynamics.c`, `nav/geozone.c`,
`nav/geozone_math.c` and `nav/geozone_config.c`, but every reference site used a
weak extern (`extern ... __attribute__((weak))`) so that link-guard host
fixtures can omit those objects. A weak **reference** does not pull an archive
member, so the modules were compiled but absent from the image: the firmware
linked, booted, and silently ran without rate dynamics, geozone and the geozone
store. The host tests passed because those targets list the `.c` files directly.

Detection: list every `libmain.a` member and grep the linker map for it.

```text
$ MAP=build_fc/sensor_converter.map
$ for o in $(ar t build_fc/esp-idf/main/libmain.a); do
      grep -q "$o" $MAP || echo "NOT LINKED: $o"; done
NOT LINKED: rate_dynamics.c.obj
NOT LINKED: pin_plan.c.obj
NOT LINKED: gps_msp.c.obj
NOT LINKED: gps_fake.c.obj
NOT LINKED: gps_fix_estimator.c.obj
NOT LINKED: geozone_math.c.obj
NOT LINKED: geozone.c.obj
NOT LINKED: geozone_config.c.obj
NOT LINKED: fix16.c.obj
NOT LINKED: ibus_protocol.c.obj
```

Before the fix the ELF resolved the container block encoders to the weak copies
inside `storage.c`:

```text
$ nm build_fc/sensor_converter.elf | grep geoZoneConfigStorageBlob
4201af3a W geoZoneConfigStorageBlob
```

`geozoneUpdate`, `geozoneIsBlockingArming`, `geozoneSetVertex` and
`rateDynamicsApply` were not in the ELF at all, so the G7 scheduler slot
(`feature(FEATURE_GEOZONE) && geozoneUpdate != NULL`) would never run and the
G2 CLI/MSP geozone commands would always answer "not linked".

## Fix

`main/CMakeLists.txt` anchors the three archive members for the firmware image
only (targets keep their own source lists):

```cmake
target_link_options(${COMPONENT_LIB} INTERFACE
    "-Wl,-u,rateDynamicsApply"
    "-Wl,-u,geozoneUpdate"
    "-Wl,-u,geozoneSetVertex"
)
```

`geozone.c` has a strong reference to `geoDist3`, so the anchor also pulls
`geozone_math.c`. `geozoneSetVertex` pulls `geozone_config.c`.

## After

```text
NOT LINKED: pin_plan.c.obj
NOT LINKED: gps_msp.c.obj
NOT LINKED: gps_fake.c.obj
NOT LINKED: gps_fix_estimator.c.obj
NOT LINKED: fix16.c.obj
NOT LINKED: ibus_protocol.c.obj

$ nm build_fc/sensor_converter.elf | grep -E " T (geozoneUpdate|geozoneIsBlockingArming|geozoneSetVertex|rateDynamicsApply)$"
42029db8 T geozoneUpdate
4202a622 T geozoneIsBlockingArming
4202a9a2 T geozoneSetVertex
4201340a T rateDynamicsApply

$ nm build_fc/sensor_converter.elf | grep -E "geoZoneConfigStorageBlob|geoZonesStorageBlob|geozoneGetUsedVerticesCount|safehomeStorageBlob"
4202aa56 T geoZoneConfigStorageBlob
4202a78b T geoZonesStorageBlob
4202a78a T geozoneGetUsedVerticesCount
4202abfe T safehomeStorageBlob
```

The same anchors apply to the S3 link: `nm build_s3/sensor_converter.elf`
reports `T geozoneSetVertex`, `T geozoneUpdate`, `T rateDynamicsApply`.

Both images still build and fit:

```text
$ idf.py -B build_fc ... build      -> Project build complete, 84% of app free
$ idf.py -B build_s3 ... build      -> Project build complete, 84% of app free
$ (cd test/build && ctest)          -> 100% tests passed, 0 failed out of 103
```

## Remaining orphan objects (not fixed here)

These are outside this plan's scope; each is referenced only through weak
externs, so the matching feature is currently absent from the image:

| Object | Weak reference site | Owner plan |
|---|---|---|
| `config/pin_plan.c` | `uart/uart_manager.c:15-16`, `pwm/pwm_output.c` | runtime serial rebinding |
| `nav/gps_fix_estimator.c` | `nav/gnss_solution.c:25` | `gnss-8.0-alignment` |
| `nav/gps_msp.c` | `protocol/msp/msp_sensor.c:22` | GNSS MSP sensor input |
| `nav/gps_fake.c` | none found in the firmware path | HIL only |
| `protocol/ibus/ibus_protocol.c` | none (`ibus_slave.c` does not call it) | legacy/host tool |
| `third_party/libfixmath/fix16.c` | none (q16 math lives in `main/math/fixed.c`) | test-only |

They are recorded here so a later plan does not repeat the "compiled but not
linked" acceptance mistake. `pin_plan` and `gps_fix_estimator` are the two that
look like real runtime features rather than test scaffolding.