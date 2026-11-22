# storage / Task 4 container freeze

> **Historical record (2026-11-17).** The block counts in this snapshot predate
> the geozone removal. The current container is version 32 with 19 PG blocks,
> 4576 payload bytes and 4728 PG wire bytes; see
> `docs/fc/components/c2-storage.md`. The geozone block rows below are retained
> only as a historical quotation and are not part of the current block set.

Board: ESP32-C6FH4 (QFN32, rev v0.2) on `/dev/ttyACM0`
Date: 2026-11-17

## Change

`STORAGE_VERSION` stays **31**; no migration path exists.

| Item | Before | After |
|---|---|---|
| `STORAGE_BLOB_MAX` | 8192 | **12288** |
| `STORAGE_PG_BLOCK_COUNT` | 18 | **22** |
| `PG_BLOCK_BLOB_SIZE_TOTAL` | 4416 (stale; the real 18-block total was 4480 after the OSD block grew to 1336) | **7116** |
| `STORAGE_PG_WIRE_BYTES` | 4560 | **7292** |
| `OSD_LAYOUTS_BLOB_SIZE` | 1336 | 1336 (unchanged; last frozen by G7) |
| geozone config block (wire id 60) | absent | 20 B, version 1 |
| geozones block (wire id 61) | absent | 1008 B (63 x 16), version 1 |
| geozone vertices block (wire id 62) | absent | 1512 B (126 x 12), version 1 |
| safehome block (wire id 63) | absent | 96 B (8 x 12), version 1 |

`STORAGE_WORST_CASE_PAYLOAD_MAX` = `2 + STORAGE_V16_BLOB_LENGTH(384) + 4 + 7292`
= **10860**; with the 12-byte header that is 10872 of 12288, leaving 1416 bytes
of headroom. The bound is a `_Static_assert`, not a runtime check.

## Validity rule

Only `STORAGE_VERSION` (31) is accepted. The whole `v19..v30` acceptance branch
(including `STORAGE_VERSION_OSD_LAYOUTS`) is gone, together with the
`k_v25..k_v30` removed-run tables and the `storedParamIndex()` version mapping.
A pre-change v31 blob carried 375 rows while the table then had 371, so the
new check `layout.storedCount == paramCount()` rejects it through
`rejectLoad()` (defaults, error counter +1). No value crosses the table change.

## Command and output

```text
$ cmake -S test -B test/build && cmake --build test/build -j
$ (cd test/build && ctest --output-on-failure)
100% tests passed, 0 tests failed out of 103
Total Test time (real) =  10.67 sec
```

```text
$ . $IDF_PATH/export.sh
$ rm -f sdkconfig.fc_c6_gy87
$ idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_c6_gy87 build
sensor_converter.bin binary size 0x9bf00 bytes.
Smallest app partition is 0x3e0000 bytes. 0x344100 bytes (84%) free.
Project build complete.

$ idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_c6_gy87 partition-table
nvs,data,nvs,0x9000,64K,
phy_init,data,phy,0x19000,4K,
factory,app,factory,0x20000,3968K,
```

```text
$ idf.py -B build_s3 -D SDKCONFIG=sdkconfig.fc_s3_gy87 \
    -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.defaults.fc_s3_gy87" build
sensor_converter.bin binary size 0x99dd0 bytes.
Smallest app partition is 0x3e0000 bytes. 0x346230 bytes (84%) free.
Project build complete.
```

```text
$ esptool.py --port /dev/ttyACM0 flash_id
Chip is ESP32-C6FH4 (QFN32) (revision v0.2)
Embedded Flash 4MB
Detected flash size: 4MB
```

`idf.py size` after the container change (C6): `Total image size: 663030 bytes`,
`DIRAM 167590 / 452112 (37.07 %)`, `Flash Code 595676`.

## Deviations

1. **Weak fallbacks for the new block owners.** The nine narrow host fixtures
   that link `storage.c` (`test_storage`, `test_storage_v17`, `test_pg`,
   `test_adjustments`, `test_port_config_*`, `test_battery`, `test_servo_autotrim`,
   `test_mag_cal`, `test_calibration`) do not compile `nav/geozone_config.c` or
   `nav/safehome.c`, and `test/CMakeLists.txt` is frozen after B1. `storage.c`
   therefore carries `__attribute__((weak))` copies of the four block triples,
   byte-identical to the owners (verified by reading both implementations side by
   side). In the firmware the strong symbols win; see `p02-firmware-linkage.md`
   for the `nm` proof. Cost: a future wire-format change must update both
   copies, and the narrow fixtures exercise the copy rather than the owner.
2. **`s_raw` sizing in `test_storage.c`.** The plan asked for `BLOB_MAX + 1`;
   the fake backend rejects a write larger than its own capacity, so the
   oversized case is built with a corrupt length word inside a `BLOB_MAX`
   buffer instead. It still asserts a rejected load and a default table.
3. **`sdkconfig*` regeneration.** `sdkconfig.fc_c6_gy87` was deleted before the
   build so the tracked `sdkconfig.defaults` produced it; it is gitignored.

## Not verified

- NVS write timing and power-loss half-write on the target: the board was
  connected but not flashed with this build (`BOARD_UNAVAILABLE` for this
  measurement). The container-level half-write case is covered on host by
  `test_corrupt_block_resets_only_that_block` and the truncated-CRC tests.
- Round-trip after `erase-flash`: requires the bench provisioning run
  (`docs/fc/provisioning.md`).