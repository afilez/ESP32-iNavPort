# C2 / parameter storage

Input revision: `docs/fc/components/c2-storage.md` (draft), `main/config/param.h`,
`main/config/param_defaults.h`
Produced:
- `main/config/storage.h`, `main/config/storage.c`
- `hw/hal_storage.h`, `esp32c6/hal_storage.c`
- `test/spec/mocks/fake_storage.h`, `test/spec/mocks/fake_storage.c`
- `test/spec/test_storage.c`
- `test/CMakeLists.txt` (`test_storage`), `main/CMakeLists.txt`
  (`config/storage.c`, `nvs_flash` in REQUIRES)

## Build and test evidence

Host:

```
$ cmake -S test -B test/build && cmake --build test/build -j
[100%] Built target test_storage

$ cd test/build && ctest --output-on-failure
100% tests passed, 0 tests failed out of 13
Total Test time (real) =   1.70 sec
```

`test_storage` covers: empty store keeps defaults; save/load round-trip for
every current parameter; CRC corruption rejected; truncated blob rejected;
oversized blob rejected; backend write failure reported; version mismatch
rejected; magic mismatch rejected; read failure counted; erase then load keeps
defaults silently; 1 s debounce produces one write; `storageCrc` tracks values.

IDF:

```
$ . tools/reference/esp-idf/export.sh && idf.py build
...
sensor_converter.bin binary size 0x37500 bytes. Smallest app partition is 0x100000 bytes. 0xc8b00 bytes (78%) free.

Project build complete.
```

Exit status 0. The two existing warnings (`calculate_crc` unused in
`msp_to_crsf.c`, unused `magic`/`direction` in `msp_protocol.c`) are unchanged
and unrelated.

## Interface

`main/config/storage.h` implements the §3 signatures:

```
storageInit, storageLoad, storageSave, storageErase, storageCrc
```

Contract extension: `uint32_t storageErrorCount(void)` exposes the failure
counter required by the generation task. It counts rejected loads (read error,
magic, length, version, CRC) and failed backend writes/erases; `storageInit`
resets it. §4 asks the version mismatch path to "log"; the project rule forbids
printf in drivers and directs diagnostics to counters, so the counter is the
log substitute.

Backend boundary: `hw/hal_storage.h` is platform-neutral
(`halStorageInit/Read/Write/Erase`). `main/config/storage.c` has no `nvs_*` or
`esp_*` include. `esp32c6/hal_storage.c` is the NVS backend; namespace `fc`
and key `params` are build-time constants. `halStorageRead` returns a byte
count, 0 for an absent blob and -1 for any backend error or a stored blob
larger than the caller's buffer.

## Blob and validation

Header 12 bytes: magic `FCGY`, `uint16` version, `uint16` payload length,
`uint32` CRC32 (IEEE, reflected, init/xorout `0xFFFFFFFF`) of the payload.
Payload is one fixed four-byte little-endian signed value per parameter, in
`paramAt()` order; length is `4 * paramCount()` and the whole buffer is capped
at 4096 bytes. The fixed width fits C1's int32 storage slot for every type and
keeps the format independent of the live type enum.

Load validates, in order: read result, header length, magic, declared payload
length (bounded by 4084 and exactly matching the stored length), expected
payload length, version (`paramVersion()`), CRC, then applies every value
through `paramSet()`. No value is written directly; C1 clamping is always in
effect. On any rejection the table is restored through `paramDefaults()`.

Absent blob: defaults are applied silently, no error counted, return `true`.
Erase removes the blob without touching RAM; a later load applies defaults.

Save builds the current table, writes one blob, keeps RAM on backend failure
and returns `false`. Successful saves within 1000 ms of the previous successful
save are skipped and return `true`; the next save at or after the window writes
again.

NVS backend calls `nvs_flash_init()` and recovers from
`ESP_ERR_NVS_NO_FREE_PAGES` / `ESP_ERR_NVS_NEW_VERSION_FOUND` by erase and
re-init. Erasing an absent key succeeds.

## Deviations

- `storageErrorCount()` is added to §3 (required by the task); the five
  documented functions keep their signatures.
- §4 "logs" is implemented as the error counter (no printf in drivers).
- §3.1 leaves the payload cap TBD; this implementation uses the full 4096-byte
  blob buffer, i.e. 4084 payload bytes, and rejects both a declared length over
  the cap and a stored blob that does not fit the read buffer.
- Version field is `paramVersion()` (currently 1), so a table-layout version
  bump invalidates old blobs as §4 requires.
- No HIL power-cycle capture was possible in this session; §8 records it as
  pending bench work.

## Follow-ups

- HIL: save, power cycle, read back a non-default value.
- Wire `storageLoad()` / `storageSave()` into the CLI and clean-disarm path
  (C2 does not implement CLI commands).
