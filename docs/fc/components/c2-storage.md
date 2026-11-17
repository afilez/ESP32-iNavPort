# C2 — Storage

Status: implemented; HIL verified
Layer: L2
Milestone: V2
Depends on: C1

## 1. Purpose

Persist the parameter table across power cycles with validation and a clear
failure path.

## 2. Responsibilities

- Serialize the table into a versioned, CRC-protected blob.
- Save to NVS on C6 and to a file on the host.
- Load, validate and apply.
- Debounce repeated saves, with an explicit forced save for the MSP command.
- Erase.

## 3. Interface

`main/config/storage.h`:

```c
bool storageInit(void);
bool storageLoad(void);
bool storageSave(void);
bool storageSaveForce(void);
bool storageErase(void);
uint32_t storageCrc(void);
size_t logicConditionsStorageBlob(uint8_t *out, size_t capacity);
bool logicConditionsStorageLoad(const uint8_t *in, size_t length);
```

`logicConditionsStorageBlob()` writes `LOGIC_CONDITION_BLOB_SIZE` (64 × 14)
bytes from PG 1016 and returns that count, or 0 when the buffer is too small or
a record cannot be read. `logicConditionsStorageLoad()` accepts exactly that
length and resets the PG to defaults on any mismatch.

`storageSaveForce()` writes unconditionally; `storageSave()` keeps the 1 s
debounce.

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| Blob `version` | `uint16` | 0 | 65535 | 1 | 12 is current; 11 (188 parameter values plus the logic block), 10 (177 values plus logic) and 9 (parameters only) still load; any other version loads defaults and logs; no truncation |
| Blob `payload length` | `uint16` bytes | 0 | TBD | 1 byte | TBD: bounded by the < 4 KB blob buffer, but the exact payload cap is not stated (§9); a longer length is rejected as corrupt |
| Blob `crc32` | `uint32` | 0 | 4294967295 | 1 | a mismatch with the payload rejects the blob and defaults apply |
| `storageCrc` return | `uint32` | 0 | 4294967295 | 1 | no arithmetic beyond the CRC, so the full `uint32` range is returned |
| Save debounce window | `uint32` ms | 1000 | 1000 | 1 ms | fixed 1 s constant; two `storageSave()` calls inside the window produce one write, no wrap |
| `storageSaveForce()` | `bool` | 0 | 1 | 1 | bypasses the debounce window on every call; it still fails on a serialisation or backend error and then leaves the previous blob |
| `storageInit`/`storageLoad`/`storageSave`/`storageErase` return | `bool` | 0 | 1 | 1 | 0 reports failure (for example an NVS write failure); the RAM values are kept (§5) |

## 4. Behaviour

Blob format:

```
offset  size  field
0       4     magic "FCGY"
4       2     version
6       2     payload length
8       4     crc32 of payload
12      N     payload
```

Version 12 payload:

```
offset            size                     field
0                 191 * 4                  parameter values in table order
191 * 4           64 * 14                  logic-condition records, index order
191 * 4 + 896     128 * 5                  LED strip configs, index order
+ 640             16 * 4                   LED HSV colours
+ 704             6 * 6                    LED mode-colour indexes
+ 740             9                        LED special-colour indexes
+ 749             1                        LED visual-beeper byte
```

The LED block is `LED_CONFIG_BLOB_SIZE` = 750 bytes, so a version-12 payload is
2410 bytes. Version 11 has the older 188-value parameter block plus the same
logic block and no LED block:

```
offset            size                     field
0                 188 * 4                  parameter values in table order
188 * 4           64 * 14                  logic-condition records, index order
```

Version 10 payload carries the same logic block after the older 177-value
parameter block, so its values are a prefix of the current table:

```
offset            size                     field
0                 177 * 4                  parameter values in table order
177 * 4           64 * 14                  logic-condition records, index order
```

Version 9 payload carries only the parameter values (a prefix of the current
table, no logic block). Each logic-condition record is the 14-byte iNav wire
layout (enabled u8, activatorId i8, operation u8, operandA.type u8,
operandA.value u32 LE, operandB.type u8, operandB.value u32 LE, flags u8).
The CRC covers the parameter values and the logic block.

- NVS namespace `fc`, key `params`.
- Load validates magic, length, version and CRC before applying.
- **Current policy (2026-11-17)**: only `STORAGE_VERSION` 31 is accepted, and a
  v31 blob is accepted only when its stored row count equals `paramCount()`.
  Every other version, and every current-version blob with a different row
  count, goes through `rejectLoad()` (defaults, error counter +1, one
  block-reset count); no value crosses a table change. There is no migration
  path. The blob ceiling is 12288 bytes with 22 PG blocks (`storage.c`); the
  historical version rules below describe the formats that are now rejected.
- Version 12 requires exactly `191 * 4 + 64 * 14 + 750` bytes and restores the
  three blocks in order; a truncated or padded payload is rejected before any
  value is applied.
- Version 11 carries the full 188-value parameter payload plus the full logic
  block; any other length is rejected, so a truncated v11 blob never applies a
  partial table.
- Version 10 carries exactly the 177-value block plus the full logic block
  (the r56 format). It loads by applying the compiled defaults, overwriting the
  177 stored values and restoring the logic records; the six r60 parameters
  therefore keep their defaults. A v10 payload with no logic block, a shorter
  prefix or a truncated block is rejected.
- Version 9 carries parameter values only and keeps the parameter-prefix rule;
  every logic condition resets to its default (`enabled 0`, `activatorId -1`,
  operands 0, `flags 0`).
- Any other version loads defaults and logs; migrations are 9/10/11 -> 12 and
  older payloads keep their compiled LED defaults. Save always writes
  version 12.
- Save is explicit or on clean disarm; repeated `storageSave()` calls within
  1 s are debounced.
- `storageSaveForce()` always writes, even inside the window. The MSP save hook
  (`mspFcSaveConfig()`, `main/fc_main.c`) uses it, because the Configurator can
  send `MSP_EEPROM_WRITE` twice quickly and the second ACK must not be a lie
  while the first write is still inside 1 s. `storageSaveForce()` updates the
  debounce timestamp like a normal save, so the following periodic save still
  waits its window.
- Host backend uses a file path from a test define.

## 5. Error handling

- NVS write failure: return `false`, keep RAM values.
- Corrupt blob: defaults plus warning.
- Missing blob: defaults silently on first boot.

## 6. Resource budget

| Item | Value |
|---|---|
| RAM | one blob buffer < 4 KB |
| Save time | < 50 ms |
| NVS wear | one write per save, debounced |

## 7. Tests

- `test_storage`: round-trip every type; CRC corruption; truncated blob;
  version mismatch; magic mismatch.
- `test_storage` (r56/r60): version 11 writes `version 11`, the exact
  `paramCount * 4 + 64 * 14` payload and round-trips a logic record together
  with a parameter.
- `test_storage` (r60): a hand-built version-10 blob (the first 177 values
  followed by the moved logic block) loads its 177 values and the logic record,
  while `rssi_channel`, `rx_map_0..3` and `failsafe_throttle` keep their
  defaults; a version-10 blob without the logic block is rejected.
- `test_storage` (r56): a version-9 blob with the parameter block only loads
  its parameters and leaves every condition at the default (`activatorId -1`).
- `test_storage` (r56): the same deserialise/set path the 0x2023 handler uses,
  followed by save, init, load and read-back, returns the record byte-exact.
- `test_logic_conditions`: defaults, bounds and the 14-byte wire order.
- Debounce: two `storageSave()` calls in 100 ms produce one write.
- Forced save: two `storageSaveForce()` calls 100 ms apart produce two writes
  and the reloaded value is the second one; the normal save still debounces
  after a forced save.
- HIL: power cycle after `save`.
- Failure: a corrupted blob (one flipped payload byte, CRC mismatch) applies
  defaults; no corrupted value reaches the table.
- Failure: an NVS write failure returns `false` and the RAM values stay
  unchanged.
- Failure: after `storageErase`, `storageLoad` finds no blob, applies defaults
  silently and does not restore the erased values.

## 8. Acceptance evidence

Test output and a power-cycle capture showing the saved value.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Whether to keep two slots for atomic updates | no in V2; NVS handles power loss |
| 2 | Exact maximum blob payload length inside the < 4 KB buffer (header included); the §3.1 `payload length` max stays TBD | TBD; the blob buffer budget bounds it |

## 10. Prefix blob load and capacity

`STORAGE_MAX_PARAMS` is 192, matching the C1 table capacity (191 entries);
`PARAM_MAX_ENTRIES` was raised with it. The blob version is 12.

A version-9 stored payload shorter than the current table is accepted when its
length is a non-zero multiple of four and does not exceed the table payload.
Load applies `paramDefaults()` and `logicConditionsInit()` first and then
overwrites only the parameter entries present in the blob, so a parameter added
after the blob was written receives its compiled default without rewriting the
user's existing values. Lengths above the table, non-multiple-of-four lengths,
and magic/version/CRC mismatches still reject the blob and fall back to
defaults.

Version 10 is the only older layout that carries a logic block: its payload is
exactly `177 * 4 + 64 * 14` bytes. Load uses the first 177 values as the prefix
and the block at offset `177 * 4`, so `rssi_channel`, `rx_map_0..3` and
`failsafe_throttle` (the r60 append) receive their compiled defaults. A v10
payload of any other length is rejected; the previous "parameter-only v10"
prefix rule is gone because no writer ever produced that shape. Version 11
requires the full current payload plus block. Covered by
`test_storage.test_prefix_blob_keeps_stored_values`,
`test_storage.test_v9_blob_defaults_logic_conditions`,
`test_storage.test_v10_blob_loads_with_new_defaults`,
`test_storage.test_v10_blob_without_logic_block_rejected` and
`test_port_config_*` (which converts a v11 save into a v9 prefix blob).

## 11. Version 12 LED block (r65b)

The LED block is appended after the logic-condition block by
`ledConfigStorageBlob()` / `ledConfigStorageLoad()` (`main/led/led_config.c`).
It mirrors `PG_LED_STRIP_CONFIG` (`inav-6.0/src/main/io/ledstrip.h:151-157`):
128 packed 5-byte `ledConfig_t` records, 16 `hsvColor_t` (h u16, s u8, v u8),
six mode-colour rows of six direction indexes, nine special-colour indexes and
the visual-beeper byte. The packed record layout is the gcc 40-bit layout used
by iNav (`0..7` position, `8..15` function, `16..23` overlay, `24..27` colour,
`28..33` direction, `34..39` params), independent of this compiler's bitfield
rules because encode/decode is explicit.

Exact-length validation: `ledConfigStorageLoad()` accepts only
`LED_CONFIG_BLOB_SIZE` (750) bytes and resets every array to the
`pgResetFn_ledStripConfig()` defaults on any mismatch. Version 11, 10 and 9
payloads do not carry the block; the loader calls `ledConfigInit()` after the
parameter and logic stages, so those entries keep their compiled defaults.
The visual-beeper byte is applied through `paramSet("ledstrip_visual_beeper")`,
so the C1 scalar stays the single runtime source of truth.

Tests: `test_storage.test_v12_led_block_round_trip` (config fields, colour,
mode colour, special colour and beeper survive save/load),
`test_storage.test_v11_blob_resets_led_block`,
`test_storage.test_truncated_led_block_rejected` and the existing v10/v9
legacy-load tests.

## 12. Version 21 through 31 containers

`STORAGE_VERSION` is 31 and it is the **only** accepted version; the notes
below are historical and describe formats that now take `rejectLoad()`
(defaults, no value carried over). Version 31 replaces the invented q15 MAG rows with the
iNav raw `magzero_x/y/z` and `maggain_x/y/z` rows appended at the parameter
payload tail (outside `PARAM_DEFAULTS_NO_MIXER`, after `mag_declination`). The
six old MAG rows sat immediately before `serial_port_0_function`, so a
v29/v30 payload uses a 6-row removed run; v25–v28 use the combined 8-row run
(six old MAG rows plus `mag_axis_perm`/`mag_axis_sign`), plus the existing IMU
and PID runs. Removed MAG values are dropped, never reinterpreted as raw:
after any v19–v30 load `magzero_* = 0` and `maggain_* = 1024`. Only
`mag_declination`, `align_board_*`, `align_mag*` and non-MAG parameters
survive.

Version 30 appended `mag_declination` at the parameter payload tail; a v29
payload keeps every existing index and the new setting takes its default 0.
Version 29 removed the two invented `mag_axis_perm`/`mag_axis_sign` rows; v28
blobs drop that pair, v27/v26 blobs drop the mag and IMU mount rows, and
v25-or-older blobs keep the existing PID/IMU mapping plus the mag-run offset.
Version 28 removed the two invented `imu_axis_*` rows. Version 26 removed the
twelve invented `pid_*` rows. Version 25 adds
`pidProfile_t.pidControllerType` inside the existing 56-byte PID profile
record; the byte was struct padding in version 24, so the block width and every
other wire size are unchanged. A version 24 or older blob loads through the
same layout and only that field takes its `AUTO` default. Version 24 appended
the waypoint mission block (PG_WAYPOINT_MISSION_STORAGE 1007 persisted under
wire id 58, 300 bytes: 15 records of `lat i32, lon i32, alt i32, p1 i16,
p2 i16, p3 i16, action u8, flag u8`) and grows the block region to seventeen
records. Version 23 appended the rc controls block (PG 25, 10 bytes) for
sixteen records. Version 22 added no block. Save always writes version 31.

The loader accepts version 31 only, and only when `layout.storedCount ==
paramCount()`; every other version or row count is discarded wholesale
(defaults, one error and one block-reset count). A pre-change 375-row v31 blob
is rejected the same way (`test_storage.test_pre_change_blob_invalid`). The
container ceiling is 12288 bytes and the PG block set is 22 blocks: ids
`60` geozone config (20 B), `61` geozones (63 × 16 B), `62` geozone vertices
(126 × 12 B) and `63` safehomes (8 × 12 B), all version 1. `PG_BLOCK_BLOB_SIZE_TOTAL`
is 7116 and the PG wire total is 7292. `STORAGE_VERSION_V30`..`STORAGE_VERSION_V19`
remain defined only so the rejection tests can spell the old version words.

Tests: `test_storage.test_v21_blob_loads_unchanged` (a v21 header keeps every
parameter, legacy logic record, PG block and OSD layout unchanged with no block
reset), `test_storage.test_current_blob_loads_identically`,
`test_storage.test_v24_mission_block_round_trip` (three records survive save
and load), `test_storage.test_v23_blob_loads_with_an_empty_mission` (the
missing block is empty and every pre-existing value is unchanged),
`test_storage.test_v22_blob_loads_with_rc_controls_defaults` (the absent block
resets while pre-existing blocks keep their values),
`test_storage.test_corrupt_mission_block_resets_only_that_block`,
`test_storage.test_corrupt_rc_controls_block_resets_only_that_block`,
`test_storage.test_corrupt_osd_block_resets_only_that_block`, and the existing
`test_storage.test_version_mismatch_rejected` (a v26 header is rejected), and
`test_storage.test_v24_blob_defaults_pid_controller_type_to_auto` (a v24 PID
block keeps its gains and defaults only the controller type to `AUTO`).
