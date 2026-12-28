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
| Blob `version` | `uint16` | 0 | 65535 | 1 | 39 is current and the only accepted container version; any other version is rejected wholesale (defaults, no value carried over); no truncation |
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

Current payload: a 2-byte legacy length (`3574` with the 387-row table), the
legacy segment (the embedded version-16 layout: 387 × 4 = 1548 parameter
bytes in table order, 64 × 14 = 896 logic-condition bytes, the 750-byte LED
block, 32 serial bytes, 12 rx2 bytes and the 336-byte legacy MSP config;
total `STORAGE_V16_BLOB_LENGTH(387) == 3574`), a 4-byte CRC of that segment,
then the PG block region. The PG region is 20 blocks: 4600 payload bytes plus
one 8-byte header per block, 4760 wire bytes in total. The payload length
field is therefore 2 + 3574 + 4 + 4760 = `8340` bytes, and the complete blob
is 12 header + 8340 = `8352` bytes (`STORAGE_PAYLOAD_MAX` remains 12276).

Historical embedded layouts (not accepted container versions): the
version-12/11/10/9 descriptions below document the old legacy payload shapes.
Only version 39 is accepted now.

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

Version 10 was a historical 177-value payload. It is not accepted:

```
offset            size                     field
0                 177 * 4                  parameter values in table order
177 * 4           64 * 14                  logic-condition records, index order
```

Version 9 was a historical parameter-only payload. It is not accepted. Each logic-condition record is the 14-byte iNav wire
layout (enabled u8, activatorId i8, operation u8, operandA.type u8,
operandA.value u32 LE, operandB.type u8, operandB.value u32 LE, flags u8).
The CRC covers the parameter values and the logic block.

- NVS namespace `fc`, key `params`.
- Load validates magic, length, version and CRC before applying.
- **Current policy**: only `STORAGE_VERSION` 39 is accepted.
  A different container version, bad magic, bad CRC, or an impossible payload
  length goes through `rejectLoad()`: the parameter table, every PG block and
  the receiver input block return to compiled defaults.
- A current container whose embedded parameter row count differs (for example
  an older 386-row payload) resets that legacy unit (parameters,
  logic, LED, serial, rx2, legacy MSP) and then loads the independent PG block
  region.  This mirrors iNav `pgLoad()`: a PG record whose version does not
  match is reset; matching records still load.
- A PG block with a wrong version, width or CRC resets only that block.  A
  `load()` failure now also resets that block before returning.
- There is no migration path, no prefix load, no field re-indexing and no
  partial apply.  Because the container version changed 38 -> 39, every older
  version-38 blob is rejected wholesale (defaults, no value carried over);
  re-import the configuration with iNav Configurator / re-provision the bench
  (`docs/fc/provisioning.md`) and save again.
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
| RAM | one blob buffer 12 KiB (`STORAGE_BLOB_MAX` 12288 B); current 387-row blob is 8352 bytes |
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

## 10. Capacity and re-import policy

`STORAGE_MAX_PARAMS` is 400, matching the C1 table capacity
(`PARAM_MAX_ENTRIES` 400; the current table holds 387 entries, including the
tail `report_cell_voltage` row). The container version is 39; the embedded parameter
segment keeps the version-16 internal layout. None of the older 9/10/11/12
payload shapes, nor version 38 containers, is accepted. The 387-row version-39
blob is 8352 bytes (12-byte header + 8340-byte payload) with a 20-block
4600-byte PG region (4760 wire bytes).

There is no prefix load and no partial table update. A blob must carry exactly
the current parameter count and the current fixed blocks; otherwise the whole
blob is rejected and compiled defaults apply. The supported recovery path is
to re-import the configuration with iNav Configurator, not to migrate the NVS
image.

## 11. Version 12 LED block (r65b)

The LED block is appended after the logic-condition block by
`ledConfigStorageBlob()` / `ledConfigStorageLoad()` (`main/led/led_config.c`).
It mirrors `PG_LED_STRIP_CONFIG` (`tools/reference/inav/src/main/io/ledstrip.h:151-157`):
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

## 12. Version 21 through 39 containers

`STORAGE_VERSION` is 39 and it is the **only** accepted version; the notes
below are historical and describe formats that now take `rejectLoad()`
(defaults, no value carried over). The current container is version 39; its PG
region holds the 20 blocks listed in `storage.c` (4600 payload bytes plus 20 ×
8-byte headers = 4760 wire bytes). Version 31 replaced the
invented q15 MAG rows with the
iNav raw `magzero_x/y/z` and `maggain_x/y/z` rows appended at the parameter
payload tail (outside `PARAM_DEFAULTS_NO_MIXER`, after `mag_declination`). The
six old MAG rows sat immediately before `serial_port_0_function` in historical
layouts. Those layouts are not accepted now; no row is re-indexed and no old
MAG value is reinterpreted. A rejected blob leaves every MAG setting at its
compiled default.

Historical v19–v35 layouts are documentation only: they are not load paths
and no field is re-indexed or reinterpreted. The current policy is one exact
format, one exact row count (387).

The loader accepts version 39 only, and only when `layout.storedCount ==
paramCount()` (387); every other version or row count is discarded wholesale
(defaults, one error and one block-reset count). A pre-change 372-row v32 blob
and the previous 385-row v36 blob are rejected the same way
(`test_storage.test_pre_change_blob_invalid`,
`test_storage.test_previous_version_35_blob_rejected`). A version-38 blob is
rejected wholesale (`test_storage.test_previous_version_38_blob_rejected`). A
version-39 blob whose embedded payload still carries 386 rows resets the legacy
parameter/logic/LED/serial/rx2/legacy-MSP unit while the independent PG blocks
still load (`test_storage.test_previous_row_count_386_resets_legacy_unit`). The
container ceiling is 12288 bytes and the PG block set is 20 blocks, with
`PG_BLOCK_BLOB_SIZE_TOTAL` 4600 and the PG wire total 4760 (4600 payload bytes
plus 20 eight-byte headers). Block `60` is `timer_overrides` (7 × 1 B, version
1, iNav PG 1032); block `59` is fw_autoland approach; the last block is `63`
safehomes (8 × 12 B, version 1); ids 61/62 are unused in the current block set.
`STORAGE_VERSION_V31`..`STORAGE_VERSION_V9` remain defined only so the
rejection tests can spell the old version words.

Tests: `test_storage.test_version_mismatch_rejected`,
`test_storage.test_pre_change_blob_invalid`,
`test_storage.test_previous_version_35_blob_rejected`,
`test_storage.test_previous_version_38_blob_rejected`,
`test_storage.test_previous_row_count_386_resets_legacy_unit`,
`test_storage.test_report_cell_voltage_round_trip`,
`test_storage.test_motor_poles_persists`,
`test_storage.test_current_blob_loads_identically`,
`test_storage.test_current_safehome_round_trip`,
`test_storage.test_pg_block_versions_written`,
`test_storage.test_gps_block_version_two_preserves_params`, and the corrupt-block
reset cases. Older-version fixtures now assert rejection, not migration
(`test_storage` passed in the 108/108 host run recorded in `fix-list.md`).
