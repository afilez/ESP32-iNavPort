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
- Debounce repeated saves.
- Erase.

## 3. Interface

`main/config/storage.h`:

```c
bool storageInit(void);
bool storageLoad(void);
bool storageSave(void);
bool storageErase(void);
uint32_t storageCrc(void);
```

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| Blob `version` | `uint16` | 0 | 65535 | 1 | a version other than the current one loads defaults and logs; no truncation or migration |
| Blob `payload length` | `uint16` bytes | 0 | TBD | 1 byte | TBD: bounded by the < 4 KB blob buffer, but the exact payload cap is not stated (§9); a longer length is rejected as corrupt |
| Blob `crc32` | `uint32` | 0 | 4294967295 | 1 | a mismatch with the payload rejects the blob and defaults apply |
| `storageCrc` return | `uint32` | 0 | 4294967295 | 1 | no arithmetic beyond the CRC, so the full `uint32` range is returned |
| Save debounce window | `uint32` ms | 1000 | 1000 | 1 ms | fixed 1 s constant; two saves inside the window produce one write, no wrap |
| `storageInit`/`storageLoad`/`storageSave`/`storageErase` return | `bool` | 0 | 1 | 1 | 0 reports failure (for example an NVS write failure); the RAM values are kept (§5) |

## 4. Behaviour

Blob format:

```
offset  size  field
0       4     magic "FCGY"
4       2     version
6       2     payload length
8       4     crc32 of payload
12      N     payload (parameter values in table order)
```

- NVS namespace `fc`, key `params`.
- Load validates magic, length, version and CRC before applying.
- Version mismatch loads defaults and logs; no migration in V2.
- Save is explicit or on clean disarm; repeated saves within 1 s are debounced.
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
- Debounce: two saves in 100 ms produce one write.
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

## 10. Prefix blob load and capacity (C5)

`STORAGE_MAX_PARAMS` was raised from 80 to 96 to match the 83-entry C1 table.
The blob version stays 4.

A stored payload shorter than the current table is accepted when its length is
a non-zero multiple of four and does not exceed the table payload. Load applies
`paramDefaults()` first and then overwrites only the entries present in the
blob, so a parameter added after the blob was written receives its compiled
default without rewriting the user's existing values. Lengths above the table,
non-multiple-of-four lengths, and magic/version/CRC mismatches still reject the
blob and fall back to defaults. Covered by
`test_storage.test_prefix_blob_keeps_stored_values` and
`test_port_config_*`.
