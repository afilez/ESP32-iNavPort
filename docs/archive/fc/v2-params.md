> Historical record. Superseded; not a current source.

# V2 — Parameters, Persistence and CLI

Status: draft for approval
Parent: `docs/fc_development_scheme.md` §6 V2 (program scheme)
Predecessor: V1 (attitude)
Successor: V3 (calibration)

This is the implementation-level scheme for V2. It fixes the parameter model,
the storage format, the CLI surface and the persistence boundary.

---

## 1. Goal and runnable increment

At the end of V2:

- every tunable used by V1 lives in one typed table,
- values can be read and written by name from the console,
- `save` persists them, `defaults` restores them,
- a power cycle restores the saved values,
- a corrupted or version-mismatched blob falls back to defaults with a warning.

Runnable increment: `set attitude_kp 600`, `save`, unplug, replug, `get
attitude_kp` returns 600.

---

## 2. Scope boundary

### 2.1 In scope

| Area | Included |
|---|---|
| Parameter model | typed entries, name, unit, min, max, default |
| Access | get/set by name, enumerate for `dump` |
| Storage | NVS on C6, file backend on host, versioned blob |
| CLI | `get`, `set`, `dump`, `save`, `defaults`, `version` |
| Migration | version mismatch loads defaults and logs |
| Tests | round-trip for every type, boundary, corruption |

### 2.2 Out of scope

| Excluded | Reason |
|---|---|
| Navigation parameter groups | added with V5 |
| Profiles / multiple parameter sets | not required by any milestone |
| Live tuning over MSP | Configurator uses CLI in this program |
| Wear levelling beyond NVS | NVS already provides it |

---

## 3. Interface contracts

### 3.1 Parameter table (`main/config/param.h`)

```c
typedef enum {
    PARAM_U8,
    PARAM_U16,
    PARAM_U32,
    PARAM_I32,
    PARAM_Q16,     /* stored as int32, displayed as decimal */
    PARAM_BOOL
} paramType_t;

typedef struct {
    const char *name;
    paramType_t type;
    void       *value;
    int32_t     min;
    int32_t     max;
    int32_t     defaultValue;
    const char *unit;
} paramDef_t;

bool paramInit(void);
bool paramGet(const char *name, int32_t *out);
bool paramSet(const char *name, int32_t in, int32_t *applied);
bool paramSetDefault(const char *name);
bool paramDefaults(void);
int  paramCount(void);
const paramDef_t *paramAt(int index);
uint16_t paramVersion(void);
```

Rules:

- The table is a static array; modules register pointers at init.
- `paramSet` clamps to `[min, max]` and returns the applied value; the CLI
  prints the clamp.
- Names are lower snake case and stable once released.
- No dynamic allocation.

### 3.2 Storage (`main/config/storage.h`)

```c
bool storageInit(void);
bool storageLoad(void);
bool storageSave(void);
bool storageErase(void);
uint32_t storageCrc(void);
```

Rules:

- One NVS namespace `fc`, one blob per parameter group.
- Blob header: `magic` (4 bytes), `version` (u16), `payloadLen` (u16),
  `crc32` (u32).
- `storageLoad` validates magic, version and CRC before applying values.
- Host backend uses a single file; the path is a build-time test define.
- Save is explicit and also runs on clean disarm; repeated saves within 1 s
  are debounced.

### 3.3 CLI surface (`main/cli/cli.c`)

| Command | Behaviour |
|---|---|
| `get <name>` | prints `name = value unit (min..max)` |
| `set <name> <value>` | prints applied value, or `error: range` |
| `dump` | prints every parameter, one per line |
| `save` | persists and prints `saved <n> bytes, crc <hex>` |
| `defaults` | restores defaults, does not save |
| `version` | prints firmware version, target name, param version |

Unknown name: `error: unknown parameter <name>`. Unknown command:
`error: unknown command`.

---

## 4. Work breakdown

| ID | Change | Files | Verification |
|---|---|---|---|
| V2.1 | Parameter table and defaults | `main/config/param.c/.h`, `test/spec/test_param.c` | `test_param` passes all types and bounds |
| V2.2 | CLI get/set/dump | `main/config/param.c` (commands), `main/cli/console.c` (dispatch), `test/spec/test_cli.c` | console round-trip by name |
| V2.3 | Storage backends | `main/config/storage.c/.h`, `test/spec/test_storage.c` | host file round-trip; C6 NVS read after write |
| V2.4 | Defaults and version fallback | `main/config/param.c`, `storage.c` | corrupted and version-mismatch blobs load defaults with a log |
| V2.5 | Power-cycle persistence | none | `save`, unplug, replug, `get` returns the saved value |

Gate for every row: build exit 0, host tests exit 0, and the row's
verification captured.

---

## 5. Resource budget

| Resource | Budget | Basis |
|---|---|---|
| RAM | < 2 KB (table + one blob buffer) | 40-60 parameters, int32 each |
| Flash | < 8 KB added | table plus CLI strings |
| NVS | one namespace, < 4 KB per blob | current parameter set |
| Save latency | < 50 ms | NVS write of one blob |

The parameter table is read by the control task at 100 Hz and by the attitude
callback at 500 Hz. Entries used in the 500 Hz path must be cached in RAM at
load time, not looked up by name per iteration.

---

## 6. Failure modes and rollback

| Failure | Behaviour | Rollback |
|---|---|---|
| NVS write fails | CLI prints `error: save failed`; RAM values stay | retry once; keep running with unsaved values |
| Blob CRC mismatch | defaults loaded, warning printed | none; the user re-saves |
| Version mismatch | defaults loaded, warning printed | none; migration is not implemented in V2 |
| Out-of-range set | clamped and reported | none |
| Repeated saves | debounced to one per second | none |
| Name collision | `paramInit` fails at boot with a clear log | build-time test enumerates names |

---

## 7. Open questions

| # | Question | Needed by | Default |
|---|---|---|---|
| 1 | Which V1 gains are exposed as parameters? | V2.1 | Mahony kp/ki, accel LPF, yaw reference |
| 2 | Is `q16` displayed as decimal or raw? | V2.2 | decimal with four fractional digits |
| 3 | Should `defaults` also save? | V2.4 | no; explicit `save` is required |

---

## 8. Build cost

| Item | Value |
|---|---|
| Components | C1, C2 (2) |
| Layers | L1-L2 |
| Acceptance items | 5 |
| Code | 400-600 lines including tests |

Cost is counted in components and layers. The host storage backend is
accepted in L2 before the C6 NVS backend, so the parameter contract is
validated without hardware.
