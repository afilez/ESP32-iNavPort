# C1 — Parameter Table

Status: implemented; HIL verified
Layer: L1
Milestone: V2
Depends on: B2

## 1. Purpose

Hold every tunable in one typed table with bounds, defaults and units, so
other components read and write values by name.

## 2. Responsibilities

- Define parameter types and a static table.
- Register module-owned pointers at init.
- Get, set, clamp, reset to default.
- Enumerate for `dump`.
- Expose the table version.

## 3. Interface

`main/config/param.h`:

```c
typedef enum {
    PARAM_U8, PARAM_U16, PARAM_U32, PARAM_I32, PARAM_Q16, PARAM_BOOL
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
bool paramDefaults(void);
int  paramCount(void);
const paramDef_t *paramAt(int index);
uint16_t paramVersion(void);
```

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `paramDef_t.name` | `const char *` | 1 | TBD | 1 byte | TBD: no maximum name length is defined; the rejection path for an over-long name is the §9 question |
| `paramDef_t.min`, `paramDef_t.max` | `int32_t` | -2147483648 | 2147483647 | 1 (parameter unit) | a value outside `min..max` is clamped by `paramSet`, which returns the applied value; the fields themselves are never widened |
| `PARAM_U8` value | `uint8_t` | 0 | 255 | 1 | clamped to the declared `min..max`, itself inside 0..255 |
| `PARAM_U16` value | `uint16_t` | 0 | 65535 | 1 | clamped to the declared `min..max`, itself inside 0..65535 |
| `PARAM_U32` value | `uint32_t` | 0 | 4294967295 | 1 | clamped to the declared `min..max`; a `paramSet` input is `int32_t` and so cannot exceed 2147483647 |
| `PARAM_I32` value | `int32_t` | -2147483648 | 2147483647 | 1 | clamped to the declared `min..max` |
| `PARAM_Q16` value | `int32_t` Q16.16 | -32768 | 32767.99998 (32768 exclusive) | 1.5e-5 | clamped to the declared `min..max`; display converts by dividing by 65536 |
| `PARAM_BOOL` value | `bool` | 0 | 1 | 1 | clamped to 0..1 |
| `paramGet` out / `paramSet` applied | `int32_t` | -2147483648 | 2147483647 | the parameter's own resolution | `paramSet` clamps into `min..max` and stores the applied value; `paramGet` never yields a value outside `min..max` |

## 4. Behaviour

- Names are lower snake case, unique, stable after release.
- `paramSet` clamps and returns the applied value.
- `PARAM_Q16` stores int32 Q16.16; display converts to decimal.
- The table is static; no allocation.
- Duplicate names make `paramInit` fail with a log.
- Parameters used in the 500 Hz path are cached by their owner after load.

## 5. Error handling

- Unknown name: `false`, no change.
- Wrong type or out of range: clamp, return `true` with the applied value.
- `paramInit` failure is fatal for the configuration layer, not for boot.

## 6. Resource budget

| Item | Value |
|---|---|
| RAM | 40-60 entries x ~24 B |
| Flash | strings and table < 4 KB |
| Lookup | linear scan, < 1 us |

## 7. Tests

- `test_param`: round-trip every type, min/max, clamp, duplicate detection.
- Enumeration count matches the table.
- `defaults` restores every entry.
- Failure: `paramGet("no_such")` returns `false` and leaves `*out` unchanged;
  `paramSet("no_such", 1, &applied)` returns `false` and writes nothing.
- Failure: `paramSet` with `max + 1` returns `true` with `applied == max`, and
  `min - 1` returns `true` with `applied == min`.
- Failure: a duplicate name makes `paramInit` return `false`.

## 8. Acceptance evidence

Test output and a `dump` capture covering every parameter.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Whether to support string parameters | no |
| 2 | Naming prefix per module | `att_`, `ctl_`, `nav_` |
| 3 | Maximum parameter name length (including the terminating NUL); the §3.1 `name` row stays TBD until a limit is chosen | TBD; no limit is stated |

## 10. Runtime serial-port parameters (C5)

The table is version 5 and now holds 83 entries; `PARAM_MAX_ENTRIES` and
`STORAGE_MAX_PARAMS` were raised from 80 to 96. `PARAM_DEF_U8` was added to
`paramDefaultType_t` (mapped to the existing `PARAM_U8` type) so function and
enum parameters keep an 8-bit range.

| Name | Type | Min | Max | Default |
|---|---|---|---|---|
| `serial_port_0_function` | U8 | 0 | 255 | target port 0 function |
| `serial_port_1_function` | U8 | 0 | 255 | target port 1 function |
| `serial_port_2_function` | U8 | 0 | 255 | target port 2 function |
| `serial_port_0_baud` | I32 | 0 | 10000000 | `TARGET_PORT0_BAUD` |
| `serial_port_1_baud` | I32 | 0 | 10000000 | `TARGET_PORT1_BAUD` or 0 |
| `serial_port_2_baud` | I32 | 0 | 10000000 | `TARGET_LP_UART_BAUD` or 0 |
| `serialrx_provider` | U8 | 0 | 255 | target receiver provider |
| `serialrx_uart` | U8 | 0 | 255 | port carrying SERIAL_RX |

Function values: NONE=0, MSP=1, SERIAL_RX=2, IBUS_ESC=3, GNSS=4. Provider
values: CRSF=0, IBUS=1. Baud 0 means auto and resolves to the target rate in
`portConfigResolve`; the validator accepts only 0 or 1200..5000000. The stored
enum maxima (255) are deliberately wider than the valid sets so an unknown
persisted value is rejected by `portConfigResolve` with a readable error
instead of being silently clamped.

The defaults are target-derived in `main/config/port_config_defaults.h`.
`test_console` keeps `PARAM_DEFAULTS_NO_MIXER`; the eight parameters were added
inside that guard so the fixture's four-parameter golden table is unchanged.
When those parameters are absent, `portConfigResolve` applies the compiled
target defaults.

The `serial` CLI command prints and edits these values; see
`docs/fc/evidence/C5/C5-record.md`.
