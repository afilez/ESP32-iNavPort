# C1 — Parameter Table

Status: implemented; HIL verified
Layer: L1
Milestone: V2
Depends on: B2
Current table version: **18** (2026-12-28, `report_cell_voltage` appended). The
`paramVersion()` / storage-version numbers in the historical sections below
describe earlier layouts; the current storage version is **39**.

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
    PARAM_U8, PARAM_U16, PARAM_U32, PARAM_I32, PARAM_Q16, PARAM_BOOL,
    PARAM_Q15, PARAM_I16
} paramType_t;

/*
 * iNav MODE_LOOKUP metadata: value N is named by values[N]; the valid range is
 * 0..count-1 and no min/max are stored.
 */
typedef struct {
    const char *const *values;
    uint16_t           count;
} paramEnum_t;

typedef struct {
    const char *name;
    paramType_t type;
    void       *value;
    int32_t     min;
    int32_t     max;
    int32_t     defaultValue;
    const char *unit;
    const paramEnum_t *enumTable; /* NULL for a numeric value */
} paramDef_t;

bool paramInit(void);
bool paramGet(const char *name, int32_t *out);
bool paramSet(const char *name, int32_t in, int32_t *applied);
bool paramDefaults(void);
int  paramCount(void);
const paramDef_t *paramAt(int index);
uint16_t paramVersion(void);
const paramEnum_t *paramEnumByName(const char *name);
const char *paramEnumValueName(const paramEnum_t *enums, int32_t value);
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
| `PARAM_Q15` value | `int16_t` | -32768 | 32767 | 1 | clamped to the declared `min..max`, itself inside INT16 |
| `PARAM_I16` value | `int16_t` | -32768 | 32767 | 1 | internal signed 16-bit type; stored in the existing 4-byte slot, 2 bytes in a PG record, MSP2 type 3 with a 2-byte payload |
| `PARAM_BOOL` value | `bool` | 0 | 1 | 1 | clamped to 0..1 |
| `paramGet` out / `paramSet` applied | `int32_t` | -2147483648 | 2147483647 | the parameter's own resolution | `paramSet` clamps into `min..max` and stores the applied value; `paramGet` never yields a value outside `min..max` |
| `paramEnum_t.count` | `uint16_t` | 0 | 65535 | 1 | a lookup parameter's valid values are `0..count-1`; 0 means "no lookup table" and is treated as absent metadata |
| `paramDef_t.enumTable` | `const paramEnum_t *` | NULL | - | - | NULL means a numeric (`MODE_DIRECT`) value; `paramEnumValueName` returns NULL for a NULL/empty table or an out-of-range value |

`PARAM_I16` is an internal type, not a new user configuration mechanism. The
raw magnetometer calibration rows use it:

| Name | Type | Default | Min | Max | Unit |
|---|---|---|---|---|---|
| `magzero_x/y/z` | `PARAM_I16` | 0 | -32768 | 32767 | `-` |
| `maggain_x/y/z` | `PARAM_I16` | 1024 | 1 | 32767 | `-` |

`magzero_*` is the raw hard-iron zero in chip counts; `maggain_*` is the raw
per-axis gain with 1024 unity. Both are appended at the table tail, outside
`PARAM_DEFAULTS_NO_MIXER`, and follow iNav's `compass.c:455-475`. The `1` lower
bound is a deliberate local deviation from iNav's `INT16_MIN..INT16_MAX`: a
zero gain would divide by zero.

## 4. Behaviour

- Names are lower snake case, unique, stable after release.
- `paramSet` clamps and returns the applied value.
- `PARAM_Q16` stores int32 Q16.16; display converts to decimal.
- The table is static; no allocation.
- Duplicate names make `paramInit` fail with a log.
- Parameters used in the current hot path (`imu` 250 Hz / `control` at configured `looptime`, default 200 Hz) are cached by their owner after load.

## 5. Error handling

- Unknown name: `false`, no change.
- Wrong type or out of range: clamp, return `true` with the applied value.
- `paramInit` failure is fatal for the configuration layer, not for boot.

## 6. Resource budget

| Item | Value |
|---|---|
| RAM | 40-60 entries x ~24 B, plus 8 B per entry for `enumTable` (154 entries: ~4.9 KB total) |
| Flash | strings and table < 4 KB, plus eleven enum name arrays (75 names) |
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
- Enum metadata: `paramEnumByName` returns the table attached to
  `paramDef_t::enumTable` for the four enum-valued parameters; every slot is
  named; a numeric parameter, an unknown name and a NULL name all return NULL.
- Failure: `paramEnumValueName` returns NULL for a NULL table, for `-1` and for
  `count`, and the last valid value resolves to its name.
- Failure: a binding whose parameter is absent makes `paramInit` return
  `false` rather than dropping the metadata silently.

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
| `receiver_type` | U8 | 0 | 3 | target `PORT_CFG_DEFAULT_RX_TYPE` (`SERIAL` when a port is `SERIAL_RX`) |

Function values: NONE=0, MSP=1, SERIAL_RX=2, IBUS_MASTER=3, GNSS=4,
ESC_SENSOR=5, SBUS_OUTPUT=6, TELEMETRY_IBUS=7. Provider values: CRSF=0,
IBUS=1, SBUS=2. `IBUS_MASTER` is the local name for the IBUS accessory master;
it persists iNav `SERIAL_FUNCTION_UNUSED_1` (`io/serial.h:47`, wire bit 13, the
former UAV_INTERCONNECT) because the Configurator has no id 13. `TELEMETRY_IBUS`
(`1 << 9`) is auxiliary with `RX_SERIAL` or `MSP`; alone it is the standalone
iBus telemetry port consumer. `ESC_SENSOR`
is iNav `FUNCTION_ESCSERIAL`, the receive-only BLHeli/KISS ESC telemetry link.
None of these is a receiver type and none selects a receiver backend.
Receiver selection
is `receiver_type` plus `serialrx_provider` on a `SERIAL_RX` port. Baud 0 means
auto and resolves to the target rate in `portConfigResolve`; the validator
accepts only 0 or 1200..5000000. The stored enum maxima (255) are deliberately
wider than the valid sets so an unknown persisted value is rejected by
`portConfigResolve` with a readable error instead of being silently clamped.

The defaults are target-derived in `main/config/port_config_defaults.h`.
`test_console` keeps `PARAM_DEFAULTS_NO_MIXER`; the eight parameters sit outside
that guard because they are port configuration rather than mixer data, so the
fixture exercises the enum `get` path. When those parameters are absent,
`portConfigResolve` applies the compiled target defaults.

The `serial` CLI command prints and edits these values; see
`docs/fc/evidence/C5/C5-record.md`.

### 10.1 Enum lookup metadata

The four enum-valued serial-port parameters carry a `paramEnum_t` lookup table
through `paramDef_t::enumTable`; the seven sensor-hardware parameters added in
r59 carry tables of their own (§13.3), and `dynamic_gyro_notch_mode` carries
the M5 lookup table (§15). The remaining 176 entries keep
`enumTable == NULL` and are unchanged. The values, bounds and defaults are
still owned by `param_defaults.c`; only the names and the valid-value count live
in the metadata, bound by parameter name in `main/config/param.c`. `paramInit`
refuses a binding whose parameter is absent, so a rename fails at startup
instead of silently dropping the table.

| Parameter | Values (index = stored value) |
|---|---|
| `serial_port_0_function`, `serial_port_1_function`, `serial_port_2_function` | `NONE`, `MSP`, `SERIAL_RX`, `IBUS_MASTER`, `GNSS`, `ESC_SENSOR`, `SBUS_OUTPUT`, `TELEMETRY_IBUS` |
| `serialrx_provider` | `CRSF`, `IBUS`, `SBUS` |
| `receiver_type` | `NONE`, `SERIAL`, `MSP`, `SIM (SITL)` |

The names are the spellings `portFunctionName()` and `portProviderName()` return
in `main/config/port_config.c`; `test_console` asserts the equality for every
index so the two surfaces cannot drift.

### 10.2 `Allowed values:` grammar

`get <name>` prints the existing `<name> = <value>` line, then either the
numeric window or the value names:

```
Allowed range: 0 - 255
Allowed values: NONE, MSP, SERIAL_RX, IBUS_MASTER, GNSS, ESC_SENSOR, SBUS_OUTPUT
```

The grammar is iNav's (`tools/reference/inav/src/main/fc/cli.c:585-607`): `Allowed values:`
followed by one space and each name, separated by `,` + one space, with no
trailing comma, then `\r\n`. The same rendering covers the sensor-hardware
tables, e.g. `get acc_hardware` prints
`Allowed values: NONE, AUTO, MPU6000, MPU6500, MPU9250, BMI160, ICM20689, BMI088, ICM42605, BMI270, LSM6DXX, MPU6050, FAKE`.
The caller emits a second `\r\n` exactly as it does for `Allowed range:`, so the
blank line between entries is preserved. A parameter without `enumTable` keeps
the existing `Allowed range:` output byte-for-byte. An unnamed slot is skipped
rather than printed as an empty name.

### 10.3 `MSP2_COMMON_SETTING_INFO` for lookup settings

A lookup parameter reports `MODE_LOOKUP` (0x40, iNav's
`SETTING_MODE_OFFSET = 6`), `min = 0`, `max = count - 1`, and appends each value
name NUL-terminated between the two profile bytes and the raw value
(`tools/reference/inav/src/main/fc/fc_msp.c:3588-3660`). `MSP2_COMMON_SET_SETTING` rejects a
value outside `0..count-1` with `MSP_RESULT_ERROR` before touching storage,
where iNav checks `settingGetMax()` (`fc_msp.c:3354-3377`). `paramSet()` still
clamps the wider stored range, so a persisted unknown byte remains diagnosable
by `portConfigResolve`; only the MSP2 and CLI surfaces treat the lookup bound as
authoritative.

### 10.4 Provenance and deliberate deviations

The lookup-table *shape* (index -> name, min 0, max count-1), the CLI grammar
and the MSP2 field order are iNav's. The value *sets* are local:

- iNav has no `serial_port_N_function` setting; it configures a port with the
  `serial <id> <functionMask> <bauds>` command and a bitmask
  (`tools/reference/inav/src/main/io/serial.h:32-61`, `fc/cli.c:789-880`). This firmware
  keeps a six-value enum, using iNav's `NONE`/`MSP` spellings and its
  `FUNCTION_RX_SERIAL` and `FUNCTION_GPS` concepts. `IBUS_MASTER` is a project
  extension on `FUNCTION_UNUSED_1` (bit 13); `ESC_SENSOR` maps
  `FUNCTION_ESCSERIAL` and `SBUS_OUTPUT` maps `FUNCTION_SERVO_SERIAL`.
- iNav's `serialrx_provider` uses the `serial_rx` table ordered
  `SPEK1024 ... IBUS(4) ... CRSF(6)` (`tools/reference/inav/src/main/fc/settings.yaml:31`).
  This firmware stores `CRSF=0, IBUS=1, SBUS=2`, so reusing iNav's order would
  misdecode every persisted value. The names CRSF/IBUS/SBUS are iNav's
  spellings for the same protocols, but the indices are not interchangeable; a
  Configurator reads this firmware's names from the firmware itself.

### 10.5 Tests

- `test_param`: metadata present and dense for the four parameters, no metadata
  for numeric parameters, NULL for unknown names, NULL for out-of-range values.
- `test_param`: the seven sensor-hardware tables of §13.3 resolve, their counts
  are 13/13/16/8/9/4/4, every slot equals the iNav spelling, the first and last
  names are pinned, and an unknown name still returns NULL.
- `test_console`: `get serialrx_provider` prints `Allowed values: CRSF, IBUS,
  SBUS`; the per-index names equal `portFunctionName()` / `portProviderName()`;
  a numeric `get` still prints only `Allowed range:`.
- `test_msp_fc`: byte-exact `MSP2_COMMON_SETTING_INFO` reply for
  `serialrx_provider` (PG 24, type 0, section 0, mode 0x40, min 0, max 2, three
  NUL-terminated names, value); write 2 then read back 2; write 3 and 255 are
  rejected with the stored value unchanged; the PG id/name/version of every
  registered group matches the iNav id table.

## 11. Configurator bootstrap parameter (r47)

The iNav Configurator 6.1 Configuration tab calls `getSetting("applied_defaults")`
during `publicScope.init` (`script.js:55318`) and does not resolve its promise
while `MSP2_COMMON_SETTING_INFO` reports the name as unknown. The parameter is
iNav's `PG_GENERAL_SETTINGS` member (`settings.yaml:1512-1519`,
`parameter_group_ids.h:109`):

| Name | Type | Min | Max | Default | Owning PG |
|---|---|---|---|---|---|
| `applied_defaults` | U8 | 0 | 99 | 0 | `PG_GENERAL_SETTINGS` 1019 |

It is appended to the end of `g_paramDefaults`, so `paramVersion()` stays 9 and
an existing stored blob remains a valid prefix: the older values load through
`storageLoad()` and the new entry keeps its compiled default. The registry entry
`{1019, "general_settings", "applied_defaults"}` makes
`pgRegistryFindByParam("applied_defaults")` return 1019; `MSP2_COMMON_PG_LIST`
therefore reports one more six-byte triple.

`MSP2_COMMON_SETTING_INFO` keeps the direct-mode U8 layout exactly: name NUL,
pgId 1019 (`0xFB 0x03`), type 0, section 0, mode 0, min 0, max 99, setting
index, two zero profile bytes, then the one-byte value. No enum names are
appended because the setting is `MODE_DIRECT`. `MSP2_COMMON_SETTING` reads the
value and `MSP2_COMMON_SET_SETTING` accepts 0..99 and rejects 100 without
changing storage; `test_msp_fc` pins all three replies.

## 12. Battery configuration parameters (r50)

Two iNav parameter groups are appended, as two contiguous runs, after
`applied_defaults`:

| Name | Type | Min | Max | Default | Owning PG |
|---|---|---|---|---|---|
| `vbat_meter_type` | U8 | 0 | 2 | 0 (NONE) | `PG_BATTERY_METERS_CONFIG` 45 |
| `vbat_scale` | U16 | 0 | 65535 | 0 | 45 |
| `current_meter_scale` | I32 | -10000 | 10000 | 0 | 45 |
| `current_meter_offset` | I32 | -32768 | 32767 | 0 | 45 |
| `current_meter_type` | U8 | 0 | 2 | 0 (NONE) | 45 |
| `bat_voltage_src` | U8 | 0 | 1 | 0 (RAW) | 45 |
| `bat_cells` | U8 | 0 | 12 | 0 (auto) | `PG_BATTERY_PROFILES` 11 |
| `vbat_cell_detect_voltage` | U16 | 100 | 500 | 425 | 11 |
| `vbat_max_cell_voltage` | U16 | 100 | 500 | 420 | 11 |
| `vbat_min_cell_voltage` | U16 | 100 | 500 | 330 | 11 |
| `vbat_warning_cell_voltage` | U16 | 100 | 500 | 350 | 11 |
| `battery_capacity` | U32 | 0 | 2147483647 | 0 | 11 |
| `battery_capacity_warning` | U32 | 0 | 2147483647 | 0 | 11 |
| `battery_capacity_critical` | U32 | 0 | 2147483647 | 0 | 11 |
| `battery_capacity_unit` | U8 | 0 | 1 | 0 (MAH) | 11 |

The names, ranges and defaults follow iNav 8.0.0
(`src/main/fc/settings.yaml:1141` and the surrounding battery-meter group); the PG ids are
`parameter_group_ids.h:30` and `:66`. `PARAM_DEF_U16` and `PARAM_DEF_U32` were
added to `paramDefaultType_t` and map onto the existing `PARAM_U16` /
`PARAM_U32` storage types, so the table stays the single owner of the values.

Both blocks sit inside the existing `PARAM_DEFAULTS_NO_MIXER` guard, like the
mixer table: the reduced console fixture keeps its pinned `get` listing, while
every firmware target and every full-table test target has all fifteen entries.
There is one battery profile; the second iNav group name does not imply profile
storage, and `MSP2_INAV_SELECT_BATTERY_PROFILE` (0x2018) maps every accepted
index to that profile (see `p1-msp-fc.md`).

### 12.1 Append and version compatibility

The entries are appended only; nothing above them moved. `paramVersion()`
therefore stays 9 and an older stored blob remains a valid prefix:
`storageLoad()` applies the compiled defaults, then overwrites the leading
entries the blob contains, so the fifteen new parameters keep their defaults
until something writes them. `PARAM_MAX_ENTRIES` and `STORAGE_MAX_PARAMS` were
raised from 160 to 176; the blob is 170 x 4 bytes, well inside
`STORAGE_BLOB_MAX`.

### 12.2 Registry

`pg_registry.c` keeps one entry per group in ascending id order, with id 11
before 13 and id 45 before 1003. A group's `paramPrefix` field may now list
several comma-separated prefixes because these settings share no common name
prefix (`vbat_scale` versus `current_meter_*`). A single prefix is a one-token
list, so every earlier entry behaves unchanged. `pgRegistryFindByParam()`,
`pgRegistrySize()` and `pgRegistryParamRange()` understand the list, and
`pgRegistryParamRange()` still refuses a group whose matched parameters are not
one contiguous run. Both battery runs are contiguous, so both groups appear in
`MSP2_COMMON_PG_LIST` with their exact spans (six and nine settings), and
`MSP2_COMMON_SETTING_INFO` reports the battery group ids and the U8/U16/U32
wire types.

The measurement path is deliberately untouched: the board has no voltage or
current sensor, so `MSP_ANALOG` and `MSP2_INAV_ANALOG` keep reporting zero and
no value is fabricated from these parameters.

## 13. Sensor hardware parameters (r52)

The Configurator's Sensors page requests seven settings that did not exist, so
`MSP2_COMMON_SETTING_INFO` answered them with error frames. One contiguous
block is appended after `battery_capacity_unit`:

| Name | Type | Min | Max | Default | Meaning |
|---|---|---|---|---|---|
| `acc_hardware` | U8 | 0 | 255 | 1 | `ACC_AUTODETECT`; 0 none, 2 MPU6000, 3 MPU6500, 4 MPU9250, 11 MPU6050 |
| `baro_hardware` | U8 | 0 | 255 | 1 | `BARO_AUTODETECT`; 0 none, 2 BMP180/BMP085 |
| `mag_hardware` | U8 | 0 | 255 | 1 | `MAG_AUTODETECT`; 0 none, 2 HMC5883, 7 QMC5883 |
| `pitot_hardware` | U8 | 0 | 255 | 6 | `PITOT_MSP`; 0 none, 1 autodetect |
| `rangefinder_hardware` | U8 | 0 | 255 | 0 | none; no rangefinder driver exists |
| `opflow_hardware` | U8 | 0 | 255 | 0 | none; no optical-flow driver exists |
| `i2c_speed` | U8 | 0 | 3 | 0 | `I2CSpeed` index: 0 = 400 kHz, 1 = 800 kHz, 2 = 100 kHz, 3 = 200 kHz |

The id values and defaults follow iNav 8.0.0
(`src/main/sensors/acceleration.h:71-82`, `barometer.h:52-60`,
`compass.h:59-70`, `pitotmeter.h:40-46`); the I2C index is iNav's deliberately
"weird mapping to keep config compatible" (`src/main/drivers/bus_i2c.h:31-34`),
so the stored value is the index and `halI2cSetSpeed()` receives the mapped Hz
at bus init. The supported set is defined once in
`main/sensors/sensor_bus.h`; `MSP_SET_SENSOR_CONFIG` validation and the
bus selection both use those predicates.

The block is inside the existing `PARAM_DEFAULTS_NO_MIXER` guard, like the
battery block. The reduced console fixture therefore keeps its pinned `get`
listing, while every firmware and full-table test target has all seven entries.

### 13.1 Append and version compatibility

The entries are appended only; nothing above them moved and the block is
contiguous. `paramVersion()` stays 9, so an older stored blob remains a valid
prefix: `storageLoad()` applies the compiled defaults and then overwrites the
leading entries the blob contains. `PARAM_MAX_ENTRIES` and
`STORAGE_MAX_PARAMS` were raised from 176 to 177; the blob is 177 x 4 bytes,
well inside `STORAGE_BLOB_MAX`.

### 13.2 Registry

The block is one local group, `{2003, 1, "sensor_hardware", ...}`, whose
`paramPrefix` list names the seven parameters exactly. Local ids are required
here: iNav's `PG_ACCELEROMETER_CONFIG` 35 and `PG_COMPASS_CONFIG` 40 already own
`accel_*` and `mag_*` parameters earlier in the table, so registering
`acc_hardware`/`mag_hardware` under those ids would give each group a second,
non-adjacent run and `pgRegistryParamRange()` would refuse to advertise it.
Group 40's prefix is the contiguous tail run `magzero_,maggain_`; it no longer
claims `mag_hardware`, which resolves to 2003 by exact name. The six raw MAG
rows resolve to 40, the group spans six adjacent setting indexes (12 bytes of
I16 records), and `MSP2_COMMON_PG_LIST` reports the span. `test_msp_fc` and
`test_pg` pin both the single-group resolution and the contiguous range.

### 13.3 Enum lookup metadata (r59)

Each of the seven parameters carries a `paramEnum_t` table bound by name in
`main/config/param.c`; the stored type, bounds and default are unchanged, so the
blob layout and `paramVersion()` 9 stay as §13.1 describes. Value N is named by
index N, the same shape as iNav's `tables:` entries in
`fc/settings.yaml:6-22`:

| Parameter | Count | Values (index = stored value) |
|---|---|---|
| `acc_hardware` | 13 | `NONE`, `AUTO`, `MPU6000`, `MPU6500`, `MPU9250`, `BMI160`, `ICM20689`, `BMI088`, `ICM42605`, `BMI270`, `LSM6DXX`, `MPU6050`, `FAKE` |
| `baro_hardware` | 13 | `NONE`, `AUTO`, `BMP085`, `MS5611`, `BMP280`, `MS5607`, `LPS25H`, `SPL06`, `BMP388`, `DPS310`, `B2SMPB`, `MSP`, `FAKE` |
| `mag_hardware` | 16 | `NONE`, `AUTO`, `HMC5883`, `AK8975`, `MAG3110`, `AK8963`, `IST8310`, `QMC5883`, `MPU9250`, `IST8308`, `LIS3MDL`, `MSP`, `RM3100`, `VCM5883`, `MLX90393`, `FAKE` |
| `pitot_hardware` | 8 | `NONE`, `AUTO`, `MS4525`, `ADC`, `VIRTUAL`, `FAKE`, `MSP`, `DLVR-L10D` |
| `rangefinder_hardware` | 9 | `NONE`, `SRF10`, `VL53L0X`, `MSP`, `BENEWAKE`, `VL53L1X`, `US42`, `TOF10120_I2C`, `FAKE` |
| `opflow_hardware` | 4 | `NONE`, `CXOF`, `MSP`, `FAKE` |
| `i2c_speed` | 4 | `400KHZ`, `800KHZ`, `100KHZ`, `200KHZ` |

The spellings are iNav's verbatim, including `AUTO` (the `ACC_AUTODETECT`-style
enum members are rendered as `AUTO` by the yaml table) and `DLVR-L10D`. The
`i2c_speed` order is iNav's `I2CSpeed` index, not ascending frequency
(`drivers/bus_i2c.h:31-34`); the stored value is that index.

Consequences, all from the existing surfaces:

- `MSP2_COMMON_SETTING_INFO` now reports `MODE_LOOKUP` (0x40), min 0, max
  `count - 1`, followed by the NUL-terminated names and then the raw value, so
  the Configurator Sensors page shows names instead of numbers.
- `get <name>` prints `Allowed values:` with the names; a numeric parameter
  keeps `Allowed range:` (§10.2).
- `MSP2_COMMON_SET_SETTING` rejects a value outside `0..count-1`.
- `paramSet()` still clamps the wider stored window exactly as before; the
  driver-support predicates in `main/sensors/sensor_bus.h` remain the authority
  for which ids this firmware can actually run, so a valid-but-unsupported id
  such as `ACC_FAKE` is still refused by `MSP_SET_SENSOR_CONFIG`.

The tables and their bindings sit inside `#ifndef PARAM_DEFAULTS_NO_MIXER`,
matching the parameter block itself. The reduced console fixture therefore has
neither the parameters nor the bindings, and `paramInit()` still succeeds there;
the full-table targets get both and are covered by the tests in §10.5.

## 14. Receiver-page parameters (r60)

The Configurator's Receiver tab reads and writes three iNav command families
that had no local store: RSSI channel, the channel map and the failsafe
configuration. One contiguous block is appended after `i2c_speed`:

| Name | Type | Min | Max | Default | Owning PG |
|---|---|---|---|---|---|
| `rssi_channel` | U8 | 0 | 18 | 0 (disabled) | `rx_display` 2011 |
| `rx_map_0` | U8 | 0 | 3 | 0 | 2011 |
| `rx_map_1` | U8 | 0 | 3 | 1 | 2011 |
| `rx_map_2` | U8 | 0 | 3 | 2 | 2011 |
| `rx_map_3` | U8 | 0 | 3 | 3 | 2011 |
| `failsafe_throttle` | U16 | 1000 | 2000 | 1000 | 2011 |

`rssi_channel` is iNav's `RX_CONFIG` member (`settings.yaml:634-638`,
`rx/rx.h:88`, 0 = disabled, maximum `MAX_SUPPORTED_RC_CHANNEL_COUNT` = 18).
`rx_map_N` is `RX_CONFIG.rcmap`; `MAX_MAPPABLE_RX_INPUTS` is 4 (`rx/rx.h:97`),
byte N selects the input mapped to output channel N, each value is 0..3, and
`{0,1,3,2}` is iNav's AETR default (`rx/rx.c:128,173`; the live owner is now
`rxInputConfig.channelMap`, see §17). `failsafe_throttle` is the battery-profile value with
`PWM_RANGE_MIN..PWM_RANGE_MAX` (`settings.yaml:1050-1057`); it is stored here
because the existing failsafe parameters cover the rest of the 20-byte
`MSP_FAILSAFE_CONFIG` frame (`fc_msp.c:1031-1045`). See `p1-msp-fc.md` for the
command handlers 50/51, 64/65 and 75/76.

### 14.1 Append and version compatibility

The six entries are appended only; nothing above them moved and the block is
contiguous after `i2c_speed`. `PARAM_MAX_ENTRIES` and `STORAGE_MAX_PARAMS` were
raised from 177 to 183, so the blob is `183 * 4` bytes plus the r56 logic block
(storage version 11). The block sits inside the existing
`PARAM_DEFAULTS_NO_MIXER` guard like the battery and sensor blocks, so the
reduced console fixture keeps its pinned `get` listing while every firmware and
full-table test target sees all 183 entries.

### 14.2 Registry

The block is one local group, `{2011, 1, "rx_display", ...}`, whose
`paramPrefix` list names all six parameters. A local id is required because
iNav splits these names across `PG_RX_CONFIG` 24 (rssi_channel, rcmap) and the
battery profile (`failsafe_throttle`), and this firmware stores them as one
appended run; registering them under 24 would give that group a second,
non-adjacent run.

`failsafe_throttle` starts with `failsafe_`, so `pgRegistryFindByParam()` now
resolves ownership by the longest matching prefix token rather than the first
group. Because `failsafe_throttle` is also a prefix of
`failsafe_throttle_low_delay`, PG 1's `paramPrefix` was narrowed from
`failsafe_` to the exact names of its twelve settings; the longest-token rule
then keeps all twelve in PG 1 and gives only `failsafe_throttle` to 2011.
`pgRegistrySize()` and `pgRegistryParamRange()` use the same ownership
resolution, so both groups advertise one contiguous span and no range covers a
foreign setting. `MSP2_COMMON_PG_LIST` reports one more six-byte triple (20 of
23 groups own parameters) and `MSP2_COMMON_SETTING_INFO` reports PG 2011 for
the six new names.

### 14.3 Tests

- `test_msp_fc` pins the default 1-byte RSSI reply, 4-byte map reply
  `00 01 02 03` and 20-byte failsafe reply, the accept/reject paths of 51/65/76,
  and that a rejected request leaves every affected parameter unchanged.
- `test_param` and `test_param_defaults` pin the count 183, the new U8/U16
  types and the defaults above.
- `test_storage` pins version 11 save, version-10 load with the new parameters
  defaulted, version-9 prefix load, and the 183-entry round trip.
- `test_msp_fc.test_rx_display_group_registered` pins group 2011, its
  contiguous six-index span and the narrowed PG 1 span.

## 15. M5 dynamic gyro notch parameters (r63)

Five iNav 8.0.0 filter settings are appended after `failsafe_throttle`, inside
the existing `PARAM_DEFAULTS_NO_MIXER` guard:

| Name | Type | Min | Max | Default | Unit | Owning PG |
|---|---|---|---|---|---|---|
| `dynamic_gyro_notch_enabled` | U8 | 0 | 1 | 1 | `-` | `gyro_analysis` 2012 |
| `dynamic_gyro_notch_q` | U16 | 1 | 1000 | 120 | `-` (Q * 100) | 2012 |
| `dynamic_gyro_notch_min_hz` | U16 | 30 | 250 | 50 | `Hz` | 2012 |
| `dynamic_gyro_notch_mode` | U8 lookup | 0 | 7 | 0 (`2D`) | `-` | 2012 |
| `dynamic_gyro_notch_3d_q` | U16 | 1 | 1000 | 200 | `-` (Q * 100) | 2012 |

The names, defaults and bounds are iNav's
(`src/main/fc/settings.yaml:282-314`); the mode lookup uses the verbatim
`dynamic_gyro_notch_mode` table (`settings.yaml:184-186`): `2D`, `3D_R`, `3D_P`,
`3D_Y`, `3D_RP`, `3D_RY`, `3D_PY`, `3D`. iNav derives the analysis maximum
frequency and the peak count, so there is no `dynamic_gyro_notch_max_hz`
setting; the runtime binds `maxHz` to `GYRO_ANALYSIS_MAX_HZ` and `peakCount`
to `GYRO_NOTCH_PEAK_COUNT`. The secondary 3D notch is not implemented yet, so
`dynamic_gyro_notch_mode` only sets the reserved `is3d` flag and
`dynamic_gyro_notch_3d_q` is stored for iNav/Configurator parity.

### 15.1 Append and version compatibility

> Superseded by §16: the r65b scalars bring the table to 191 entries,
> `paramVersion()` to 10 and storage to version 12.

The table then had 188 entries and `PARAM_MAX_ENTRIES` / `STORAGE_MAX_PARAMS`
are 188. `paramVersion()` stays 9 because only compiled defaults were
appended. Storage layout version is 12 (188 parameter values plus the logic
block). Version 11 (183 values plus the block), version 10 (177 values plus
the block) and version 9 (parameters only) still load; the five new entries
keep their compiled defaults from an older blob. `test_storage` pins the v11
legacy path as well as the v12 round trip.

The M5 core clamps `notchQ` to 100..1000 (`m5-gyro-analysis.md` §3.1). The
stored range stays iNav's 1..1000; values below 100 are clamped by the module
and counted as errors rather than rejected by the parameter layer.

### 15.2 Registry

The block is one local group, `{2012, 1, "gyro_analysis", ...}`, whose
`paramPrefix` list names all five parameters. iNav owns these settings in
`PG_GYRO_CONFIG` 10, but the parameters are appended after the receiver block;
adding them to group 10 would split its `gyro_bias_*` run and
`pgRegistryParamRange()` refuses a split group. All five names resolve to
2012, the group spans five adjacent indexes, and `MSP2_COMMON_PG_LIST` reports
one more triple (21 of 24 groups own parameters).

### 15.3 Tests

- `test_param` pins the five types, defaults, clamps and the mode lookup table,
  and that `paramChangeCount()` advances on `paramSet()` / `paramDefaults()`.
- `test_param_defaults` pins the default table.
- `test_storage` pins the v12 round trip and v11/v10/v9 legacy loads.
- `test_attitude` pins the default-ON path, the disabled bit-exact bypass,
  three-tone attenuation through `attitudeUpdate()` and a retune without an
  attitude discontinuity.

## 16. LED strip scalars (r65b)

Three scalars were appended after the gyro-analysis block and before the
closing mixer guard, so `paramVersion()` becomes 10:

| Parameter | Type | Default | Range | Source |
|---|---|---|---|---|
| `feature_led_strip` | U8 | 1 | 0..1 | project extension replacing iNav `featureConfig` bit 16 (`FEATURE_LED_STRIP`, `src/main/fc/config.h:54`) |
| `ledstrip_length` | U8 | 1 | 1..128 | project extension (Betaflight-compatible name); iNav 8.0.0 keeps the length compile-time at `LED_MAX_STRIP_LENGTH` |
| `ledstrip_visual_beeper` | U8 | 0 | 0..1 | iNav 8.0.0 has no such setting; it registers the PG (`src/main/io/ledstrip.c:76`) but exposes no `ledstrip_*` setting in `settings.yaml` |

Governing rule for the two `project extension` rows. A `CUSTOM` public surface
needs a `D<n>` decision or an `AGENTS.md` line (`README.md` §0 of this
directory). Neither `feature_led_strip` nor `ledstrip_length` has one:

- `ledstrip_length` — **`UNRESOLVED`**: no `D<n>` row in
  `docs/fc/03-interface-and-acceptance.md` §4 and no `AGENTS.md` line covers a
  runtime strip length. `main/led/led_config.h:77` and
  `main/config/param_defaults.c:239-256` present it as a read-only mirror of the
  LED block, which is a project binding, not a decision record.
- `feature_led_strip` — **`UNRESOLVED`** for the same reason: replacing an iNav
  `featureConfig` bit with a scalar is `CUSTOM`, and the choice has no recorded
  decision. It is not accepted merely because the code ships it.

Both facts stay as they are; the missing record is the open item, not the
behaviour.

### 16.1 Append and version compatibility

The table now has 191 entries; `PARAM_MAX_ENTRIES` is 192 and
`STORAGE_MAX_PARAMS` is 192. The three entries are appended only. Storage
layout version 12 carries 191 values plus the logic block plus the 750-byte LED
block (see `c2-storage.md` §11); versions 11 (188 values plus logic), 10 (177
values plus logic) and 9 (parameters only) still load, and the LED block resets
to its compiled defaults for those older blobs. `test_param`,
`test_param_defaults` and `test_port_config_*` pin the 191 count;
`test_storage` pins the version-12 LED round trip and the older layouts.

The 128 `ledConfig_t` records, 16 HSV colours, six mode-colour rows and nine
special-colour indexes are **not** C1 entries. They are one C2 block owned by
`main/led/led_config.c`, because a 40-bit record has no C1 type and 325
individual entries would make the table unreadable. `ledstrip_visual_beeper`
appears both as a C1 scalar and as the last byte of the LED block; the C1 value
is the runtime source of truth and the block byte mirrors it on save/load.

### 16.2 Registry

Group 27 (`PG_LED_STRIP_CONFIG`, iNav `parameter_group_ids.h:46`) owns the
three names through the prefix list `ledstrip_,feature_led_strip`. The
status-LED group 2004 keeps `led_enable` and `led_brightness`; it is an
invented local group and has no `D<n>` decision or `AGENTS.md` line, so it is
`UNRESOLVED` under the same rule (`README.md` §0). Because
`feature_led_strip` joins group 27, 22 of the 25 registered groups own
parameters and `MSP2_COMMON_PG_LIST` is 132 bytes.

### 16.3 Tests

- `test_msp_fc` exercises colour/config/mode-colour reads and writes at lengths
  1, 8 and 128, the legacy-vs-EX encodings, invalid indexes and payload sizes,
  the feature bit, and the strip re-init on a length change.
- `test_storage` round-trips the LED block, rejects a truncated block, and
  checks that a version-11 blob loads LED defaults.
- `test_param` / `test_param_defaults` pin the three defaults, ranges and the
  191-entry count.

## 17. Recent table changes

- `rx_map_0..3` are removed from the table. `rxInputConfig.channelMap`
  (PG 44, 1-based, `RX_MAP_COUNT` 8) is the only RX-map owner; MSP
  `MSP_SET_RX_MAP` and CLI `map` convert with ±1 on the first four channels.
  There is no value migration: a pre-change blob is rejected by the storage
  validity rule (`c2-storage.md` §4).
- `safehome_usage_mode` defaults to RTH (1).
- Select tables exist for `nav_user_control_mode`, `nav_mc_althold_throttle`,
  `nav_rth_trackback_mode`, `safehome_usage_mode`, `nav_overrides_motor_stop`,
  `nav_fw_wp_turn_smoothing`, `nav_wp_mission_restart`; seven bools use
  the OFF/ON table.
- The table holds 387 rows (`paramCount()`), which is the row count the storage
  loader requires for a version-39 blob (`PARAM_TABLE_VERSION` is 18).
- `motor_poles` is appended at the table tail (row 385; iNav index 1132 in
  `main/config/param_inav_index.c`; PG group 2037 `motor_params` in
  `main/config/pg_registry.c`): `PARAM_DEF_U8`, default `14`, range `4..255`,
  unit `-`. Its single owner is `main/fc/legacy_config.c` (`bindThrottleParams()`
  binds it; `legacyMotorPoles()` returns the bound value or `14` when binding
  fails or the value is below 4); `main/sensors/esc_sensor.c` reads it through
  the weak getter. iNav reference: `fc/settings.yaml:1000-1005`
  (`motorConfig_t.motorPoleCount`). `paramSet()` clamps (3 -> 4, 256 -> 255)
  while the MSP setting write rejects out-of-range requests before calling it.
- `servo_protocol` is appended at the table tail after `motor_poles` (row 386;
  iNav index 1133 in `main/config/param_inav_index.c`; PG group 2038
  `servo_protocol_config` in `main/config/pg_registry.c`): `PARAM_DEF_U8`,
  default `PWM` (0), values `PWM` (0), `SBUS` (1), `SBUS_PWM` (2), range `0..2`,
  unit `-`. iNav reference: `fc/settings.yaml:37-38,1455-1459` and
  `drivers/pwm_mapping.h:51-54`. `paramSet()` clamps to `0..2`; CLI and MSP
  enum lookup use the canonical iNav names.
- `report_cell_voltage` is appended at the table tail after `servo_protocol`
  (row 387; iNav index 1134 in `main/config/param_inav_index.c`; PG group 2039
  `telemetry_report_cell_voltage` in `main/config/pg_registry.c`):
  `PARAM_DEF_U8`, default `0` (OFF), range `0..1`, unit `-`. It mirrors iNav
  `PG_TELEMETRY_CONFIG.report_cell_voltage`
  (`tools/reference/inav/src/main/fc/settings.yaml:3251-3254`,
  `tools/reference/inav/src/main/telemetry/telemetry.h:56`, default OFF); the
  Ex Telemetry responder reads it through `paramGet()` on each value message.
  The storage container version is 39; no migration is provided.
