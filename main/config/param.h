/*
 * C1 parameter table: typed tunables with bounds, defaults and units.
 * Contract: docs/fc/components/c1-param-table.md section 3.
 *
 * Contract extension: PARAM_Q15 is appended because the L-1 defaults table
 * (param_defaults.h) stores att_accel_lpf as Q15. Its stored range is
 * -32768..32767.
 *
 * Storage is static; no allocation and no platform dependency.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    PARAM_U8,
    PARAM_U16,
    PARAM_U32,
    PARAM_I32,
    PARAM_Q16,
    PARAM_BOOL,
    PARAM_Q15,
    /* Signed 16-bit integer stored in the existing 4-byte slot.  Used by the
     * raw magnetometer zero/gain parameters; not a new user configuration
     * mechanism. */
    PARAM_I16
} paramType_t;

/*
 * Lookup metadata for an enum-valued parameter, i.e. iNav's MODE_LOOKUP
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/settings.h:43-45).  Value N is named by values[N], so
 * the valid range is 0..count-1 and min/max are derived instead of stored; this
 * is exactly how iNav's settings.yaml `tables:` and settingGetMin()/GetMax()
 * work (settings.c:262-275).  The names are local because the value sets are
 * local; see docs/fc/components/c1-param-table.md section 10.
 */
typedef struct {
    const char *const *values; /* value N -> name */
    uint16_t           count;  /* number of valid values; 0 = no lookup */
} paramEnum_t;

typedef struct {
    const char *name;
    paramType_t type;
    void       *value;
    int32_t     min;
    int32_t     max;
    int32_t     defaultValue;
    const char *unit;
    const paramEnum_t *enumTable; /* NULL for a numeric (MODE_DIRECT) value */
} paramDef_t;

#define PARAM_CHANNEL_MIN 1
#define PARAM_CHANNEL_MAX 16

bool paramInit(void);
bool paramGet(const char *name, int32_t *out);

/*
 * Point a parameter at a module-owned typed field.  The current stored value is
 * copied into the field, then later paramSet/paramDefaults/paramSetFromStorage
 * writes go directly to that field.  The field width must match the declared
 * parameter type (U8/U16/U32/I32/BOOL/Q16); callers must not bind PARAM_Q15 or
 * PARAM_I16 to an int16_t because the runtime slot is 32-bit.  Returns false
 * for an unknown name, a NULL field, or an already-bound parameter.
 */
bool paramBind(const char *name, void *field);
bool paramSet(const char *name, int32_t in, int32_t *applied);

/*
 * Optional runtime write guard.  Runs after parameter validation and before
 * storing a value in paramSet()/paramSetChecked(); storage restores and the
 * U32 bitfield path bypass it.  Armed mapping-affecting writes are rejected.
 */
typedef bool (*paramRuntimeGuard_t)(const char *name, int32_t in,
                                    const char **reason);
void paramSetRuntimeGuard(paramRuntimeGuard_t guard);

/*
 * Store a uint32 bitfield verbatim.  The signed CLI/MSP path clamps a U32
 * value to its declared [min,max] range, which cannot represent bit 31; a
 * bitfield parameter such as feature_mask needs the full 32-bit pattern.
 * Only accepts a PARAM_U32 entry.
 */
bool paramSetU32Bits(const char *name, uint32_t value);

/*
 * Existence + cross-field validation.  Range clamping stays in paramSet().
 * Returns false for an unknown name or a violated per-parameter rule; `reason`
 * is then a static string (NULL when the name is simply unknown).
 */
bool paramSetChecked(const char *name, int32_t in, int32_t *applied,
                     const char **reason);

/*
 * storage.c writes persisted values through this entry point so the C2 layer
 * never depends on the CLI/MSP deprecation policy.  Clamping is unchanged and
 * the paramSetChecked() rules are bypassed, so restore order cannot be rejected.
 */
bool paramSetFromStorage(const char *name, int32_t value);

/*
 * True when the name is a frozen legacy mirror that later TODOs replace with a
 * PG-owned value (mix_*, pid_*, mode_activation_*, battery/current-meter
 * groups).  The list is empty in this stage, so every name is writable.
 */
bool paramIsDeprecated(const char *name);
bool paramDefaults(void);
int  paramCount(void);
int  paramCapacity(void);
const paramDef_t *paramAt(int index);
uint16_t paramVersion(void);

/* Monotonic count of value writes (paramSet/paramDefaults).  Owners that cache
 * parameter values compare it to detect a runtime configuration change. */
uint32_t paramChangeCount(void);

/* Bumped by paramInit(); binding owners re-bind when the table was rebuilt. */
uint32_t paramTableGeneration(void);

#if defined(TEST_MODE)
/* Host-test instrumentation: number of linear findIndex() scans since the
 * last reset, including scans made by paramGet/paramSet. */
uint32_t paramFindIndexCount(void);
void paramFindIndexReset(void);
#endif

/*
 * Resolve a configured 1-based RC channel.  `value` is returned when it lies
 * inside 1..PARAM_CHANNEL_MAX, otherwise `fallback`.
 */
uint8_t paramChannelResolve(int32_t value, uint8_t fallback);

/*
 * Read a 1-based RC channel parameter.  An available value outside
 * 1..PARAM_CHANNEL_MAX falls back to the entry default and is logged once per
 * parameter.  A missing parameter (or an uninitialised table) leaves `*out` at
 * `fallback` and returns false.
 */
bool paramGetChannel(const char *name, uint8_t fallback, uint8_t *out);

/*
 * Lookup metadata for `name`.  Returns NULL when the name is unknown, when the
 * table is not initialised, or when the entry has no enum table.
 */
const paramEnum_t *paramEnumByName(const char *name);

/*
 * Name of `value` in `enums`.  Returns NULL for a NULL/empty table or for a
 * value outside 0..count-1; an unnamed slot also returns NULL.
 */
const char *paramEnumValueName(const paramEnum_t *enums, int32_t value);
