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
    PARAM_Q15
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

#define PARAM_CHANNEL_MIN 1
#define PARAM_CHANNEL_MAX 16

bool paramInit(void);
bool paramGet(const char *name, int32_t *out);
bool paramSet(const char *name, int32_t in, int32_t *applied);
bool paramDefaults(void);
int  paramCount(void);
const paramDef_t *paramAt(int index);
uint16_t paramVersion(void);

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
