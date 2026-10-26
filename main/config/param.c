/*
 * C1 parameter table implementation. Defaults are owned by param_defaults.c;
 * this file owns the live storage and maps defaults onto it.
 */
#include "param.h"
#include "param_defaults.h"

#include <stddef.h>

#define PARAM_MAX_ENTRIES 160
#define PARAM_TABLE_VERSION 9u

/*
 * The table itself is the authority on stored bounds; the logger is optional so
 * the reduced link targets that compile param.c without fc_log.c still resolve.
 */
extern void fcLogPrintf(const char *fmt, ...) __attribute__((weak));

typedef union {
    uint8_t u8;
    uint16_t u16;
    uint32_t u32;
    int32_t i32;
    bool b;
} paramStorage_t;

static paramStorage_t s_storage[PARAM_MAX_ENTRIES];
static paramDef_t s_table[PARAM_MAX_ENTRIES];
static bool s_channelFallbackLogged[PARAM_MAX_ENTRIES];
static int s_count;
static bool s_initialized;

static char lowerAscii(char c)
{
    if (c >= 'A' && c <= 'Z') {
        return (char)(c - 'A' + 'a');
    }
    return c;
}

static bool nameEquals(const char *a, const char *b)
{
    while (*a != '\0' && *b != '\0') {
        if (lowerAscii(*a) != lowerAscii(*b)) {
            return false;
        }
        ++a;
        ++b;
    }
    return *a == '\0' && *b == '\0';
}

static bool mapDefaultType(paramDefaultType_t in, paramType_t *out)
{
    switch (in) {
    case PARAM_DEF_I32:
        *out = PARAM_I32;
        return true;
    case PARAM_DEF_Q16:
        *out = PARAM_Q16;
        return true;
    case PARAM_DEF_Q15:
        *out = PARAM_Q15;
        return true;
    case PARAM_DEF_U8:
        *out = PARAM_U8;
        return true;
    default:
        return false;
    }
}

static void *valuePointer(paramStorage_t *slot, paramType_t type)
{
    switch (type) {
    case PARAM_U8:
        return &slot->u8;
    case PARAM_U16:
        return &slot->u16;
    case PARAM_U32:
        return &slot->u32;
    case PARAM_BOOL:
        return &slot->b;
    case PARAM_I32:
    case PARAM_Q16:
    case PARAM_Q15:
    default:
        return &slot->i32;
    }
}

static int32_t clampInt32(int32_t v, int32_t lo, int32_t hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

static int32_t clampForEntry(const paramDef_t *p, int32_t in)
{
    int32_t v = in;

    if (v < p->min) {
        v = p->min;
    }
    if (v > p->max) {
        v = p->max;
    }

    switch (p->type) {
    case PARAM_U8:
        return clampInt32(v, 0, UINT8_MAX);
    case PARAM_U16:
        return clampInt32(v, 0, (int32_t)UINT16_MAX);
    case PARAM_U32:
        return v < 0 ? 0 : v;
    case PARAM_Q15:
        return clampInt32(v, INT16_MIN, INT16_MAX);
    case PARAM_BOOL:
        return clampInt32(v, 0, 1);
    case PARAM_I32:
    case PARAM_Q16:
    default:
        return v;
    }
}

static void storeValue(int index, int32_t v)
{
    switch (s_table[index].type) {
    case PARAM_U8:
        s_storage[index].u8 = (uint8_t)v;
        break;
    case PARAM_U16:
        s_storage[index].u16 = (uint16_t)v;
        break;
    case PARAM_U32:
        s_storage[index].u32 = (uint32_t)v;
        break;
    case PARAM_BOOL:
        s_storage[index].b = (v != 0);
        break;
    case PARAM_I32:
    case PARAM_Q16:
    case PARAM_Q15:
    default:
        s_storage[index].i32 = v;
        break;
    }
}

static int32_t loadValue(int index)
{
    switch (s_table[index].type) {
    case PARAM_U8:
        return (int32_t)s_storage[index].u8;
    case PARAM_U16:
        return (int32_t)s_storage[index].u16;
    case PARAM_U32:
        return (int32_t)s_storage[index].u32;
    case PARAM_BOOL:
        return s_storage[index].b ? 1 : 0;
    case PARAM_I32:
    case PARAM_Q16:
    case PARAM_Q15:
    default:
        return s_storage[index].i32;
    }
}

static int findIndex(const char *name)
{
    for (int i = 0; i < s_count; ++i) {
        if (nameEquals(s_table[i].name, name)) {
            return i;
        }
    }
    return -1;
}

bool paramInit(void)
{
    paramType_t types[PARAM_MAX_ENTRIES];

    s_count = 0;
    s_initialized = false;
    for (int i = 0; i < PARAM_MAX_ENTRIES; ++i) {
        s_channelFallbackLogged[i] = false;
    }

    if (g_paramDefaultCount < 0 || g_paramDefaultCount > PARAM_MAX_ENTRIES) {
        return false;
    }

    for (int i = 0; i < g_paramDefaultCount; ++i) {
        const paramDefault_t *d = &g_paramDefaults[i];

        if (d->name == NULL || d->name[0] == '\0') {
            return false;
        }
        if (!mapDefaultType(d->type, &types[i])) {
            return false;
        }
        for (int j = 0; j < i; ++j) {
            if (nameEquals(g_paramDefaults[j].name, d->name)) {
                return false;
            }
        }
    }

    for (int i = 0; i < g_paramDefaultCount; ++i) {
        const paramDefault_t *d = &g_paramDefaults[i];

        s_table[i].name = d->name;
        s_table[i].type = types[i];
        s_table[i].value = valuePointer(&s_storage[i], types[i]);
        s_table[i].min = d->min;
        s_table[i].max = d->max;
        s_table[i].defaultValue = d->defaultValue;
        s_table[i].unit = d->unit;
        storeValue(i, clampForEntry(&s_table[i], d->defaultValue));
    }

    s_count = g_paramDefaultCount;
    s_initialized = true;
    return true;
}

bool paramGet(const char *name, int32_t *out)
{
    if (!s_initialized || name == NULL) {
        return false;
    }

    int index = findIndex(name);
    if (index < 0) {
        return false;
    }

    if (out != NULL) {
        *out = loadValue(index);
    }
    return true;
}

bool paramSet(const char *name, int32_t in, int32_t *applied)
{
    if (!s_initialized || name == NULL) {
        return false;
    }

    int index = findIndex(name);
    if (index < 0) {
        return false;
    }

    int32_t v = clampForEntry(&s_table[index], in);
    storeValue(index, v);

    if (applied != NULL) {
        *applied = v;
    }
    return true;
}

bool paramDefaults(void)
{
    if (!s_initialized) {
        return false;
    }

    for (int i = 0; i < s_count; ++i) {
        storeValue(i, clampForEntry(&s_table[i], s_table[i].defaultValue));
    }
    return true;
}

int paramCount(void)
{
    return s_initialized ? s_count : 0;
}

const paramDef_t *paramAt(int index)
{
    if (!s_initialized || index < 0 || index >= s_count) {
        return NULL;
    }
    return &s_table[index];
}

uint16_t paramVersion(void)
{
    return PARAM_TABLE_VERSION;
}

uint8_t paramChannelResolve(int32_t value, uint8_t fallback)
{
    if (value < PARAM_CHANNEL_MIN || value > PARAM_CHANNEL_MAX) {
        return fallback;
    }
    return (uint8_t)value;
}

bool paramGetChannel(const char *name, uint8_t fallback, uint8_t *out)
{
    int index;
    int32_t value;
    uint8_t resolved;

    if (out != NULL) {
        *out = fallback;
    }
    if (!s_initialized || name == NULL) {
        return false;
    }

    index = findIndex(name);
    if (index < 0) {
        return false;
    }

    value = loadValue(index);
    resolved = paramChannelResolve(value,
                                   (uint8_t)s_table[index].defaultValue);
    if (resolved != (uint8_t)value && !s_channelFallbackLogged[index]) {
        s_channelFallbackLogged[index] = true;
        if (fcLogPrintf != NULL) {
            fcLogPrintf("param: %s=%ld out of range, using %u\n", name,
                        (long)value, (unsigned)resolved);
        }
    }
    if (out != NULL) {
        *out = resolved;
    }
    return true;
}
