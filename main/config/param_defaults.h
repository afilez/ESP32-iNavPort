/*
 * Parameter defaults, data only. C1 consumes this table; this header does not
 * implement storage, lookup or clamping.
 */
#pragma once

#include <stdint.h>

typedef enum {
    PARAM_DEF_I32,
    PARAM_DEF_Q16,
    PARAM_DEF_Q15,
    PARAM_DEF_U8,
    PARAM_DEF_U16,
    PARAM_DEF_U32,
    PARAM_DEF_I16
} paramDefaultType_t;

typedef struct {
    const char *name;
    paramDefaultType_t type;
    int32_t defaultValue;
    int32_t min;
    int32_t max;
    const char *unit;
} paramDefault_t;

extern const paramDefault_t g_paramDefaults[];
extern const int g_paramDefaultCount;
