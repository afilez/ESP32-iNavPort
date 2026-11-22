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

/*
 * iNav 8.0 rxConfig_t defaults.  min_check/max_check are the RC command
 * thresholds (fc/settings.yaml:675-687); rx_min_usec/rx_max_usec are the
 * pulse-validity window (fc/settings.yaml:757-766).  Kept here so the table
 * and the receiver fallback cannot drift apart.
 */
#define PARAM_MIN_CHECK_DEFAULT_US     1100
#define PARAM_MAX_CHECK_DEFAULT_US     1900
#define PARAM_RX_MIN_USEC_DEFAULT_US   885
#define PARAM_RX_MAX_USEC_DEFAULT_US   2115

extern const paramDefault_t g_paramDefaults[];
extern const int g_paramDefaultCount;
