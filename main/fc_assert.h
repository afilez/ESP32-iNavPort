/*
 * Assertion macro with a file/line report. The condition must not have side
 * effects: it is removed entirely in release builds.
 */
#pragma once

#include "fc_log.h"

#ifndef FC_ASSERT_ENABLED
#ifdef NDEBUG
#define FC_ASSERT_ENABLED 0
#else
#define FC_ASSERT_ENABLED 1
#endif
#endif

void fcAssertFail(const char *file, int line, const char *expr);
void fcTrap(void);

#if FC_ASSERT_ENABLED
#define FC_ASSERT(cond) \
    do { \
        if (!(cond)) { \
            fcAssertFail(__FILE__, __LINE__, #cond); \
        } \
    } while (0)
#else
#define FC_ASSERT(cond) ((void)0)
#endif
