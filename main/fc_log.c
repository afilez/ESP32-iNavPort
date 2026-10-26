#include "fc_log.h"

#include <stdarg.h>
#include <stdio.h>

void fcLogPrintf(const char *fmt, ...)
{
    char line[128];
    va_list args;

    va_start(args, fmt);
    vsnprintf(line, sizeof(line), fmt, args);
    va_end(args);
    fcLogWrite(line);
}

void fcTrap(void)
{
    __builtin_trap();
}

void fcAssertFail(const char *file, int line, const char *expr)
{
    fcLogPrintf("ASSERT %s:%d %s\n", file, line, expr);
    fcTrap();
}
