#include "fc_log.h"

#include <string.h>

char g_fcLogLast[256];
unsigned g_fcLogCount;

void fcLogResetCapture(void)
{
    g_fcLogLast[0] = '\0';
    g_fcLogCount = 0U;
}

void fcLogWrite(const char *text)
{
    strncpy(g_fcLogLast, text, sizeof(g_fcLogLast) - 1);
    g_fcLogLast[sizeof(g_fcLogLast) - 1] = '\0';
    g_fcLogCount++;
}
