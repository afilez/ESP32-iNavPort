#include "fc_log.h"

#include <string.h>

char g_fcLogLast[256];

void fcLogWrite(const char *text)
{
    strncpy(g_fcLogLast, text, sizeof(g_fcLogLast) - 1);
    g_fcLogLast[sizeof(g_fcLogLast) - 1] = '\0';
}
