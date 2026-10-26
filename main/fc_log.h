/*
 * Logging interface. The backend is a platform port; main/ stays free of
 * esp_* and driver includes.
 */
#pragma once

#ifndef FC_LOG_LEVEL
#define FC_LOG_LEVEL 2
#endif

void fcLogWrite(const char *text);
void fcLogPrintf(const char *fmt, ...);

#define FC_LOG_ERROR(...) fcLogPrintf(__VA_ARGS__)

#if FC_LOG_LEVEL >= 2
#define FC_LOG_INFO(...) fcLogPrintf(__VA_ARGS__)
#else
#define FC_LOG_INFO(...) ((void)0)
#endif
