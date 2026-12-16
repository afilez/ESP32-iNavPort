/*
 * Standalone iBus telemetry port service (iNav FUNCTION_TELEMETRY_IBUS).
 */
#pragma once

#include <stdbool.h>

bool ibusTelemetryPortInit(void);
void ibusTelemetryPortService(void);
