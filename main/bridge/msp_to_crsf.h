/*
 * Public header for MSP-to-CRSF bridge
 */
#pragma once

#include <stdbool.h>
#include <float.h>

bool bridgeMspToCrsfInitialize(void);
void bridgeMspToCrsfProcess(void);
float bridgeGetAirspeedKmh(void);
float bridgeGetAirspeedMps(void);
float bridgeGetAirspeedCms(void);
bool bridgeHasValidReading(void);
