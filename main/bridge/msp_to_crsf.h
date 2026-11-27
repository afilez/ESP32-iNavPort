/*
 * Public header for MSP-to-CRSF bridge
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

bool bridgeMspToCrsfInitialize(void);
void bridgeMspToCrsfProcess(void);

/* Integer hot-path accessors (audit section 5.3). */
int32_t bridgeGetAirspeedCmsInt(void);
uint16_t bridgeGetAirspeedKmhX10(void);

/* Cold float compatibility boundary (msp_to_crsf_compat.c). */
float bridgeGetAirspeedKmh(void);
float bridgeGetAirspeedMps(void);
float bridgeGetAirspeedCms(void);
bool bridgeHasValidReading(void);
