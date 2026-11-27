/*
 * Cold float boundary for the bridge airspeed (tests, OSD, CLI, IBUS).
 * The 100 Hz modules use the integer accessors in msp_to_crsf.c.
 */
#include "msp_to_crsf.h"

float bridgeGetAirspeedKmh(void) {
    return (float)bridgeGetAirspeedKmhX10() / 10.0f;
}

float bridgeGetAirspeedMps(void) {
    return ((float)bridgeGetAirspeedCmsInt()) / 100.0f;
}

float bridgeGetAirspeedCms(void) {
    return (float)bridgeGetAirspeedCmsInt();
}
