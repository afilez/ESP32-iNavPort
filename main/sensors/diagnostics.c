/*
 * Hardware sensor status.
 *
 * Port of iNav 8.0 sensors/diagnostics.c:130-152 for the rangefinder only.
 * The requested/detected state lives in rangefinder.c, the local equivalent
 * of iNav requestedSensors[]/detectedSensors[].
 */
#include "sensors/diagnostics.h"

#include "sensors/rangefinder.h"

hardwareSensorStatus_e getHwRangefinderStatus(void)
{
    if (rangefinderGetDetectedHardware() != RANGEFINDER_NONE) {
        if (rangefinderIsHealthy()) {
            return HW_SENSOR_OK;
        } else {
            return HW_SENSOR_UNHEALTHY;
        }
    } else {
        if (rangefinderGetRequestedHardware() != RANGEFINDER_NONE) {
            /* Selected but not detected (iNav diagnostics.c:141-143). */
            return HW_SENSOR_UNAVAILABLE;
        } else {
            /* Not selected and not detected (iNav diagnostics.c:144-146). */
            return HW_SENSOR_NONE;
        }
    }
}