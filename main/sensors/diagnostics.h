/*
 * Hardware sensor status.
 *
 * Port of iNav 8.0 sensors/diagnostics.h:10-19 and the rangefinder portion of
 * sensors/diagnostics.c:130-152.  Only the rangefinder query is ported; the
 * other sensors are reported by sensor_bus and gnss_solution directly.
 */
#pragma once

/* iNav sensors/diagnostics.h:10-15. */
typedef enum {
    HW_SENSOR_NONE          = 0,    /* Not selected */
    HW_SENSOR_OK            = 1,    /* Selected, detected and healthy */
    HW_SENSOR_UNAVAILABLE   = 2,    /* Selected in configuration but not detected */
    HW_SENSOR_UNHEALTHY     = 3,    /* Selected, detected but not healthy */
} hardwareSensorStatus_e;

/* iNav sensors/diagnostics.h:17-19. */
#define HW_SENSOR_IS_HEALTHY(status) \
    ((status) == HW_SENSOR_NONE || (status) == HW_SENSOR_OK)

/* iNav sensors/diagnostics.c:130-152. */
hardwareSensorStatus_e getHwRangefinderStatus(void);