/*
 * IBUS telemetry policy.
 *
 * Owns the iNav 8.0 `SENSOR_ADDRESS_TYPE_LOOKUP` table ({type, size, value}
 * for addresses 0..15), the `initIbusTelemetry()` type branches selected by
 * the `ibus_telemetry_type` parameter (0..255, bit7 = speed), and the
 * `dispatchMeasurementRequest()` value policy.  The receiver-facing IBUS slave
 * answers with the resulting type/size and the stored 2- or 4-byte value.
 * This module never parses protocol frames and never touches a UART.
 */

#pragma once

#include <stdbool.h>

#include "protocol/ibus/ibus_slave.h"

bool ibusTelemetryInit(void);
void ibusTelemetryProcess(void);
void ibusTelemetryProcessState(ibusSlaveState_t *state);
