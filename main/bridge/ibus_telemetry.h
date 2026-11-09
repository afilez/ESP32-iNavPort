/*
 * IBUS telemetry policy.
 *
 * Fills the iNav 8.0 default 16-address measurement table that the
 * receiver-facing IBUS slave answers with: battery voltage, baro temperature
 * and altitude, attitude yaw, current, home bearing/distance, GNSS position
 * and speed, and the address-3 flight-controller status word (mode, satellites,
 * fix, home, HDOP).  This module only owns the value policy; it never parses
 * protocol frames and never touches a UART.
 */

#pragma once

#include <stdbool.h>

bool ibusTelemetryInit(void);
void ibusTelemetryProcess(void);
