/*
 * IBUS telemetry policy.
 *
 * Maps the ESC master pack voltage and the MSP airspeed reading into the
 * measurement set that the receiver-facing IBUS slave answers with.  This
 * module owns the validity policy only: it never parses protocol frames and
 * never touches a UART.
 */

#pragma once

#include <stdbool.h>

bool ibusTelemetryInit(void);
void ibusTelemetryProcess(void);
