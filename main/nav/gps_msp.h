/*
 * MSP GPS provider decoder (MSP2_SENSOR_GPS, 0x1F03).
 *
 * Reference: iNav 8.0 src/main/io/gps_msp.c:71-109 and
 * msp/msp_protocol_v2_sensor_msg.h:38-62.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * Decode a 52-byte mspSensorGpsDataMessage_t into the GNSS driver buffer and
 * publish it.  The command is not gated by the configured provider.
 * Returns false for a NULL payload or a length other than 52.
 */
bool gpsMspProcessMessage(const uint8_t *payload, size_t len);
