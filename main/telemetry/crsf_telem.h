/*
 * P4 - CRSF attitude and position telemetry.
 *
 * Builds the CRSF 0x1E attitude frame and the CRSF 0x02 GPS position frame
 * from the M4 attitude snapshot and the N1/N3 GNSS fix.  Framing and the
 * CRC8/DVB-S2 checksum are delegated to crsfBuildFrame().
 *
 * Contract: docs/fc/components/p4-crsf-attitude.md sections 3, 4 and 5.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "attitude/attitude.h"
#include "nav/nmea.h"

#define CRSF_TELEMETRY_PERIOD_MS 100U /* iNav CRSF_CYCLETIME_US 100000 */

typedef int (*crsfTelemWriteFn)(const uint8_t *data, int len);

#define CRSF_TELEM_PORT_NONE 0xFFu

/* Returns the frame length, or 0 for a NULL buffer/source or a buffer shorter
 * than the complete frame.  The GPS altitude is the estimated local Z in
 * centimetres, matching iNav getEstimatedActualPosition(Z). */
int crsfBuildAttitudeFrame(const attitudeSnapshot_t *att, uint8_t *buf,
                           int bufSize);
int crsfBuildPositionFrame(const gnssFix_t *fix, int32_t estimatedZcm,
                           uint8_t *buf, int bufSize);

/*
 * Initialise the telemetry writer.  write is the legacy/test callback; the
 * runtime receiver usage record is preferred when one is bound.  Returns
 * false when write is NULL and no CRSF receiver usage record is open.
 */
bool crsfTelemInit(crsfTelemWriteFn write);

/*
 * Bind an explicit serial usage identifier.  The caller owns the open record
 * (normally PORT_FUNCTION_SERIAL_RX).  Returns false for an identifier
 * outside the usage table.  crsfTelemInit() clears an explicit binding.
 */
bool crsfTelemBindPort(uint8_t identifier);

/* iNav schedule model (telemetry/crsf.c:498-566): the frame types are spread
 * evenly over CRSF_TELEMETRY_PERIOD_MS, so each type repeats at 10 Hz and the
 * airspeed slot is not gated on the MSP pitot validity. */
void crsfTelemProcess(uint32_t nowMs, const attitudeSnapshot_t *att,
                      const gnssFix_t *fix, bool linkUp, float airspeedKmh);
void crsfTelemProcessX10(uint32_t nowMs, const attitudeSnapshot_t *att,
                         const gnssFix_t *fix, bool linkUp,
                         uint16_t airspeedKmhX10);
