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

#define CRSF_TELEMETRY_PERIOD_MS 100U

typedef int (*crsfTelemWriteFn)(const uint8_t *data, int len);

/* Returns the frame length, or 0 for a NULL buffer/source, an invalid
 * source, a buffer shorter than the complete frame, or out-of-range fix. */
int crsfBuildAttitudeFrame(const attitudeSnapshot_t *att, uint8_t *buf,
                           int bufSize);
int crsfBuildPositionFrame(const gnssFix_t *fix, uint8_t *buf, int bufSize);

/* Install the single-shot TX sink.  Returns false for a NULL sink. */
bool crsfTelemInit(crsfTelemWriteFn write);

/* Emit one frame per CRSF_TELEMETRY_PERIOD_MS, alternating attitude and
 * position.  Drops the frame when the link is down, the source is invalid,
 * or the sink does not accept the whole frame. */
void crsfTelemProcess(uint32_t nowMs, const attitudeSnapshot_t *att,
                      const gnssFix_t *fix, bool linkUp);
