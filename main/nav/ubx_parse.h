/*
 * UBX frame parser core.
 *
 * Reference: iNav 8.0 src/main/io/gps_ublox.c:803-880 (sync, length and
 * Fletcher checksum) and gps_ublox.h:32-37 (1032-byte payload limit).
 *
 * The parser owns no solution data: it validates frames, counts packets and
 * errors, and latches the most recent ACK/NAK for the configuration state
 * machine.  Navigation payload decoding lives in ubx_parse.c as well but only
 * writes the driver buffer through gnssSolutionWriteDriver().
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#define UBX_MAX_PAYLOAD_SIZE 1032U

/* Return the parser to the hunt state; does not clear statistics. */
void ubxParseReset(void);

/*
 * Consume bytes.  Returns the number of bytes consumed (always len).
 * A length above UBX_MAX_PAYLOAD_SIZE, a checksum mismatch or a truncated
 * stream raises gnssStatsError().  A valid frame raises gnssStatsPacket();
 * an unknown class/id is not an error.
 */
uint16_t ubxParseFeed(const uint8_t *data, uint16_t len);

/*
 * Take the most recent UBX-ACK-ACK (class 0x05, id 0x01) or UBX-ACK-NAK
 * (class 0x05, id 0x00) latched by the parser.  Returns false when none is
 * pending; on success the latch is cleared.
 */
bool ubxParseTakeAck(uint8_t *cls, uint8_t *id, bool *isNak);

/* Most recently completed frame, for the navigation payload decoder/tests. */
const uint8_t *ubxParseLastPayload(uint16_t *len);
uint8_t ubxParseLastClass(void);
uint8_t ubxParseLastId(void);
