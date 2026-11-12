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

/* MON-VER hardware versions, iNav gps_ublox.h:65-71. */
#define UBX_HW_VERSION_UNKNOWN 0U
#define UBX_HW_VERSION_UBLOX5  500U
#define UBX_HW_VERSION_UBLOX6  600U
#define UBX_HW_VERSION_UBLOX7  700U
#define UBX_HW_VERSION_UBLOX8  800U
#define UBX_HW_VERSION_UBLOX9  900U
#define UBX_HW_VERSION_UBLOX10 1000U

#define UBX_CAP_GALILEO 0x01U
#define UBX_CAP_BEIDOU  0x02U
#define UBX_CAP_GLONASS 0x04U

/* Return the parser to the hunt state; does not clear statistics. */
void ubxParseReset(void);

/*
 * Consume bytes.  Returns the number of bytes consumed (always len).
 * A length above UBX_MAX_PAYLOAD_SIZE, a checksum mismatch or a truncated
 * stream raises gnssStatsError().  A valid frame raises gnssStatsPacket();
 * an unknown class/id is not an error.
 */
int ubxParseFeed(const uint8_t *data, int len);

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

/* MON-VER results, consumed by the configuration state machine (T10). */
uint16_t ubxParseHwVersion(void);
uint8_t ubxParseCapabilityMask(void);
uint8_t ubxParseProtocolMajor(void);
uint8_t ubxParseProtocolMinor(void);
uint8_t ubxParseGnssSupportedMask(void);
uint8_t ubxParseCapMaxGnss(void);
