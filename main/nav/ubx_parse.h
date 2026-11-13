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
#define UBX_HW_VERSION_M5  500U
#define UBX_HW_VERSION_M6  600U
#define UBX_HW_VERSION_M7  700U
#define UBX_HW_VERSION_M8  800U
#define UBX_HW_VERSION_M9  900U
#define UBX_HW_VERSION_M10 1000U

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

/*
 * Satellite table, filled by UBX-NAV-SIG (class 0x01, id 0x43) and, when no
 * NAV-SIG table is active, by UBX-NAV-SAT (class 0x01, id 0x35).
 * Reference: iNav 8.0 gps_ublox.c:745-770 and gps_ublox_utils.c:93-112.
 *
 * Slots are the raw 0..63 indices of the received entries; a new table clears
 * the old one and does not compact holes.  The count is always the fixed
 * capacity; gnssUbxGetSatellite() reports false for empty and out-of-range
 * slots.  The table is never written into gnssFix_t.
 */
#define GNSS_UBX_MAX_SATELLITES 64U

typedef struct {
    uint8_t gnssId;
    uint8_t svId;
    uint8_t sigId;
    uint8_t cno;
    uint8_t quality;
    uint16_t sigFlags;
} gnssUbxSatellite_t;

uint8_t gnssUbxSatelliteCount(void);
bool gnssUbxGetSatellite(uint8_t slot, gnssUbxSatellite_t *out);
void gnssUbxSatellitesClear(void);
