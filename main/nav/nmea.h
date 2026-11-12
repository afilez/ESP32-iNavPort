/*
 * NMEA 0183 parser (N1).
 *
 * Contract: docs/fc/components/n1-nmea-parser.md sections 3, 4 and 5.
 *
 * The parser accepts GGA, RMC and VTG sentences from any two-character
 * talker (GP, GN, GL, GA, GB, ...).  All state is static and bounded to the
 * 128-byte sentence buffer; no allocation, no floating point.
 *
 * Units match docs/fc/02-coordinate-and-units.md:
 *   latitude / longitude  1e-7 degrees
 *   altitude              millimetres
 *   speed                 centimetres per second
 *   course                centidegrees, 0..35999
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Longest accepted sentence, excluding the terminating newline. */
#define NMEA_MAX_SENTENCE 128U

typedef struct {
    int32_t latE7;
    int32_t lonE7;
    int32_t altMm;
    int32_t speedCms;
    int32_t courseCdeg;
    uint8_t fixType;
    uint8_t satellites;
    uint16_t hdop;
    uint16_t ephCm;
    uint16_t epvCm;
    uint32_t timestampMs;
    bool valid;
    bool validEPE;
    uint16_t year;
    uint8_t month;
    uint8_t day;
    uint8_t hour;
    uint8_t minute;
    uint8_t second;
    uint16_t millis;
    bool validTime;
    /* Parsed UTC time of day in milliseconds; 0 when not reported. */
    uint32_t utcMsOfDay;
    /*
     * NED velocity data model, matching iNav gpsSol.velNED[] (cm/s) and
     * gpsSol.flags.validVelNE / validVelD.  NMEA cannot report VELNED, so the
     * parser always leaves both validity flags false; a driver that can carry
     * the vectors fills the same fields without going through this parser.
     */
    int32_t velNE_cms[2]; /* north, east */
    int32_t velD_cms;     /* down, positive down */
    bool validVelNE;
    bool validVelD;
} gnssFix_t;

/*
 * Reset the parser and the checksum counter.  Always succeeds; the return
 * value keeps the common init contract and is true.
 */
bool gnssInit(void);

/*
 * Drain the GNSS transport with uartReadGNSS() and feed every byte to the
 * parser.  Never blocks (zero timeout on every transport read).
 */
void gnssProcess(void);

/*
 * Feed bytes directly into the state machine.
 *
 * Used by gnssProcess() and by the FC 10 Hz slot after uartReadGNSS().
 * Partial sentences may be supplied in any chunk size.  Returns the number
 * of bytes consumed, or 0 for a NULL buffer or a non-positive length.
 */
int gnssFeedBytes(const uint8_t *data, int len);

/*
 * Copy the last received fix and recompute `valid`.
 *
 * Returns false when no sentence has been accepted yet.  Otherwise returns
 * true and copies the last fix even when it has expired or has no fix, so a
 * caller can inspect diagnostics.
 */
bool gnssGetFix(gnssFix_t *out);

/*
 * Publish a fix that did not come from the NMEA parser, e.g. HIL GPS data
 * delivered over MSP.  The parser state is untouched; only the published fix
 * and its timestamp are replaced.  gnssGetFix() still recomputes age/validity.
 */
void gnssInjectFix(const gnssFix_t *fix);

/* Sentences dropped for a bad checksum or a non-hex checksum digit. */
uint32_t gnssChecksumErrors(void);

#if defined(TEST_MODE)
/*
 * Host-test seam: publish a fix without a sentence.  NMEA cannot carry the
 * NED velocity fields, so the copy path is only observable by seeding the
 * published fix.  Never compiled into a firmware build.
 */
void gnssSetFixForTest(const gnssFix_t *fix);
#endif
