/*
 * N2 UBX auto-configuration.
 *
 * Contract: docs/fc/components/n2-ubx-config.md sections 3, 4 and 5.
 *
 * The configuration sequence is non-blocking: gnssUbxProcess() sends at most
 * one UBX message per call and waits for UBX-ACK-ACK or UBX-ACK-NAK.  Bytes
 * received from the shared GNSS port are offered to gnssUbxFeedBytes() first
 * and the same chunk can then be passed to N1's gnssFeedBytes(); non-UBX
 * bytes are ignored by this module.
 *
 * All state is static; no allocation and no blocking wait.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

/*
 * Boot entry point: reads gps_auto_config and gps_auto_baud.
 *
 * When gps_auto_config is 0 the sequence is not started and no UBX byte is
 * ever emitted.  When gps_auto_baud is 1 the missing resync scan is reported
 * once ("gps: autobaud not implemented, using the port baud"); 0 re-arms the
 * latch and logs nothing.  Returns gnssUbxStart()'s result, false when the
 * configuration is disabled.
 */
bool gnssUbxInitFromParams(void);

/*
 * Start the documented sequence: MON-VER poll, CFG-PRT, CFG-RATE, CFG-SBAS,
 * CFG-GNSS, CFG-NAV5, CFG-MSG GGA, CFG-MSG RMC.  CFG-RATE, CFG-SBAS and
 * CFG-GNSS payloads are built from the gps_ublox_nav_hz, gps_sbas_mode and
 * gps_ublox_use_* parameters.  Resets the receive parser and the retry state.
 * Returns true; the first frame is emitted by the next gnssUbxProcess().
 */
bool gnssUbxStart(void);

/*
 * Payload builders shared with the host tests.  Each writes to `out` and
 * returns the payload length, or 0 for a NULL buffer.
 *
 * ubxCfgBuildRate: measRate = 1000 / navHz with navHz clamped to 5..200, so a
 * corrupt parameter can never produce measRate 0.
 * ubxCfgBuildSbas: gps_sbas_mode value (AUTO..NONE); usage, maxSBAS and the
 * scan mask follow iNav's configureSBAS().
 * ubxCfgBuildGnss: CFG-GNSS with the Galileo/BeiDou/GLONASS enable bits.
 */
uint16_t ubxCfgBuildRate(uint8_t *out, uint16_t navHz);
uint16_t ubxCfgBuildSbas(uint8_t *out, uint8_t mode);
uint16_t ubxCfgBuildGnss(uint8_t *out, bool galileo, bool beidou, bool glonass);

/*
 * Advance the sequence by at most one step.  Sends one message when a message
 * is due (start, ACK/valid MON-VER, or retry) and otherwise only checks the
 * 200 ms step timeout.  Never sleeps.
 */
void gnssUbxProcess(void);

/* True only after every step has been acknowledged. */
bool gnssUbxIsConfigured(void);

/*
 * Abort the sequence and return the shared port to NMEA parsing.  Safe to
 * call from any state, including before gnssUbxStart().
 */
void gnssUbxAbort(void);

/*
 * Feed bytes received from the GNSS port before they reach N1.
 *
 * Consumes UBX-ACK-ACK, UBX-ACK-NAK and UBX-MON-VER frames; every other byte
 * is ignored and may be passed unchanged to gnssFeedBytes().  A NULL buffer
 * or a non-positive length consumes nothing and returns 0.  Otherwise the
 * byte count is returned.
 */
int gnssUbxFeedBytes(const uint8_t *data, int len);
