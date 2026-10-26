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
 * Start the documented sequence: MON-VER poll, CFG-PRT, CFG-RATE, CFG-NAV5,
 * CFG-MSG GGA, CFG-MSG RMC.  Resets the receive parser and the retry state.
 * Returns true; the first frame is emitted by the next gnssUbxProcess().
 */
bool gnssUbxStart(void);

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
