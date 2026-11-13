/*
 * UBX version-aware auto-configuration.
 *
 * Contract: iNav 8.0 src/main/io/gps_ublox.c:896-1135,1180-1240.
 *
 * The sequence is non-blocking: gnssUbxProcess() sends at most one message
 * per call and waits for the ACK/NAK latched by ubx_parse.c.  The receive
 * parser is not in this module; callers feed the port bytes to ubxParseFeed().
 *
 * All state is static; no allocation and no blocking wait.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

/*
 * Boot entry point: reads gps_auto_config.
 *
 * When gps_auto_config is 0 the sequence is not started and no UBX byte is
 * ever emitted.  Returns gnssUbxStart()'s result, false when disabled.
 */
bool gnssUbxInitFromParams(void);

/*
 * Start the documented sequence: MON-VER poll, MON-GNSS poll (M8+), then the
 * CFG sequence selected by the detected protocol/hardware version.
 * Returns true; the first frame is emitted by the next gnssUbxProcess().
 */
bool gnssUbxStart(void);

/*
 * Payload builders shared with the host tests.  Each writes to `out` and
 * returns the payload length, or 0 for a NULL buffer.
 *
 * ubxCfgBuildRate: measRate = 1000 / navHz with navHz clamped to 5..200.
 * ubxCfgBuildSbas: gps_sbas_mode value (AUTO..NONE).
 * ubxCfgBuildGnss: CFG-GNSS.  SBAS is always generated; Galileo, BeiDou and
 *   GLONASS blocks only when the matching UBX_CAP_* bit is set in
 *   supportedMask and the parameter is true.  out[3] is the block count.
 * ubxCfgBuildGnss10: M10 CFG-VALSET with the 12 iNav constellation keys.
 *   SBAS still comes from gps_sbas_mode; no capability gating.
 */
uint16_t ubxCfgBuildRate(uint8_t *out, uint16_t navHz);
uint16_t ubxCfgBuildSbas(uint8_t *out, uint8_t mode);
uint16_t ubxCfgBuildGnss(uint8_t *out, bool galileo, bool beidou,
                         bool glonass, uint8_t supportedMask);
uint16_t ubxCfgBuildGnss10(uint8_t *out, bool galileo, bool beidou,
                           bool glonass);

/*
 * Advance the sequence by at most one step.  Never sleeps.  ACK/NAK frames
 * must be fed to ubxParseFeed() before this call.
 */
void gnssUbxProcess(void);

/* True only after every step has been acknowledged (or tolerated). */
bool gnssUbxIsConfigured(void);

/* Abort the sequence.  Safe to call from any state. */
void gnssUbxAbort(void);
