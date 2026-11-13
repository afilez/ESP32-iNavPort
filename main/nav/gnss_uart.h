/*
 * GNSS UART transport (H4).
 *
 * NMEA 0183 at 9600 8N1 bound at runtime to the serial usage record whose
 * function is PORT_FUNCTION_GNSS.  The component owns a 256-byte software ring
 * fed by a non-blocking byte pump; it does not parse NMEA or UBX (N1/N2 own
 * the parsers).
 *
 * Contract: docs/fc/components/h4-uart-gnss.md sections 3, 4, 5 and 7.
 *
 * The GNSS names live here instead of serial_port so navigation code never
 * uses the port-level accessor names directly.  Every call ultimately goes
 * through the runtime serial usage table; there is no second driver.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "hal_uart.h"

/*
 * gps_provider values, matching iNav 8.0 io/gps.h:33-39:
 *   GPS_UBLOX=0, GPS_MSP=1, GPS_FAKE=2, GPS_NMEA=3.
 * The parameter table (config/param.c) persists the same order.
 */
typedef enum {
    GPS_PROVIDER_UBLOX = 0,
    GPS_PROVIDER_MSP = 1,
    GPS_PROVIDER_FAKE = 2,
    GPS_PROVIDER_NMEA = 3
} gpsProvider_e;

/*
 * Select the parser for the GNSS byte stream.
 *
 * Returns true when the received bytes should be handed to gnssFeedBytes()
 * (the NMEA parser): NMEA and UBLOX both return true.  There is no UBX
 * navigation parser in this tree, so a UBX provider logs "gps: UBX parser not
 * implemented" once per stream and still feeds NMEA.
 *
 * MSP and FAKE have no byte-stream parser: they return false and the caller
 * drops the bytes.  MSP2_SENSOR_GPS feeds the solution directly on the MSP
 * path and FAKE is driven by the injection interface.
 *
 * The notice latch resets when the stream enters or leaves the UBLOX provider,
 * never per byte.
 */
bool gnssParserSelect(gpsProvider_e provider);

/*
 * Provider-gated byte dispatch: UBLOX -> ubxParseFeed(), NMEA ->
 * gnssFeedBytes(), MSP/FAKE -> dropped.  This is the only feed entry point the
 * main loop uses; gnssParserSelect() is no longer a feed gate.
 */
void gnssDispatchBytes(gpsProvider_e provider, const uint8_t *buf, int len);

/* True when a live PORT_FUNCTION_GNSS usage exists and its handle is open. */
bool gnssUartIsReady(void);

/*
 * NMEA restart callback for gnssSolutionSetRestart(): advances one step of
 * 115200,57600,38400,19200,9600,230400,460800,921600 and starts a 100 ms
 * non-blocking settle window.  gps_auto_baud=0 keeps the configured baud and
 * does not advance.  NMEA never reads gps_auto_baud_max_supported.
 */
void gnssUartNmeaRestart(void);

/*
 * UBX restart callback: starts the non-blocking PUBX autobaud scan.  Tick it
 * with gnssUartUbxAutobaudTick(); it returns true once when the scan is done
 * and the port is back at its target baud.  gps_auto_baud=0 skips the scan.
 */
void gnssUartUbxRestart(void);
bool gnssUartUbxAutobaudTick(void);

/*
 * Provider capabilities, mirroring iNav 8.0 io/gps.c:97-122.
 *
 * gnssProviderUsesGnssPort() is true for the providers that own the GNSS UART
 * (UBLOX and NMEA) and false for MSP and FAKE, whose data arrives elsewhere.
 *
 * gnssProviderWritesConfig() is true only for UBLOX, the sole provider that
 * may transmit configuration to the receiver (and only when gps_auto_config is
 * set); NMEA, MSP and FAKE never write configuration.
 */
bool gnssProviderUsesGnssPort(gpsProvider_e provider);
bool gnssProviderWritesConfig(gpsProvider_e provider);

/*
 * Initialise the transport after the UART manager has brought up the ports.
 *
 * uartReady is the result of uartInit(); the transport refuses to become
 * ready when the manager failed, and returns false.  Returns true only when
 * a live PORT_FUNCTION_GNSS usage record exists and uartReady is true.
 * Always resets the ring and the overflow counter.
 */
bool gnssUartInit(bool uartReady);

/*
 * Non-blocking byte pump: moves bytes from the port into the ring.
 *
 * Returns the number of bytes appended to the ring.  Uses a zero timeout on
 * every driver read, so it never blocks.  When the ring is full the newest
 * bytes are read from the driver and discarded, and the overflow counter is
 * incremented by the discarded count.  A single call is bounded to
 * GNSS_PUMP_MAX_READS driver reads.
 */
int gnssUartPump(void);

/*
 * Read buffered bytes.
 *
 * maxLen <= 0 or a NULL buffer returns 0 and consumes nothing.  maxLen is
 * clamped to the ring size.  The pump runs first, so a caller does not have
 * to call gnssUartPump() itself.  When nothing is buffered and timeoutMs is
 * positive, the call waits on the port-level driver for at most timeoutMs;
 * with timeoutMs <= 0 it returns 0 immediately.  Returns bytes read, or 0.
 */
int uartReadGNSS(uint8_t *buf, int maxLen, int timeoutMs);

/*
 * Write to the GNSS port (reserved for UBX configuration, open question 1).
 *
 * len <= 0 or a NULL buffer returns 0 and writes nothing.  len is clamped to
 * the ring size, matching the documented 256-byte bound.  Returns bytes
 * written.  The FC_C6_GY87 poll path never calls this, so the TX pin stays idle.
 */
int uartWriteGNSS(const uint8_t *data, int len);

/* Bytes currently buffered in the ring. */
int gnssUartAvailable(void);

/* Bytes discarded because the ring was full. */
uint32_t gnssUartOverflowCount(void);

/*
 * CLI passthrough.  There is no exit path: the flag stays set until reboot.
 */
void gnssUartSetPassthrough(bool active);
bool gnssUartPassthroughActive(void);

/*
 * Raw read used only by passthrough: pops the ring first, otherwise reads the
 * port directly.  It bypasses the pump and the uartReadGNSS() guard.
 */
int gnssUartReadRaw(uint8_t *buf, int len);

/*
 * Start the never-returning passthrough task.  Returns false when no task was
 * created; the caller reports CLI_UNAVAILABLE.
 */
bool gnssPassthroughStart(const cliPassthroughIo_t *cli);

/*
 * Single-step seam: at most one byte each direction.  The production task
 * loops this forever; tests call it directly.
 */
static inline void cliGpsPassthroughStep(const cliPassthroughIo_t *gps,
                                         const cliPassthroughIo_t *cli)
{
    uint8_t byte;

    if (gps != NULL && cli != NULL && gps->read != NULL && cli->write != NULL) {
        if (gps->read(&byte, 1) == 1) {
            (void)cli->write(&byte, 1);
        }
    }
    if (gps != NULL && cli != NULL && cli->read != NULL && gps->write != NULL) {
        if (cli->read(&byte, 1) == 1) {
            (void)gps->write(&byte, 1);
        }
    }
}
