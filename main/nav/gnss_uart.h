/*
 * GNSS UART transport (H4).
 *
 * NMEA 0183 at 9600 8N1 on UART1 (TARGET_PORT1_*: GPIO6 TX / GPIO7 RX).
 * The component owns a 256-byte software ring fed by a non-blocking byte
 * pump; it does not parse NMEA or UBX (N1/N2 own the parsers).
 *
 * Contract: docs/fc/components/h4-uart-gnss.md sections 3, 4, 5 and 7.
 *
 * The GNSS names live here instead of uart_manager so navigation code never
 * uses the port-level accessor names directly.  Every call ultimately goes
 * through the existing uart_manager port API; there is no second driver.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Logical HP UART used by the GNSS receiver on TARGET_FC_C6_GY87. */
#define GNSS_UART_PORT 1

/*
 * gps_provider values exactly as stored by the parameter table and published
 * by iNav's settings.yaml table gps_provider:
 *   UBLOX, UBLOX7, MSP, NMEA, FAKE -> 0..4.
 *
 * iNav's C enum (io/gps.h:35-41) orders FAKE before NMEA (FAKE=3, NMEA=4);
 * the table order is the one persisted here, so this enum mirrors the table.
 */
typedef enum {
    GPS_PROVIDER_UBLOX = 0,
    GPS_PROVIDER_UBLOX7 = 1,
    GPS_PROVIDER_MSP = 2,
    GPS_PROVIDER_NMEA = 3,
    GPS_PROVIDER_FAKE = 4
} gpsProvider_e;

/*
 * Select the parser for the GNSS byte stream.
 *
 * Returns true when the received bytes should be handed to gnssFeedBytes()
 * (the NMEA parser): NMEA, UBLOX and UBLOX7 all return true.  There is no
 * UBX navigation parser in this tree, so a UBX provider logs
 * "gps: UBX parser not implemented" once per stream and still feeds NMEA.
 *
 * MSP and FAKE have no parser at all: they return false and the caller drops
 * the bytes.  Writes to gps_provider for those values are rejected by the
 * parameter layer, so this is only reachable through a stale stored blob.
 *
 * The notice latch resets when the stream enters or leaves the UBX provider
 * family, never per byte and not on UBLOX <-> UBLOX7.
 */
bool gnssParserSelect(gpsProvider_e provider);

/*
 * Initialise the transport after the UART manager has brought up the ports.
 *
 * uartReady is the result of uartInit(); the transport refuses to become
 * ready when the manager failed, and returns false.  Returns true only when
 * the build binds a GNSS port and uartReady is true.  Always resets the ring
 * and the overflow counter.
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
