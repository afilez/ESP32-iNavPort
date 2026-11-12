/*
 * GNSS UART transport implementation (H4).
 *
 * The ring is a fixed 256-byte array; no allocation.  The pump reads with a
 * zero timeout so every call is non-blocking.  A full ring keeps the oldest
 * bytes and discards the newest, incrementing the overflow counter, so a
 * long burst can never corrupt bytes that are already buffered.
 */

#include "nav/gnss_uart.h"

#include "fc_log.h"
#include "uart/serial_port.h"
#include "uart/uart_config.h"

#include <stddef.h>

#define GNSS_RING_SIZE       UART_BUF_GNSS_SIZE
#define GNSS_PUMP_CHUNK      64
#define GNSS_PUMP_MAX_READS  8

#if GNSS_RING_SIZE != 256
#error "H4 expects UART_BUF_GNSS_SIZE == 256"
#endif

static uint8_t s_ring[GNSS_RING_SIZE];
static int s_head;
static int s_count;
static uint32_t s_overflow;
static bool s_ready;
static uint8_t s_portIdentifier = (uint8_t)SERIAL_PORT_NONE;

static void ringReset(void)
{
    s_head = 0;
    s_count = 0;
    s_overflow = 0;
}

bool gnssUartInit(bool uartReady)
{
    serialPortUsage_t *usage;

    ringReset();
    s_ready = false;
    s_portIdentifier = (uint8_t)SERIAL_PORT_NONE;

    if (!uartReady) {
        return false;
    }

    usage = serialFindFirstByFunction(PORT_FUNCTION_GNSS);
    if (usage == NULL) {
        return false;
    }

    s_portIdentifier = usage->identifier;
    s_ready = true;
    return s_ready;
}

int gnssUartPump(void)
{
    uint8_t chunk[GNSS_PUMP_CHUNK];
    int appended = 0;

    if (!s_ready) {
        return 0;
    }

    for (int i = 0; i < GNSS_PUMP_MAX_READS; i++) {
        int freeSpace = GNSS_RING_SIZE - s_count;
        int want = freeSpace < GNSS_PUMP_CHUNK ? freeSpace : GNSS_PUMP_CHUNK;
        int got;

        if (want <= 0) {
            got = serialRead(s_portIdentifier, chunk, GNSS_PUMP_CHUNK, 0);
            if (got <= 0) {
                break;
            }
            s_overflow += (uint32_t)got;
            continue;
        }

        got = serialRead(s_portIdentifier, chunk, want, 0);
        if (got <= 0) {
            break;
        }
        for (int j = 0; j < got; j++) {
            int tail = (s_head + s_count) % GNSS_RING_SIZE;
            s_ring[tail] = chunk[j];
            s_count++;
        }
        appended += got;
    }

    return appended;
}

int uartReadGNSS(uint8_t *buf, int maxLen, int timeoutMs)
{
    int count;

    if (!s_ready || buf == NULL || maxLen <= 0) {
        return 0;
    }
    if (maxLen > GNSS_RING_SIZE) {
        maxLen = GNSS_RING_SIZE;
    }

    (void)gnssUartPump();

    if (s_count == 0) {
        int got;
        if (timeoutMs <= 0) {
            return 0;
        }
        got = serialRead(s_portIdentifier, buf, maxLen, timeoutMs);
        return got > 0 ? got : 0;
    }

    count = s_count < maxLen ? s_count : maxLen;
    for (int i = 0; i < count; i++) {
        buf[i] = s_ring[s_head];
        s_head = (s_head + 1) % GNSS_RING_SIZE;
    }
    s_count -= count;
    return count;
}

int uartWriteGNSS(const uint8_t *data, int len)
{
    if (!s_ready || data == NULL || len <= 0) {
        return 0;
    }
    if (len > GNSS_RING_SIZE) {
        len = GNSS_RING_SIZE;
    }
    return serialWrite(s_portIdentifier, data, len);
}

int gnssUartAvailable(void)
{
    return s_ready ? s_count : 0;
}

uint32_t gnssUartOverflowCount(void)
{
    return s_overflow;
}

/* Notice latch: one log per UBX stream, never per byte. */
static gpsProvider_e s_parserProvider = GPS_PROVIDER_UBLOX;
static bool s_ubxNoticeLogged;

/*
 * Provider capabilities (iNav 8.0 io/gps.c:97-122): whether the provider owns
 * the GNSS UART and whether it may transmit configuration frames.
 */
typedef struct {
    bool usesPort;
    bool writesConfig;
} gnssProviderDesc_t;

static const gnssProviderDesc_t s_providerDesc[] = {
    [GPS_PROVIDER_UBLOX] = {true, true},
    [GPS_PROVIDER_MSP] = {false, false},
    [GPS_PROVIDER_FAKE] = {false, false},
    [GPS_PROVIDER_NMEA] = {true, false},
};

static bool providerInRange(gpsProvider_e provider)
{
    return (unsigned)provider <
           (unsigned)(sizeof(s_providerDesc) / sizeof(s_providerDesc[0]));
}

bool gnssProviderUsesGnssPort(gpsProvider_e provider)
{
    return providerInRange(provider) && s_providerDesc[provider].usesPort;
}

bool gnssProviderWritesConfig(gpsProvider_e provider)
{
    return providerInRange(provider) && s_providerDesc[provider].writesConfig;
}

bool gnssParserSelect(gpsProvider_e provider)
{
    bool ubx = provider == GPS_PROVIDER_UBLOX;
    bool wasUbx = s_parserProvider == GPS_PROVIDER_UBLOX;

    if (!ubx || !wasUbx) {
        s_ubxNoticeLogged = false;
    }
    s_parserProvider = provider;

    switch (provider) {
    case GPS_PROVIDER_NMEA:
        return true;
    case GPS_PROVIDER_UBLOX:
        if (!s_ubxNoticeLogged) {
            s_ubxNoticeLogged = true;
            FC_LOG_INFO("gps: UBX parser not implemented\n");
        }
        return true;
    case GPS_PROVIDER_MSP:
    case GPS_PROVIDER_FAKE:
    default:
        return false;
    }
}
