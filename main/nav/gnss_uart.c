/*
 * GNSS UART transport implementation (H4).
 *
 * The ring is a fixed 256-byte array; no allocation.  The pump reads with a
 * zero timeout so every call is non-blocking.  A full ring keeps the oldest
 * bytes and discards the newest, incrementing the overflow counter, so a
 * long burst can never corrupt bytes that are already buffered.
 */

#include "nav/gnss_uart.h"

#include "config/param.h"
#include "fc_log.h"
#include "hal_task.h"
#include "nav/nmea.h"
#include "nav/ubx_parse.h"
#include "platform.h"
#include "uart/serial_port.h"
#include "uart/uart_config.h"

#include <stddef.h>
#include <stdio.h>

#define GNSS_RING_SIZE       UART_BUF_GNSS_SIZE
#define GNSS_PUMP_CHUNK      64
#define GNSS_PUMP_MAX_READS  8
#define GNSS_BAUD_SETTLE_MS  100U

/* iNav 8.0 io/gps.c:491-505 baudRates; NMEA cycles through all of them. */
static const uint32_t s_autobaudRates[] = {
    115200U, 57600U, 38400U, 19200U, 9600U, 230400U, 460800U, 921600U};

#define GNSS_AUTOBAUD_COUNT \
    ((uint8_t)(sizeof(s_autobaudRates) / sizeof(s_autobaudRates[0])))

#if GNSS_RING_SIZE != 256
#error "H4 expects UART_BUF_GNSS_SIZE == 256"
#endif

static uint8_t s_ring[GNSS_RING_SIZE];
static int s_head;
static int s_count;
static uint32_t s_overflow;
static bool s_ready;
static uint8_t s_portIdentifier = (uint8_t)SERIAL_PORT_NONE;
static uint8_t s_autobaudIndex;
static uint32_t s_baudChangeUntilMs;
static bool s_ubxScanActive;
static bool s_ubxScanDone;
static uint8_t s_ubxScanIndex;
static uint32_t s_ubxScanNextMs;
static uint32_t s_ubxTargetBaud;
static bool s_passthroughActive;
static cliPassthroughIo_t s_passthroughGps;
static cliPassthroughIo_t s_passthroughCli;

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
    s_autobaudIndex = 0U;
    s_baudChangeUntilMs = 0U;
    s_ubxScanActive = false;
    s_ubxScanDone = false;
    s_ubxScanIndex = 0U;
    s_ubxScanNextMs = 0U;
    s_passthroughActive = false;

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

/* Non-blocking settle window: the port is not read while a new baud rate
   has not had 100 ms to take effect (iNav GPS_BAUD_CHANGE_DELAY). */
static bool baudSettling(void)
{
    return (int32_t)(platformMillis() - s_baudChangeUntilMs) < 0;
}

int gnssUartPump(void)
{
    uint8_t chunk[GNSS_PUMP_CHUNK];
    int appended = 0;

    if (s_passthroughActive || !s_ready || baudSettling()) {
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

    if (s_passthroughActive) {
        return 0;
    }
    if (!s_ready || buf == NULL || maxLen <= 0 || baudSettling()) {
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

int gnssUartReadRaw(uint8_t *buf, int len)
{
    int count;

    if (!s_ready || buf == NULL || len <= 0) {
        return 0;
    }
    if (len > GNSS_RING_SIZE) {
        len = GNSS_RING_SIZE;
    }
    if (s_count == 0) {
        int got = serialRead(s_portIdentifier, buf, len, 0);
        return got > 0 ? got : 0;
    }

    count = s_count < len ? s_count : len;
    for (int i = 0; i < count; i++) {
        buf[i] = s_ring[s_head];
        s_head = (s_head + 1) % GNSS_RING_SIZE;
    }
    s_count -= count;
    return count;
}

void gnssUartSetPassthrough(bool active)
{
    s_passthroughActive = active;
}

bool gnssUartPassthroughActive(void)
{
    return s_passthroughActive;
}

static int passthroughGpsRead(uint8_t *buf, int cap)
{
    return gnssUartReadRaw(buf, cap);
}

static int passthroughGpsWrite(const uint8_t *buf, int len)
{
    return uartWriteGNSS(buf, len);
}

static void passthroughTask(void *arg)
{
    (void)arg;
    while (1) {
        for (int i = 0; i < 128; i++) {
            cliGpsPassthroughStep(&s_passthroughGps, &s_passthroughCli);
        }
        platformDelayMs(1);
    }
}

bool gnssPassthroughStart(const cliPassthroughIo_t *cli)
{
    if (cli == NULL || cli->read == NULL || cli->write == NULL || !s_ready) {
        return false;
    }
    s_passthroughGps.read = passthroughGpsRead;
    s_passthroughGps.write = passthroughGpsWrite;
    s_passthroughCli = *cli;
    gnssUartSetPassthrough(true);
    if (!halTaskStart(passthroughTask, "gps_passthrough", 4096, 1, NULL)) {
        gnssUartSetPassthrough(false);
        return false;
    }
    return true;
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

bool gnssUartIsReady(void)
{
    serialPortUsage_t *usage = serialFindFirstByFunction(PORT_FUNCTION_GNSS);

    return usage != NULL && usage->handle != SERIAL_PORT_NONE;
}

static uint32_t portTargetBaud(void)
{
    serialPortUsage_t *usage = serialFindUsage(s_portIdentifier);

    return usage != NULL ? usage->baud : s_autobaudRates[0];
}

static void sendPubx(uint32_t targetBaud)
{
    char body[48];
    char sentence[56];
    int bodyLen;
    uint8_t sum = 0U;
    int pos = 0;

    bodyLen = snprintf(body, sizeof(body), "PUBX,41,1,0003,0001,%lu,0",
                       (unsigned long)targetBaud);
    if (bodyLen <= 0 || bodyLen >= (int)sizeof(body)) {
        return;
    }
    for (int i = 0; i < bodyLen; i++) {
        sum ^= (uint8_t)body[i];
    }
    sentence[pos++] = '$';
    for (int i = 0; i < bodyLen; i++) {
        sentence[pos++] = body[i];
    }
    sentence[pos++] = '*';
    {
        static const char hex[] = "0123456789ABCDEF";
        sentence[pos++] = hex[(sum >> 4) & 0x0FU];
        sentence[pos++] = hex[sum & 0x0FU];
    }
    sentence[pos++] = '\r';
    sentence[pos++] = '\n';
    (void)uartWriteGNSS((const uint8_t *)sentence, pos);
}

static bool ubxBaudAllowed(uint8_t index)
{
    int32_t maxIndex = 5;

    (void)paramGet("gps_auto_baud_max_supported", &maxIndex);
    if (maxIndex < 0) {
        maxIndex = 0;
    }
    if (maxIndex > 7) {
        maxIndex = 7;
    }
    return index <= (uint8_t)maxIndex;
}

/*
 * UBX autobaud start (iNav 8.0 io/gps_ublox.c:1155-1180).
 *
 * The scan is non-blocking: gnssUartUbxAutobaudTick() emits one PUBX step per
 * GPS_BAUD_CHANGE_DELAY.  Every PUBX payload carries the port target baud,
 * not the scanned rate.  gps_auto_baud_max_supported bounds the scan;
 * gps_auto_baud=0 skips it entirely.
 */
void gnssUartUbxRestart(void)
{
    int32_t autoBaud = 1;

    (void)paramGet("gps_auto_baud", &autoBaud);
    s_ubxScanDone = false;
    s_ubxScanIndex = 0U;
    s_ubxScanNextMs = platformMillis();
    s_ubxTargetBaud = portTargetBaud();
    if (autoBaud == 0) {
        s_ubxScanActive = false;
        (void)serialSetBaudRate(s_portIdentifier, s_ubxTargetBaud);
        s_ubxScanDone = true;
        return;
    }
    s_ubxScanActive = true;
}

/*
 * Advance the UBX autobaud scan.  Returns true exactly once, after the scan
 * has finished and the port has been returned to its target baud.
 */
bool gnssUartUbxAutobaudTick(void)
{
    uint32_t now;

    if (s_ubxScanDone) {
        s_ubxScanDone = false;
        return true;
    }
    if (!s_ubxScanActive) {
        return false;
    }

    now = platformMillis();
    if ((int32_t)(now - s_ubxScanNextMs) < 0) {
        return false;
    }

    while (s_ubxScanIndex < GNSS_AUTOBAUD_COUNT &&
           !ubxBaudAllowed(s_ubxScanIndex)) {
        s_ubxScanIndex++;
    }
    if (s_ubxScanIndex >= GNSS_AUTOBAUD_COUNT) {
        s_ubxScanActive = false;
        (void)serialSetBaudRate(s_portIdentifier, s_ubxTargetBaud);
        s_ubxScanDone = true;
        return false;
    }

    (void)serialSetBaudRate(s_portIdentifier, s_autobaudRates[s_ubxScanIndex]);
    sendPubx(s_ubxTargetBaud);
    s_ubxScanIndex++;
    s_ubxScanNextMs = now + GNSS_BAUD_SETTLE_MS;
    return false;
}

/*
 * NMEA restart callback (iNav 8.0 io/gps_nmea.c:292-310).
 *
 * Runs once per INITIALIZING cycle through gnssSolutionTick().  It never
 * blocks: the 100 ms settle window is enforced by baudSettling().  The NMEA
 * sequence ignores gps_auto_baud_max_supported; that bound is UBX-only.
 */
void gnssUartNmeaRestart(void)
{
    int32_t autoBaud = 1;
    uint32_t baud;

    if (!s_ready) {
        return;
    }

    (void)paramGet("gps_auto_baud", &autoBaud);
    if (autoBaud == 0) {
        serialPortUsage_t *usage = serialFindUsage(s_portIdentifier);

        if (usage != NULL) {
            (void)serialSetBaudRate(s_portIdentifier, usage->baud);
        }
        return;
    }

    baud = s_autobaudRates[s_autobaudIndex];
    s_autobaudIndex = (uint8_t)((s_autobaudIndex + 1U) % GNSS_AUTOBAUD_COUNT);
    if (serialSetBaudRate(s_portIdentifier, baud)) {
        s_baudChangeUntilMs = platformMillis() + GNSS_BAUD_SETTLE_MS;
    }
}

/*
 * Provider-gated byte dispatch.  The NMEA parser must never see UBLOX bytes
 * and vice versa; MSP and FAKE receive their data outside this port.
 */
void gnssDispatchBytes(gpsProvider_e provider, const uint8_t *buf, int len)
{
    if (buf == NULL || len <= 0) {
        return;
    }

    switch (provider) {
    case GPS_PROVIDER_UBLOX:
        (void)ubxParseFeed(buf, len);
        break;
    case GPS_PROVIDER_NMEA:
        (void)gnssFeedBytes(buf, len);
        break;
    case GPS_PROVIDER_MSP:
    case GPS_PROVIDER_FAKE:
    default:
        break;
    }
}
