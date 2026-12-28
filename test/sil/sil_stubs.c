/*
 * T3 - host stubs for the hardware entry points of the production FC loop.
 *
 * Only plumbing is replaced: console, UART transport and the protocol bridge.
 * Sensor drivers, attitude, control, navigation, failsafe and PWM all run as
 * production code.
 */
#include "sil_internal.h"

#include <stddef.h>
#include <string.h>

#include "bridge/fc_bridge.h"
#include "cli/console.h"
#include "control/setpoint.h"
#include "hal_console.h"
#include "rc/rc_channels.h"
#include "rx/rx.h"
#include "telemetry/crsf_telem.h"
#include "telemetry/jeti_telem.h"
#include "uart/uart_manager.h"

static rcChannels_t s_rc;

bool halConsoleInit(void)
{
    return true;
}

bool consoleInit(void)
{
    return true;
}

void consoleProcess(void)
{
}

void consoleI2cService(void)
{
}

void consoleSetModeStatus(outputMode_t mode, bool navValid,
                          bool attitudeValid)
{
    (void)mode;
    (void)navValid;
    (void)attitudeValid;
}

bool consoleResetRequested(void)
{
    return false;
}

void consoleResetComplete(void)
{
}

void fcLogWrite(const char *text)
{
    (void)text;
}

bool fcBridgeInit(void)
{
    memset(&s_rc, 0, sizeof(s_rc));
    return true;
}

void fcBridgeProcess(void)
{
}

const rcChannels_t *fcBridgeGetChannels(void)
{
    const silRcRow_t *row = silCurrentRcRow();

    if (row == NULL) {
        s_rc.valid = false;
        return &s_rc;
    }
    memset(&s_rc, 0, sizeof(s_rc));
    s_rc.count = row->count;
    for (uint8_t i = 0; i < row->count && i < RC_CHANNEL_COUNT; i++) {
        s_rc.channel[i].data = row->us[i];
    }
    s_rc.valid = true;
    s_rc.lastUpdateMs = silClockStartMs() + row->timeMs;
    s_rc.linkQuality = 100U;
    return &s_rc;
}

bool crsfTelemInit(crsfTelemWriteFn write)
{
    return write != NULL;
}

float bridgeGetAirspeedKmh(void)
{
    return 0.0f;
}

int32_t bridgeGetAirspeedCmsInt(void)
{
    return 0;
}

uint16_t bridgeGetAirspeedKmhX10(void)
{
    return 0;
}

float bridgeGetAirspeedCms(void)
{
    return 0.0f;
}

bool bridgeHasValidReading(void)
{
    return false;
}

void crsfTelemProcess(uint32_t nowMs, const attitudeSnapshot_t *att,
                      const gnssFix_t *fix, bool linkUp, float airspeedKmh)
{
    (void)nowMs;
    (void)att;
    (void)fix;
    (void)linkUp;
    (void)airspeedKmh;
}

void crsfTelemProcessX10(uint32_t nowMs, const attitudeSnapshot_t *att,
                         const gnssFix_t *fix, bool linkUp,
                         uint16_t airspeedKmhX10)
{
    (void)nowMs;
    (void)att;
    (void)fix;
    (void)linkUp;
    (void)airspeedKmhX10;
}

bool uartInit(void)
{
    return true;
}

int uartWriteIBUSPort(int port, const uint8_t *data, int len)
{
    (void)port;
    (void)data;
    return (data != NULL && len > 0) ? len : 0;
}

int uartReadIBUSPort(int port, uint8_t *buf, int maxLen, int timeoutMs)
{
    (void)port;
    (void)timeoutMs;
    return silTakeGnss(buf, maxLen);
}

/*
 * fc_main.c pumps the receiver every control cycle like iNav TASK_RX
 * (fc_tasks.c:528-534).  The SIL supplies channels through the bridge and
 * does not link rx/rx.c, so the pump has nothing to read here.
 */
void rxProcess(void)
{
}

/* SIL_HOST replaces main/rx/rx.c and the JETI telemetry service with these
 * strong link-time doubles; fc_main still references the rx-jeti slot. */
void rxServiceJeti(void)
{
}

void jetiTelemInit(void)
{
}

void jetiTelemProcess(void)
{
}

uint16_t rxGetChannelValue(uint8_t channel)
{
    const rcChannels_t *rc = fcBridgeGetChannels();

    if (rc == NULL || channel >= rc->count) {
        return 0;
    }
    if (rc->channel[channel].data < RC_CHANNEL_MIN_US ||
        rc->channel[channel].data > RC_CHANNEL_MAX_US) {
        return 0;
    }
    return rc->channel[channel].data;
}

uint16_t rxConfigMincheck(void)
{
    return 885U;
}

/*
 * WS2812 driver hooks.  led_config.c references them weakly; fc_main.c takes
 * their address strongly so the firmware links led_strip.o.  The SIL build has
 * no RMT backend, so it resolves them here.
 */
bool ledStripInit(uint8_t gpio, uint16_t length)
{
    (void)gpio;
    (void)length;
    return false;
}

uint16_t ledStripLength(void)
{
    return 1u;
}

bool ledStripWrite(void)
{
    return false;
}

bool ledStripReady(void)
{
    return false;
}
