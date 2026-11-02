#include "crsf_bridge.h"

#include "target_config.h"

#if defined(TARGET_CRSF_TELEMETRY)

#include "bridge/msp_to_crsf.h"
#include "protocol/msp/msp_sensor.h"
#include "platform.h"
#include "protocol/crsf/crsf_protocol.h"
#include "rx/rx.h"
#include "uart/uart_manager.h"

#define CRSF_TELEMETRY_PERIOD_MS 50
#define CRSF_RX_CHUNK_SIZE       64

static crsfParser_t s_escParser;
static uint32_t s_lastTelemetryMs;
static bool s_initialized;

static void pumpEscParser(void)
{
    uint8_t buffer[CRSF_RX_CHUNK_SIZE];
    int len;

    while ((len = uartReadCRSFEsc(buffer, sizeof(buffer), 0)) > 0) {
        for (int i = 0; i < len; i++) {
            if (crsfParserProcessByte(&s_escParser, buffer[i])) {
                crsfParserClearFrame(&s_escParser);
            }
        }
    }
}

bool crsfBridgeInit(void)
{
    crsfParserInit(&s_escParser, 0);
    s_lastTelemetryMs = platformMillis() - CRSF_TELEMETRY_PERIOD_MS;
    s_initialized = true;
    return true;
}

void crsfBridgeProcess(void)
{
    if (!s_initialized) {
        return;
    }

    pumpEscParser();

    const rcChannels_t *channels = rxGetChannels();
    uint32_t now = platformMillis();
    if (!channels->valid ||
        (uint32_t)(now - channels->lastUpdateMs) > TARGET_RC_FAILSAFE_MS ||
        mspSensorGetFrameCount() == 0u) {
        /* Keep sending once the airspeed source has produced at least one
         * frame: a momentary invalid/zero reading must not silence the frame,
         * otherwise the handset reports the airspeed sensor as lost. */
        return;
    }

    if ((uint32_t)(now - s_lastTelemetryMs) < CRSF_TELEMETRY_PERIOD_MS) {
        return;
    }
    s_lastTelemetryMs = now;

    uint8_t frame[8];
    int len = crsfBuildAirspeedFrame(CRSF_ADDRESS_FLIGHT_CONTROLLER,
                                     bridgeGetAirspeedKmh(), frame, sizeof(frame));
    if (len > 0) {
        uartWriteCRSFReceiver(frame, len);
    }
}

#else

bool crsfBridgeInit(void) { return true; }
void crsfBridgeProcess(void) {}

#endif
