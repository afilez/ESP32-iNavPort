#include "ibus_protocol.h"
#include "bridge/msp_to_crsf.h"

#include <string.h>
#include <stddef.h>

/* Declare platform uart write function (provided by uart_manager). */
extern int  uartWriteIBUS(const uint8_t *data, int len);

#define IBUS_MAX_ADDR          16

static const uint8_t  IBUS_TYPE_SPEED    = 0x7e;
static const uint8_t  IBUS_TYPE_EXT_VOLT = 0x03;

typedef struct {
    uint8_t type;
    bool    available;
} IbusSensor;

static IbusSensor s_sensors[IBUS_MAX_ADDR];

static uint16_t ibusChecksum(const uint8_t *buf, size_t len) {
    uint16_t chk = 0xFFFF;
    for (size_t i = 0; i < len; i++) chk -= buf[i];
    return chk;
}

static void sendIbusTelemetry2(uint8_t addr, uint16_t val) {
    uint8_t packet[6] = { 4, IBUS_MEASUREMENT | addr, val & 0xFF, (val >> 8) & 0xFF, 0, 0 };
    uint16_t chk = ibusChecksum(packet, 4);
    packet[4] = chk & 0xFF;
    packet[5] = (chk >> 8) & 0xFF;
    uartWriteIBUS(packet, 6);
}

bool ibusInit(void) {
    memset(s_sensors, 0, sizeof(s_sensors));
    s_sensors[15].type = IBUS_TYPE_SPEED;
    s_sensors[15].available = true;
    return true;
}

void ibusProcess(void) {
    if (bridgeHasValidAirspeed()) {
        float speed = bridgeGetAirspeedKmh();
        uint16_t speed16 = (uint16_t)(speed * 10.0f);
        sendIbusTelemetry2(0x0F, speed16);
    }
}

void ibusUpdateAirspeed(float airspeedKmh, float airspeedMps) {
    (void)airspeedKmh;
    (void)airspeedMps;
}

bool ibusHasValidReading(void) {
    return bridgeHasValidAirspeed();
}

float ibusGetAirspeedKmh(void) {
    return bridgeGetAirspeedKmh();
}

uint16_t ibusCalculateChecksum(const uint8_t *buf, size_t len) {
    return ibusChecksum(buf, len);
}
