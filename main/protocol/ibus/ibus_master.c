#include "ibus_master.h"

#include <stddef.h>

#if !defined(TEST_MODE)
#include "target_config.h"
#endif

#if defined(TEST_MODE) || (defined(TARGET_IBUS_MASTER) && TARGET_IBUS_MASTER)

#include "platform.h"
#include "uart/uart_manager.h"

#include <string.h>

#define IBUS_CMD_DISCOVER    0x80
#define IBUS_CMD_SENSOR_TYPE 0x90
#define IBUS_CMD_MEASUREMENT 0xA0

#define IBUS_MASTER_TIMEOUT_MS 10
#define IBUS_MASTER_GAP_MS     2
#define IBUS_MAX_FRAME_LEN     32
#define IBUS_RX_BUF_LEN        64

typedef enum {
    IBUS_PHASE_SCAN_DISCOVER,
    IBUS_PHASE_SCAN_TYPE,
    IBUS_PHASE_SCAN_MEASURE,
    IBUS_PHASE_POLL
} ibusPhase_t;

static ibusSensor_t s_sensors[IBUS_MASTER_MAX_SENSORS];
static uint8_t s_sensorCount;
static uint8_t s_rxBuf[IBUS_RX_BUF_LEN];
static uint8_t s_rxLen;
static ibusPhase_t s_phase;
static uint8_t s_scanAddress;
static uint8_t s_pollIndex;
static bool s_waiting;
static uint32_t s_deadlineMs;
static uint32_t s_nextActionMs;
static bool s_initialized;

static ibusSensor_t *findSensor(uint8_t address)
{
    for (uint8_t i = 0; i < s_sensorCount; i++) {
        if (s_sensors[i].address == address) {
            return &s_sensors[i];
        }
    }
    if (s_sensorCount >= IBUS_MASTER_MAX_SENSORS) {
        return NULL;
    }
    ibusSensor_t *sensor = &s_sensors[s_sensorCount++];
    memset(sensor, 0, sizeof(*sensor));
    sensor->address = address;
    return sensor;
}

static void storeType(uint8_t address, uint8_t type, uint8_t size, uint32_t now)
{
    ibusSensor_t *sensor = findSensor(address);
    if (sensor == NULL) {
        return;
    }
    sensor->type = type;
    sensor->size = size;
    sensor->present = true;
    sensor->lastUpdateMs = now;
}

static void storeValue(uint8_t address, uint32_t value, uint32_t now)
{
    ibusSensor_t *sensor = findSensor(address);
    if (sensor == NULL) {
        return;
    }
    sensor->value = value;
    sensor->valid = true;
    sensor->present = true;
    sensor->lastUpdateMs = now;
}

static void sendRequest(uint8_t command, uint8_t address, uint32_t now)
{
    uint8_t frame[4] = {
        0x04,
        (uint8_t)(command | address),
        0x00,
        0x00,
    };
    uint16_t checksum = (uint16_t)(0xFFFF - (frame[0] + frame[1]));
    frame[2] = (uint8_t)(checksum & 0xFF);
    frame[3] = (uint8_t)(checksum >> 8);
    uartWriteIBUS(frame, sizeof(frame));

    s_waiting = true;
    s_deadlineMs = now + IBUS_MASTER_TIMEOUT_MS;
}

static void startScan(uint32_t now)
{
    s_phase = IBUS_PHASE_SCAN_DISCOVER;
    s_scanAddress = 1;
    s_pollIndex = 0;
    s_waiting = false;
    s_nextActionMs = now;
}

static void advanceScan(uint32_t now)
{
    if (s_scanAddress >= 15) {
        s_phase = IBUS_PHASE_POLL;
        s_pollIndex = 0;
        s_waiting = false;
        s_nextActionMs = now + IBUS_MASTER_GAP_MS;
        return;
    }
    s_scanAddress++;
    s_phase = IBUS_PHASE_SCAN_DISCOVER;
    s_waiting = false;
    s_nextActionMs = now + IBUS_MASTER_GAP_MS;
}

static void advancePoll(uint32_t now)
{
    if (s_sensorCount == 0) {
        startScan(now);
        return;
    }
    for (uint8_t i = 0; i < s_sensorCount; i++) {
        s_pollIndex = (uint8_t)((s_pollIndex + 1) % s_sensorCount);
        if (s_sensors[s_pollIndex].present) {
            s_waiting = false;
            s_nextActionMs = now + IBUS_MASTER_GAP_MS;
            return;
        }
    }
    startScan(now);
}

static uint32_t payloadValue(const uint8_t *frame, uint8_t length)
{
    uint8_t dataLen = (uint8_t)(length - 4);
    if (dataLen > 4) {
        dataLen = 4;
    }
    uint32_t value = 0;
    for (uint8_t i = 0; i < dataLen; i++) {
        value |= (uint32_t)frame[2 + i] << (8 * i);
    }
    return value;
}

static void handleFrame(const uint8_t *frame, uint8_t length, uint32_t now)
{
    uint8_t command = frame[1] & 0xF0;
    uint8_t address = frame[1] & 0x0F;
    uint8_t dataLen = (uint8_t)(length - 4);

    if (command == IBUS_CMD_DISCOVER) {
        if (s_phase == IBUS_PHASE_SCAN_DISCOVER && address == s_scanAddress) {
            sendRequest(IBUS_CMD_SENSOR_TYPE, address, now);
            s_phase = IBUS_PHASE_SCAN_TYPE;
        }
        return;
    }

    if (command == IBUS_CMD_SENSOR_TYPE && dataLen >= 2) {
        storeType(address, frame[2], frame[3], now);
        if (s_phase == IBUS_PHASE_SCAN_TYPE && address == s_scanAddress) {
            sendRequest(IBUS_CMD_MEASUREMENT, address, now);
            s_phase = IBUS_PHASE_SCAN_MEASURE;
        }
        return;
    }

    if (command == IBUS_CMD_MEASUREMENT && dataLen >= 2) {
        storeValue(address, payloadValue(frame, length), now);
        if (s_phase == IBUS_PHASE_SCAN_MEASURE && address == s_scanAddress) {
            advanceScan(now);
        } else if (s_phase == IBUS_PHASE_POLL &&
                   s_sensorCount > 0 &&
                   address == s_sensors[s_pollIndex].address) {
            advancePoll(now);
        }
    }
}

static bool frameValid(const uint8_t *frame, uint8_t length)
{
    if (length < 4) {
        return false;
    }
    uint16_t sum = 0;
    for (uint8_t i = 0; i < length - 2; i++) {
        sum = (uint16_t)(sum + frame[i]);
    }
    uint16_t expected = (uint16_t)(0xFFFF - sum);
    uint16_t received = (uint16_t)(frame[length - 2] | (frame[length - 1] << 8));
    return expected == received;
}

static void rxByte(uint8_t byte)
{
    if (s_rxLen >= sizeof(s_rxBuf)) {
        memmove(s_rxBuf, s_rxBuf + 1, sizeof(s_rxBuf) - 1);
        s_rxLen--;
    }
    s_rxBuf[s_rxLen++] = byte;

    while (s_rxLen > 0) {
        uint8_t length = s_rxBuf[0];
        if (length < 4 || length > IBUS_MAX_FRAME_LEN) {
            memmove(s_rxBuf, s_rxBuf + 1, s_rxLen - 1);
            s_rxLen--;
            continue;
        }
        if (s_rxLen < length) {
            break;
        }
        if (!frameValid(s_rxBuf, length)) {
            memmove(s_rxBuf, s_rxBuf + 1, s_rxLen - 1);
            s_rxLen--;
            continue;
        }
        handleFrame(s_rxBuf, length, platformMillis());
        memmove(s_rxBuf, s_rxBuf + length, s_rxLen - length);
        s_rxLen -= length;
    }
}

static void drainUart(void)
{
    uint8_t buffer[IBUS_RX_BUF_LEN];
    int len;
    while ((len = uartReadIBUS(buffer, 0)) > 0) {
        for (int i = 0; i < len; i++) {
            rxByte(buffer[i]);
        }
    }
}

static void checkTimeout(uint32_t now)
{
    if (!s_waiting || (int32_t)(now - s_deadlineMs) < 0) {
        return;
    }
    s_waiting = false;
    if (s_phase == IBUS_PHASE_POLL) {
        advancePoll(now);
    } else {
        advanceScan(now);
    }
}

bool ibusMasterInit(void)
{
    memset(s_sensors, 0, sizeof(s_sensors));
    s_sensorCount = 0;
    s_rxLen = 0;
    s_pollIndex = 0;
    startScan(0);
    s_initialized = true;
    return true;
}

void ibusMasterProcess(void)
{
    if (!s_initialized) {
        return;
    }

    drainUart();
    uint32_t now = platformMillis();
    checkTimeout(now);

    if (s_waiting || (int32_t)(now - s_nextActionMs) < 0) {
        return;
    }

    if (s_phase == IBUS_PHASE_SCAN_DISCOVER) {
        sendRequest(IBUS_CMD_DISCOVER, s_scanAddress, now);
        return;
    }

    if (s_phase == IBUS_PHASE_POLL) {
        if (s_sensorCount == 0) {
            startScan(now);
            return;
        }
        for (uint8_t i = 0; i < s_sensorCount; i++) {
            if (s_sensors[s_pollIndex].present) {
                sendRequest(IBUS_CMD_MEASUREMENT,
                            s_sensors[s_pollIndex].address, now);
                return;
            }
            s_pollIndex = (uint8_t)((s_pollIndex + 1) % s_sensorCount);
        }
        startScan(now);
    }
}

uint8_t ibusMasterGetSensorCount(void)
{
    return s_sensorCount;
}

const ibusSensor_t *ibusMasterGetSensor(uint8_t index)
{
    return index < s_sensorCount ? &s_sensors[index] : NULL;
}

bool ibusMasterGetValue(uint8_t type, uint32_t *value)
{
    if (value == NULL) {
        return false;
    }
    for (uint8_t i = 0; i < s_sensorCount; i++) {
        if (s_sensors[i].present && s_sensors[i].valid &&
            s_sensors[i].type == type) {
            *value = s_sensors[i].value;
            return true;
        }
    }
    return false;
}

#else

bool ibusMasterInit(void) { return true; }
void ibusMasterProcess(void) {}
uint8_t ibusMasterGetSensorCount(void) { return 0; }
const ibusSensor_t *ibusMasterGetSensor(uint8_t index)
{
    (void)index;
    return NULL;
}
bool ibusMasterGetValue(uint8_t type, uint32_t *value)
{
    (void)type;
    (void)value;
    return false;
}

#endif
