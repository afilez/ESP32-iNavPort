/*
 * IBUS ESC-side master.
 *
 * The bridge is the upstream master on the ESC/sensor chain.  It emits a
 * 32-byte servo frame every 7 ms (0x20 0x40, 14 little-endian channels, 16-bit
 * checksum) and uses the remaining time to scan addresses 1..15 and poll the
 * EXTV sensor (type 0x03) for pack voltage.  Nothing here blocks: UART frames
 * are consumed with a zero timeout and request expiry is driven by the caller's
 * periodic tick.
 */

#include "ibus_esc.h"

#include <stddef.h>
#include <string.h>

#include "platform.h"
#include "uart/serial_port.h"

#define IBUS_ESC_FRAME_MS           7
#define IBUS_ESC_POLL_MS            100
#define IBUS_ESC_TIMEOUT_MS         500
#define IBUS_ESC_REQUEST_DELAY_MS   3
#define IBUS_ESC_REQUEST_TIMEOUT_MS 4
#define IBUS_ESC_RX_IDLE_US         300
#define IBUS_ESC_RC_FAILSAFE_MS     100
#define IBUS_ESC_THROTTLE_CHANNEL   3
#define IBUS_ESC_ARM_CHANNEL        5
#define IBUS_ESC_THROTTLE_ZERO_US   1000
#define IBUS_ESC_PWM_FAILSAFE_US    1500

#define IBUS_ESC_HEADER_LEN    2
#define IBUS_ESC_SERVO_CHANNELS 14
#define IBUS_ESC_FRAME_LEN     32
#define IBUS_ESC_REQUEST_LEN   4
#define IBUS_ESC_MAX_FRAME_LEN 32
#define IBUS_ESC_RX_BUF_LEN    64
#define IBUS_ESC_SCAN_LAST     15
#define IBUS_ESC_TYPE_EXTV     0x03

typedef enum {
    IBUS_ESC_PHASE_SCAN_DISCOVER,
    IBUS_ESC_PHASE_SCAN_TYPE,
    IBUS_ESC_PHASE_SCAN_MEASURE,
    IBUS_ESC_PHASE_POLL
} ibusEscPhase_t;

static uint8_t s_rxBuf[IBUS_ESC_RX_BUF_LEN];
static uint8_t s_rxLen;

static uint8_t s_echo[IBUS_ESC_FRAME_LEN];
static uint8_t s_echoLen;
static uint8_t s_echoPos;
static bool s_echoActive;
static uint32_t s_lastRxUs;

static ibusEscPhase_t s_phase;
static uint8_t s_scanAddress;
static uint8_t s_extvAddress;

static bool s_waiting;
static uint32_t s_requestStartMs;
static bool s_exchangeUsed;
static uint32_t s_nextServoMs;
static uint32_t s_nextRequestMs;
static uint32_t s_nextPollMs;

static uint16_t s_voltage01V;
static bool s_voltageValid;
static uint32_t s_voltageLastMs;

static bool s_initialized;
static uint8_t s_portIdentifier = (uint8_t)SERIAL_PORT_NONE;

static bool timeReached(uint32_t now, uint32_t deadline)
{
    return (uint32_t)(now - deadline) < 0x80000000u;
}

static bool busIdle(void)
{
    return (uint32_t)(platformMicros() - s_lastRxUs) >=
           IBUS_ESC_RX_IDLE_US;
}

static void startScan(uint32_t now)
{
    s_phase = IBUS_ESC_PHASE_SCAN_DISCOVER;
    s_scanAddress = 1;
    s_waiting = false;
    s_nextRequestMs = now;
    s_nextPollMs = now;
}

static void enterPoll(uint32_t now)
{
    s_phase = IBUS_ESC_PHASE_POLL;
    s_waiting = false;
    s_nextPollMs = now + IBUS_ESC_POLL_MS;
}

static void advanceScan(uint32_t now)
{
    if (s_extvAddress != 0) {
        enterPoll(now);
        return;
    }
    if (s_scanAddress >= IBUS_ESC_SCAN_LAST) {
        s_scanAddress = 1;
    } else {
        s_scanAddress++;
    }
    s_phase = IBUS_ESC_PHASE_SCAN_DISCOVER;
    s_waiting = false;
    s_nextRequestMs = now;
}

static void onRequestTimeout(uint32_t now)
{
    switch (s_phase) {
    case IBUS_ESC_PHASE_SCAN_DISCOVER:
        s_phase = IBUS_ESC_PHASE_SCAN_TYPE;
        s_nextRequestMs = now;
        break;
    case IBUS_ESC_PHASE_SCAN_TYPE:
    case IBUS_ESC_PHASE_SCAN_MEASURE:
        advanceScan(now);
        break;
    case IBUS_ESC_PHASE_POLL:
        s_nextPollMs = now + IBUS_ESC_POLL_MS;
        break;
    default:
        break;
    }
}

static void noteType(uint8_t address, uint8_t type, uint32_t now)
{
    if (s_extvAddress == 0 && type == IBUS_ESC_TYPE_EXTV) {
        s_extvAddress = address;
        s_voltageLastMs = now;
    }
}

static void storeMeasurement(uint8_t address, const uint8_t *frame,
                             uint32_t now)
{
    if (s_extvAddress == 0 || address != s_extvAddress) {
        return;
    }
    s_voltage01V = (uint16_t)(frame[2] | ((uint16_t)frame[3] << 8));
    s_voltageValid = true;
    s_voltageLastMs = now;
}

static void handleFrame(const uint8_t *frame, uint8_t length, uint32_t now)
{
    uint8_t command = frame[1] & 0xF0;
    uint8_t address = frame[1] & 0x0F;

    if (length == 4) {
        if (command == 0x80 &&
            s_phase == IBUS_ESC_PHASE_SCAN_DISCOVER &&
            address == s_scanAddress) {
            s_phase = IBUS_ESC_PHASE_SCAN_TYPE;
            s_waiting = false;
            s_nextRequestMs = now;
        }
        return;
    }

    if (length != 6) {
        return;
    }

    if (command == 0x90) {
        noteType(address, frame[2], now);
        if (s_phase == IBUS_ESC_PHASE_SCAN_TYPE && address == s_scanAddress) {
            s_phase = IBUS_ESC_PHASE_SCAN_MEASURE;
            s_waiting = false;
            s_nextRequestMs = now;
        }
        return;
    }

    if (command == 0xA0) {
        storeMeasurement(address, frame, now);
        if (s_phase == IBUS_ESC_PHASE_SCAN_MEASURE &&
            address == s_scanAddress) {
            advanceScan(now);
        }
    }
}

static bool frameValid(const uint8_t *frame, uint8_t length)
{
    uint16_t sum = 0;
    for (uint8_t i = 0; i < (uint8_t)(length - 2); i++) {
        sum = (uint16_t)(sum + frame[i]);
    }
    uint16_t expected = (uint16_t)(0xFFFF - sum);
    uint16_t received =
        (uint16_t)(frame[length - 2] | ((uint16_t)frame[length - 1] << 8));
    return expected == received;
}

static void parseByte(uint8_t byte)
{
    if (s_rxLen >= sizeof(s_rxBuf)) {
        memmove(s_rxBuf, s_rxBuf + 1, sizeof(s_rxBuf) - 1);
        s_rxLen--;
    }
    s_rxBuf[s_rxLen++] = byte;

    while (s_rxLen > 0) {
        uint8_t length = s_rxBuf[0];
        if (length < 4 || length > IBUS_ESC_MAX_FRAME_LEN) {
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
        s_rxLen = (uint8_t)(s_rxLen - length);
    }
}

static void consumeRxByte(uint8_t byte)
{
    if (!s_echoActive) {
        parseByte(byte);
        return;
    }

    if (byte == s_echo[s_echoPos]) {
        s_echoPos++;
        if (s_echoPos >= s_echoLen) {
            s_echoActive = false;
        }
        return;
    }

    s_echoActive = false;
    for (uint8_t i = 0; i < s_echoPos; i++) {
        parseByte(s_echo[i]);
    }
    parseByte(byte);
}

static void drainUart(void)
{
    uint8_t buffer[IBUS_ESC_RX_BUF_LEN];
    int len;

    while ((len = serialRead(s_portIdentifier, buffer,
                             sizeof(buffer), 0)) > 0) {
        for (int i = 0; i < len; i++) {
            s_lastRxUs = platformMicros();
            consumeRxByte(buffer[i]);
        }
    }
}

static uint16_t clampPulse(uint16_t us)
{
    if (us < RC_CHANNEL_MIN_US) {
        return RC_CHANNEL_MIN_US;
    }
    if (us > RC_CHANNEL_MAX_US) {
        return RC_CHANNEL_MAX_US;
    }
    return us;
}

/*
 * iBUS servo frames are wire-ordered A, E, T, R (channel 3 is throttle).  The
 * canonical rcChannels_t is iNav A, E, R, T, so the first four slots are
 * reordered when emulating the receiver; auxiliary slots are positional.
 */
static uint16_t frameChannelUs(const rcChannels_t *channels, uint8_t index)
{
    switch (index) {
    case 0:
        return channels->channel[RC_CHANNEL_ROLL].data;
    case 1:
        return channels->channel[RC_CHANNEL_PITCH].data;
    case 2:
        return channels->channel[RC_CHANNEL_THROTTLE].data;
    case 3:
        return channels->channel[RC_CHANNEL_YAW].data;
    default:
        return channels->channel[index].data;
    }
}

static void buildServoFrame(const rcChannels_t *channels, bool armed,
                            uint32_t now, uint8_t frame[IBUS_ESC_FRAME_LEN])
{
    uint16_t values[IBUS_ESC_SERVO_CHANNELS];
    bool failsafe = channels == NULL || !channels->valid ||
                    (uint32_t)(now - channels->lastUpdateMs) >
                        IBUS_ESC_RC_FAILSAFE_MS;
    uint8_t throttle = (uint8_t)(IBUS_ESC_THROTTLE_CHANNEL - 1);
    uint8_t arm = (uint8_t)(IBUS_ESC_ARM_CHANNEL - 1);

    if (failsafe) {
        for (uint8_t i = 0; i < IBUS_ESC_SERVO_CHANNELS; i++) {
            values[i] = IBUS_ESC_PWM_FAILSAFE_US;
        }
        if (throttle < IBUS_ESC_SERVO_CHANNELS) {
            values[throttle] = IBUS_ESC_THROTTLE_ZERO_US;
        }
        if (arm < IBUS_ESC_SERVO_CHANNELS) {
            values[arm] = RC_CHANNEL_MIN_US;
        }
    } else {
        for (uint8_t i = 0; i < IBUS_ESC_SERVO_CHANNELS; i++) {
            values[i] = clampPulse(frameChannelUs(channels, i));
        }
        if (!armed && throttle < IBUS_ESC_SERVO_CHANNELS) {
            values[throttle] = IBUS_ESC_THROTTLE_ZERO_US;
        }
    }

    frame[0] = 0x20;
    frame[1] = 0x40;
    for (uint8_t i = 0; i < IBUS_ESC_SERVO_CHANNELS; i++) {
        frame[2 + i * 2] = (uint8_t)(values[i] & 0xFF);
        frame[3 + i * 2] = (uint8_t)(values[i] >> 8);
    }

    uint16_t sum = 0;
    for (uint8_t i = 0; i < IBUS_ESC_FRAME_LEN - 2; i++) {
        sum = (uint16_t)(sum + frame[i]);
    }
    uint16_t checksum = (uint16_t)(0xFFFF - sum);
    frame[IBUS_ESC_FRAME_LEN - 2] = (uint8_t)(checksum & 0xFF);
    frame[IBUS_ESC_FRAME_LEN - 1] = (uint8_t)(checksum >> 8);
}

static void sendServoFrame(const rcChannels_t *channels, bool armed,
                           uint32_t now)
{
    uint8_t frame[IBUS_ESC_FRAME_LEN];

    s_nextServoMs = now + IBUS_ESC_FRAME_MS;
    if (s_waiting) {
        onRequestTimeout(now);
    }
    s_waiting = false;
    s_exchangeUsed = false;

    if (!busIdle()) {
        return;
    }

    buildServoFrame(channels, armed, now, frame);
    int written = serialWrite(s_portIdentifier, frame, IBUS_ESC_FRAME_LEN);
    if (written == IBUS_ESC_FRAME_LEN) {
        memcpy(s_echo, frame, IBUS_ESC_FRAME_LEN);
        s_echoLen = IBUS_ESC_FRAME_LEN;
        s_echoPos = 0;
        s_echoActive = true;
    } else {
        s_echoActive = false;
    }

    s_nextRequestMs = now + IBUS_ESC_REQUEST_DELAY_MS;
}

static void sendRequest(uint8_t command, uint8_t address, uint32_t now)
{
    uint8_t frame[IBUS_ESC_REQUEST_LEN];
    frame[0] = IBUS_ESC_REQUEST_LEN;
    frame[1] = (uint8_t)(command | address);
    uint16_t checksum = (uint16_t)(0xFFFF - (frame[0] + frame[1]));
    frame[2] = (uint8_t)(checksum & 0xFF);
    frame[3] = (uint8_t)(checksum >> 8);

    (void)serialWrite(s_portIdentifier, frame, IBUS_ESC_REQUEST_LEN);

    s_waiting = true;
    s_exchangeUsed = true;
    s_requestStartMs = now;
}

static void sendRequestIfDue(uint32_t now)
{
    if (s_waiting || s_exchangeUsed || !timeReached(now, s_nextRequestMs)) {
        return;
    }

    switch (s_phase) {
    case IBUS_ESC_PHASE_SCAN_DISCOVER:
        if (!busIdle()) {
            return;
        }
        sendRequest(0x80, s_scanAddress, now);
        break;
    case IBUS_ESC_PHASE_SCAN_TYPE:
        if (!busIdle()) {
            return;
        }
        sendRequest(0x90, s_scanAddress, now);
        break;
    case IBUS_ESC_PHASE_SCAN_MEASURE:
        if (!busIdle()) {
            return;
        }
        sendRequest(0xA0, s_scanAddress, now);
        break;
    case IBUS_ESC_PHASE_POLL:
        if (s_extvAddress == 0 || !timeReached(now, s_nextPollMs)) {
            return;
        }
        if (!busIdle()) {
            return;
        }
        sendRequest(0xA0, s_extvAddress, now);
        s_nextPollMs = now + IBUS_ESC_POLL_MS;
        break;
    default:
        break;
    }
}

bool ibusEscInit(void)
{
    uint32_t now = platformMillis();
    serialPortUsage_t *usage;

    s_initialized = false;
    s_portIdentifier = (uint8_t)SERIAL_PORT_NONE;

    usage = serialFindFirstByFunction(PORT_FUNCTION_IBUS_MASTER);
    if (usage == NULL) {
        return false;
    }
    s_portIdentifier = usage->identifier;

    memset(s_rxBuf, 0, sizeof(s_rxBuf));
    s_rxLen = 0;
    memset(s_echo, 0, sizeof(s_echo));
    s_echoLen = 0;
    s_echoPos = 0;
    s_echoActive = false;
    s_lastRxUs = platformMicros();

    s_extvAddress = 0;
    s_voltage01V = 0;
    s_voltageValid = false;
    s_voltageLastMs = 0;
    s_waiting = false;
    s_exchangeUsed = false;

    startScan(now);
    s_nextServoMs = now + IBUS_ESC_FRAME_MS;
    s_nextRequestMs = s_nextServoMs;

    s_initialized = true;
    return true;
}

void ibusEscProcess(const rcChannels_t *channels, bool armed)
{
    if (!s_initialized) {
        return;
    }

    drainUart();
    uint32_t now = platformMillis();

    if (s_waiting &&
        (uint32_t)(now - s_requestStartMs) >=
            IBUS_ESC_REQUEST_TIMEOUT_MS) {
        s_waiting = false;
        onRequestTimeout(now);
    }

    if (s_extvAddress != 0 &&
        (uint32_t)(now - s_voltageLastMs) >= IBUS_ESC_TIMEOUT_MS) {
        s_voltageValid = false;
        s_extvAddress = 0;
        startScan(now);
    }

    if (timeReached(now, s_nextServoMs)) {
        sendServoFrame(channels, armed, now);
        return;
    }

    sendRequestIfDue(now);
}

bool ibusEscGetVoltage(ibusEscVoltage_t *out)
{
    if (out == NULL || !s_voltageValid) {
        return false;
    }
    out->voltage01V = s_voltage01V;
    out->valid = true;
    out->lastUpdateMs = s_voltageLastMs;
    return true;
}
