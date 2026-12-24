/*
 * iNav-compatible ESC telemetry receiver.
 *
 * Provenance: iNav 8.0.0 src/main/sensors/esc_sensor.c:54-293.
 *
 * The iNav state machine is preserved.  ESC_SENSOR_READY normally calls
 * pwmRequestMotorTelemetry(); this board drives PWM ESCs and has no DSHOT
 * output, so the link is listen-only and no request is sent.  The timeout path
 * still ages the last sample exactly as iNav does.
 */
#include "sensors/esc_sensor.h"

#include <stddef.h>

#include "platform.h"
#include "uart/serial_port.h"

#define ESC_BOOTTIME_MS        5000
#define ESC_REQUEST_TIMEOUT_MS 50
#define ESC_TELEMETRY_FRAME    10
/* iNav mixer.c defaults motorPoleCount to SETTING_MOTOR_POLES_DEFAULT (14).
 * The owner getter is weak so reduced links without the configuration module
 * keep the same default. */
#define ESC_DEFAULT_MOTOR_POLES 14u
#define ESC_MIN_MOTOR_POLES     4u

extern uint8_t legacyMotorPoles(void) __attribute__((weak));

typedef enum {
    ESC_SENSOR_WAIT_STARTUP = 0,
    ESC_SENSOR_READY,
    ESC_SENSOR_WAITING
} escSensorState_t;

typedef enum {
    ESC_SENSOR_FRAME_PENDING,
    ESC_SENSOR_FRAME_COMPLETE,
    ESC_SENSOR_FRAME_FAILED
} escSensorFrameStatus_t;

static int s_portIdentifier = SERIAL_PORT_NONE;
static bool s_initialized;
static escSensorState_t s_state;
static uint32_t s_startMs;
static uint32_t s_triggerMs;
static uint8_t s_buffer[ESC_TELEMETRY_FRAME];
static uint8_t s_bufferPosition;
static escSensorData_t s_data;

/* iNav common/crc.c:145-158: CRC8 with polynomial 0x07 and init 0. */
static uint8_t crc8Update(uint8_t crc, const uint8_t *data, uint32_t length)
{
    while (length-- > 0u) {
        crc ^= *data++;
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc & 0x80u) != 0u ? (uint8_t)((crc << 1) ^ 0x07u)
                                      : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

static uint8_t normalizeMotorPoles(uint8_t motorPoles)
{
    return motorPoles >= ESC_MIN_MOTOR_POLES ? motorPoles
                                             : ESC_DEFAULT_MOTOR_POLES;
}

static uint8_t effectiveMotorPoles(void)
{
    if (legacyMotorPoles != NULL) {
        return normalizeMotorPoles(legacyMotorPoles());
    }
    return ESC_DEFAULT_MOTOR_POLES;
}

/* iNav esc_sensor.c computeRpm() rounds erpm * ERPM_PER_LSB / (poles / 2)
 * with lrintf semantics: nearest integer, ties to even.  Compute that exact
 * result with integer arithmetic; negative results wrap as uint32_t. */
uint32_t escSensorComputeRpmForPoles(int16_t erpm, uint8_t motorPoles)
{
    const uint8_t poles = normalizeMotorPoles(motorPoles);
    const uint64_t divisor = (uint64_t)(poles / 2u);
    const int64_t numerator = (int64_t)erpm * (int64_t)ERPM_PER_LSB;
    const bool negative = numerator < 0;
    const uint64_t magnitude = negative ? (uint64_t)(-numerator)
                                        : (uint64_t)numerator;
    uint64_t quotient = magnitude / divisor;
    const uint64_t remainder = magnitude % divisor;
    const uint64_t twiceRemainder = remainder * 2u;
    int64_t signedQuotient;

    if (twiceRemainder > divisor ||
        (twiceRemainder == divisor && (quotient & 1u) != 0u)) {
        quotient += 1u;
    }
    signedQuotient = negative ? -(int64_t)quotient : (int64_t)quotient;
    return (uint32_t)signedQuotient;
}

uint32_t computeRpm(int16_t erpm)
{
    return escSensorComputeRpmForPoles(erpm, effectiveMotorPoles());
}

static void increaseDataAge(void)
{
    if (s_data.dataAge < ESC_DATA_INVALID) {
        s_data.dataAge++;
    }
}

static escSensorFrameStatus_t decodeFrame(void)
{
    uint8_t chunk[16];
    int read;

    while ((read = serialRead((uint8_t)s_portIdentifier, chunk,
                              (int)sizeof(chunk), 0)) > 0) {
        for (int i = 0; i < read; ++i) {
            if (s_bufferPosition < ESC_TELEMETRY_FRAME) {
                s_buffer[s_bufferPosition++] = chunk[i];
            }
        }
    }

    if (s_bufferPosition < ESC_TELEMETRY_FRAME) {
        return ESC_SENSOR_FRAME_PENDING;
    }

    if (crc8Update(0u, s_buffer, ESC_TELEMETRY_FRAME - 1u) !=
        s_buffer[ESC_TELEMETRY_FRAME - 1u]) {
        return ESC_SENSOR_FRAME_FAILED;
    }

    s_data.dataAge = 0u;
    s_data.temperature = s_buffer[0];
    s_data.voltage =
        (int16_t)(((uint16_t)s_buffer[1] << 8) | s_buffer[2]);
    s_data.current =
        (int32_t)(((uint16_t)s_buffer[3] << 8) | s_buffer[4]);
    s_data.rpm = computeRpm((int16_t)(((uint16_t)s_buffer[7] << 8) |
                                      s_buffer[8]));
    return ESC_SENSOR_FRAME_COMPLETE;
}

bool escSensorInitialize(void)
{
    serialPortUsage_t *usage;

    s_initialized = false;
    s_portIdentifier = SERIAL_PORT_NONE;
    s_state = ESC_SENSOR_WAIT_STARTUP;
    s_startMs = platformMillis();
    s_triggerMs = 0u;
    s_bufferPosition = 0u;
    s_data.dataAge = ESC_DATA_INVALID;
    s_data.temperature = 0;
    s_data.voltage = 0;
    s_data.current = 0;
    s_data.rpm = 0u;

    usage = serialFindFirstByFunction(PORT_FUNCTION_ESC_SENSOR);
    if (usage == NULL || usage->handle == SERIAL_PORT_NONE) {
        return false;
    }
    s_portIdentifier = usage->identifier;
    s_initialized = true;
    return true;
}

bool escSensorInit(void)
{
    return escSensorInitialize();
}

void escSensorUpdate(uint32_t nowMs)
{
    if (!s_initialized) {
        return;
    }

    switch (s_state) {
    case ESC_SENSOR_WAIT_STARTUP:
        if ((uint32_t)(nowMs - s_startMs) >= ESC_BOOTTIME_MS) {
            s_state = ESC_SENSOR_READY;
        }
        break;

    case ESC_SENSOR_READY:
        s_bufferPosition = 0u;
        s_triggerMs = nowMs;
        s_state = ESC_SENSOR_WAITING;
        break;

    case ESC_SENSOR_WAITING:
        if ((uint32_t)(nowMs - s_triggerMs) >= ESC_REQUEST_TIMEOUT_MS) {
            increaseDataAge();
            s_state = ESC_SENSOR_READY;
            break;
        }
        switch (decodeFrame()) {
        case ESC_SENSOR_FRAME_COMPLETE:
            s_state = ESC_SENSOR_READY;
            break;
        case ESC_SENSOR_FRAME_FAILED:
            increaseDataAge();
            s_state = ESC_SENSOR_READY;
            break;
        case ESC_SENSOR_FRAME_PENDING:
        default:
            break;
        }
        break;
    }
}

escSensorData_t *escSensorGetData(void)
{
    if (!s_initialized || s_data.dataAge >= ESC_DATA_INVALID) {
        return NULL;
    }
    return &s_data;
}

escSensorData_t *getEscTelemetry(uint8_t esc)
{
    if (esc != 0u) {
        return NULL;
    }
    return &s_data;
}
