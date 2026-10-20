/*
 * MSP Airspeed Sensor Implementation
 *
 * Read airspeed data from MSP protocol airspeed sensor.
 * Command: MSP2_SENSOR_AIRSPEED (0x1F06)
 */

#include "msp_sensor.h"
#include "msp_protocol.h"
#include "platform.h"
#include <string.h>
#include <math.h>

#define PITOT_CALIBRATION_WINDOW_MS   4000      /* iNav CALIBRATING_PITOT_TIME_MS */
#define PITOT_CALIBRATION_STDDEV_PA   (101325.0f * 0.00001f)
#define PITOT_STREAM_TIMEOUT_MS       500       /* iNav MSP_PITOT_TIMEOUT_MS */

typedef struct {
    float diffPressurePa;
    int16_t temperatureCentiC;
    bool valid;
    uint32_t lastUpdateMs;
    bool calibrated;
    bool calibrating;
    uint32_t calibrationStartMs;
    uint32_t calibrationSamples;
    float calibrationMean;
    float calibrationM2;
    float pressureZero;
} mspSensorData_t;

static mspSensorData_t s_sensorData;

static void updateZeroCalibration(float diffPressurePa, uint32_t nowMs) {
    if (s_sensorData.calibrated) {
        return;
    }

    if (!s_sensorData.calibrating) {
        s_sensorData.calibrating = true;
        s_sensorData.calibrationStartMs = nowMs;
        s_sensorData.calibrationSamples = 0;
        s_sensorData.calibrationMean = 0.0f;
        s_sensorData.calibrationM2 = 0.0f;
    }

    s_sensorData.calibrationSamples++;
    float delta = diffPressurePa - s_sensorData.calibrationMean;
    s_sensorData.calibrationMean += delta / (float)s_sensorData.calibrationSamples;
    s_sensorData.calibrationM2 += delta * (diffPressurePa - s_sensorData.calibrationMean);

    if ((uint32_t)(nowMs - s_sensorData.calibrationStartMs) <= PITOT_CALIBRATION_WINDOW_MS) {
        return;
    }

    float variance = s_sensorData.calibrationSamples > 1
        ? s_sensorData.calibrationM2 / (float)(s_sensorData.calibrationSamples - 1)
        : 0.0f;

    if (sqrtf(variance) > PITOT_CALIBRATION_STDDEV_PA) {
        s_sensorData.calibrationStartMs = nowMs;
        s_sensorData.calibrationSamples = 0;
        s_sensorData.calibrationMean = 0.0f;
        s_sensorData.calibrationM2 = 0.0f;
    } else {
        s_sensorData.pressureZero = s_sensorData.calibrationMean;
        s_sensorData.calibrated = true;
        s_sensorData.calibrating = false;
    }
}

bool mspSensorInit(void) {
    memset(&s_sensorData, 0, sizeof(s_sensorData));
    return true;
}

void mspSensorProcess(void) {
    if (mspGetState() != MSP_STATE_COMMAND_RECEIVED) {
        return;
    }

    const mspPacket_t *packet = mspGetPacket();
    if (packet->cmd == MSP2_SENSOR_AIRSPEED &&
        packet->dataSize >= sizeof(mspSensorAirspeedMessage_t)) {
        mspSensorAirspeedMessage_t message;
        memcpy(&message, packet->payload, sizeof(message));

        uint32_t nowMs = platformMillis();

        s_sensorData.diffPressurePa = message.diffPressurePa;
        s_sensorData.temperatureCentiC = message.temperature;
        s_sensorData.lastUpdateMs = nowMs;
        s_sensorData.valid = true;

        updateZeroCalibration(message.diffPressurePa, nowMs);
    }
    mspPacketReset();
}

float mspSensorGetDiffPressure(void) {
    return s_sensorData.diffPressurePa;
}

int16_t mspSensorGetTemperature(void) {
    return s_sensorData.temperatureCentiC;
}

bool mspSensorIsValid(void) {
    if (!s_sensorData.valid) {
        return false;
    }
    return (uint32_t)(platformMillis() - s_sensorData.lastUpdateMs) <= PITOT_STREAM_TIMEOUT_MS;
}

bool mspSensorIsCalibrated(void) {
    return s_sensorData.calibrated;
}

float mspSensorGetPressureZero(void) {
    return s_sensorData.pressureZero;
}

uint32_t mspSensorGetAgeMs(void) {
    if (!s_sensorData.valid) {
        return 0;
    }
    return (uint32_t)(platformMillis() - s_sensorData.lastUpdateMs);
}

float mspSensorCalculateAirspeedCms(int32_t pressurePa, float scale) {
    /* Convert pressure to airspeed using Bernoulli equation */
    /* IAS = sqrt(2 * dp / rho) * scale * 100 (cm/s) */
    /* rho = 1.225 kg/m^3 (standard sea level) */
    float dp = pressurePa / 10000.0f;
    float rho = 1.225f;
    if (dp <= 0) {
        return 0.0f;
    }
    float speed = sqrtf(2.0f * dp / rho) * scale * 100.0f;
    return speed;
}
