/*
 * MSP Airspeed Sensor Implementation
 *
 * Read airspeed data from MSP protocol airspeed sensor.
 * Command: MSP2_SENSOR_AIRSPEED (0x1F06)
 */

#include "msp_sensor.h"
#include "msp_protocol.h"
#include <string.h>

typedef struct {
    int32_t diffPressurePa;
    int32_t temperatureK;
    bool valid;
    uint32_t lastUpdateMs;
} mspSensorData_t;

static mspSensorData_t s_sensorData;

bool mspSensorInit(void) {
    memset(&s_sensorData, 0, sizeof(s_sensorData));
    return true;
}

void mspSensorProcess(void) {
    const mspPacket_t *packet = mspGetPacket();
    if (packet == NULL) {
        return;
    }

    if (packet->cmd == MSP2_SENSOR_AIRSPEED) {
        if (packet->dataSize >= sizeof(mspSensorAirspeedMessage_t)) {
            mspSensorAirspeedMessage_t *data = (mspSensorAirspeedMessage_t *)packet->payload;
            s_sensorData.diffPressurePa = data->diffPressurePa;
            s_sensorData.temperatureK = data->temperatureK;
            s_sensorData.valid = true;
            s_sensorData.lastUpdateMs = 0;
            mspPacketReset();
        }
    }
}

int32_t mspSensorGetDiffPressure(void) {
    return s_sensorData.diffPressurePa;
}

int32_t mspSensorGetTemperature(void) {
    return s_sensorData.temperatureK;
}

bool mspSensorIsValid(void) {
    return s_sensorData.valid;
}

uint32_t mspSensorGetAgeMs(void) {
    return 0;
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
