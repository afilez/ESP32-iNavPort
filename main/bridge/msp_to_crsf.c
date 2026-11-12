/*
 * Bridge layer - MSP sensor data to CRSF telemetry frames
 *
 * Converts airspeed sensor readings from MSP protocol into
 * CRSF telemetry frames for wireless transmission to ground station.
 */
#include "../protocol/msp/msp_sensor.h"
#include "../protocol/crsf/crsf_protocol.h"

#include <math.h>
#include <stdint.h>

#define AIRSPEED_SCALE_MPS_TO_CMS         100.0f
#define AIRSPEED_SCALE_CMS_TO_KMH         3.6f
#define AIRSPEED_SCALE_MPS_TO_KMH         3.6f
#define AIRSPEED_SCALE_KMH_TO_MPS         (1.0f / 3.6f)

static bool s_sensorValid;
static float s_airspeedKmh;
static float s_airspeedMps;
static float s_airspeedCms;

static uint8_t s_crc = 0;

static uint8_t calculate_crc(const uint8_t *data, uint8_t len) {
    uint8_t crc = 0;
    for (int i = 0; i < len; i++) {
        crc ^= data[i];
        for (int j = 0; j < 8; j++) {
            if (crc & 0x80) {
                crc = (crc << 1) ^ 0xD5;
            } else {
                crc = crc << 1;
            }
        }
    }
    return crc;
}

bool bridgeMspToCrsfInitialize(void) {
    s_sensorValid = false;
    s_airspeedKmh = 0.0f;
    s_airspeedMps = 0.0f;
    s_airspeedCms = 0.0f;
    s_crc = 0;
    return true;
}

static void updateAirspeedData(void) {
    if (!mspSensorIsValid() || !mspSensorIsCalibrated()) {
        s_sensorValid = false;
        return;
    }

    float dp = fabsf(mspSensorGetDiffPressure() - mspSensorGetPressureZero());
    s_sensorValid = true;

    float rho = 1.225f;

    if (dp <= 0.0f) {
        s_airspeedKmh = 0.0f;
        s_airspeedMps = 0.0f;
        s_airspeedCms = 0.0f;
        return;
    }

    float speed = sqrtf(2.0f * dp / rho);
    s_airspeedMps = speed;
    s_airspeedCms = speed * AIRSPEED_SCALE_MPS_TO_CMS;
    s_airspeedKmh = speed * AIRSPEED_SCALE_MPS_TO_KMH;
}

void bridgeMspToCrsfProcess(void) {
    mspSensorProcess();
    mspSensorUpdate();
    updateAirspeedData();
}

float bridgeGetAirspeedKmh(void) {
    return s_airspeedKmh;
}

float bridgeGetAirspeedMps(void) {
    return s_airspeedMps;
}

float bridgeGetAirspeedCms(void) {
    return s_airspeedCms;
}

bool bridgeHasValidReading(void) {
    return s_sensorValid;
}
