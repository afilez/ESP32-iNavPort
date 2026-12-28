/*
 * Bridge layer - MSP sensor data to CRSF telemetry frames
 *
 * Converts airspeed sensor readings from MSP protocol into CRSF telemetry
 * frames for wireless transmission to ground station.  The 100 Hz path is
 * integer-only (performance-audit section 5.3); float getters live in
 * msp_to_crsf_compat.c for cold/test consumers.
 */
#include "../protocol/msp/msp_sensor.h"
#include "../protocol/crsf/crsf_protocol.h"

#include <stdint.h>

#include "math/div64.h"

static bool s_sensorValid;
static int32_t s_airspeedCms;
static uint16_t s_airspeedKmhX10;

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
    s_airspeedCms = 0;
    s_airspeedKmhX10 = 0;
    s_crc = 0;
    return true;
}

static void updateAirspeedData(void) {
    int32_t dpMpa;
    int32_t cms;
    int32_t kmhX10;

    if (!mspSensorIsValid() || !mspSensorIsCalibrated()) {
        s_sensorValid = false;
        return;
    }

    dpMpa = mspSensorGetDiffPressureMpa() - mspSensorGetPressureZeroMpa();
    if (dpMpa < 0) {
        dpMpa = -dpMpa;
    }
    s_sensorValid = true;

    if (dpMpa <= 0) {
        s_airspeedCms = 0;
        s_airspeedKmhX10 = 0;
        return;
    }

    cms = mspSensorAirspeedCmsFromDpMpa(dpMpa);
    /* km/h = cm/s * 0.036, so 0.1 km/h = cm/s * 9/25, rounded half up.
     * cms is non-negative and 18*cms+25 fits int32; exact reciprocal /50. */
    kmhX10 = fcDivS32By50(18 * cms + 25);
    if (kmhX10 > 0xFFFF) {
        kmhX10 = 0xFFFF;
    }
    s_airspeedCms = cms;
    s_airspeedKmhX10 = (uint16_t)kmhX10;
}

void bridgeMspToCrsfProcess(void) {
    mspSensorProcess();
    mspSensorUpdate();
    updateAirspeedData();
}

int32_t bridgeGetAirspeedCmsInt(void) {
    return s_airspeedCms;
}

uint16_t bridgeGetAirspeedKmhX10(void) {
    return s_airspeedKmhX10;
}

bool bridgeHasValidReading(void) {
    return s_sensorValid;
}
