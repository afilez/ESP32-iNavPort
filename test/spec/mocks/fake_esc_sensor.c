#include "fake_esc_sensor.h"

#include <stddef.h>

#include "sensors/esc_sensor.h"

static escSensorData_t s_data;

void fakeEscSensorReset(void)
{
    s_data.dataAge = ESC_DATA_INVALID;
    s_data.temperature = 0;
    s_data.voltage = 0;
    s_data.current = 0;
    s_data.rpm = 0;
}

void fakeEscSensorSet(uint16_t voltage01V, int32_t current, uint8_t dataAge)
{
    s_data.voltage = (int16_t)voltage01V;
    s_data.current = current;
    s_data.dataAge = dataAge;
}

void fakeEscSensorSetAge(uint8_t dataAge)
{
    s_data.dataAge = dataAge;
}

escSensorData_t *escSensorGetData(void)
{
    if (s_data.dataAge >= ESC_DATA_INVALID) {
        return NULL;
    }
    return &s_data;
}
