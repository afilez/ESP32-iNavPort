/* IBUS telemetry API */

#pragma once

#include <stdbool.h>
#include <float.h>

bool ibusInit(void);
void ibusProcess(void);
void ibusUpdateAirspeed(float airspeedKmh, float airspeedMps);
bool ibusHasValidReading(void);
float ibusGetAirspeedKmh(void);
