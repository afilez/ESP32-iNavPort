/*
 * Jeti Ex Telemetry encoder, sensor table and description/value state core.
 *
 * Ports iNav 8.0 src/main/telemetry/jetiexbus.c (sensor table, text/value
 * message builders, GPS compression and description/value state core).
 * Shared EX Bus constants and both CRC helpers live in
 * protocol/jeti/jeti_exbus_protocol.h.
 *
 * Contract: docs/fc/components/p5-jeti-ex-telemetry.md.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#define JETI_EX_SENSOR_COUNT 24
#define DECIMAL_MASK(decimals) ((uint8_t)((decimals) << 5))

typedef enum {
    EX_TYPE_6b = 0,
    EX_TYPE_14b = 1,
    EX_TYPE_22b = 4,
    EX_TYPE_DT = 5,
    EX_TYPE_30b = 8,
    EX_TYPE_GPS = 9,
    EX_TYPE_DES = 255
} exDataType_e;

typedef struct {
    const char *label;
    const char *unit;
    uint8_t exDataType;
    uint8_t decimals;
} jetiExSensor_t;

extern const jetiExSensor_t jetiExSensors[JETI_EX_SENSOR_COUNT];

void jetiTelemInit(void);
void jetiTelemProcess(void);

int32_t getSensorValue(uint8_t sensor);
uint32_t calcGpsDDMMmmm(int32_t value, bool isLong);
void createExTelemetryTextMessage(uint8_t *exMessage, uint8_t messageID,
                                  const jetiExSensor_t *sensor);
uint8_t createExTelemetryValueMessage(uint8_t *exMessage, uint8_t item);
void createExBusMessage(uint8_t *exBusMessage, uint8_t *exMessage,
                        uint8_t packetID);

#ifdef TEST_MODE
typedef uint32_t (*jetiTelemEnableMaskFn)(void);
typedef bool (*jetiTelemGpsFn)(void);
typedef int32_t (*jetiTelemValueFn)(uint8_t sensor);

void jetiTelemTestSetHooks(jetiTelemEnableMaskFn enableMask,
                           jetiTelemGpsFn gpsFeature,
                           jetiTelemGpsFn gpsAvailable,
                           jetiTelemValueFn valueProvider);
void jetiTelemTestSetEnabledMask(uint32_t mask);
uint32_t jetiTelemTestEnabledMask(void);
uint8_t jetiTelemTestRequestLoop(void);
uint8_t jetiTelemTestDescriptionCounter(void);
uint8_t jetiTelemTestFirstActiveSensor(void);
bool jetiTelemTestHasActiveValueSensor(void);
uint8_t jetiTelemTestItem(void);
bool jetiTelemTestAllSensorsActive(void);
bool jetiTelemTestInitialized(void);
uint8_t jetiTelemTestTransceiveState(void);
void jetiTelemTestSetTransceiveState(uint8_t state);
const uint8_t *jetiTelemTestFrame(void);
uint8_t jetiTelemTestBuildReply(uint8_t packetID);
#endif
