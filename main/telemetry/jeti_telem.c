/*
 * Jeti Ex Telemetry encoder, sensor table and description/value state core.
 *
 * Exact port of iNav 8.0 src/main/telemetry/jetiexbus.c:122-175 (sensor
 * table), 195-203 (CRC8 delegated to the shared protocol module), 205-228
 * (GPS enable), 235-287 (init), 289-318 (text/GPS), 443-499 (value/Ex Bus
 * wrapper) and 502-593 (description/value state core).  The 255-request
 * description loop, INAV D1/D2 labels, 15-sensors-per-device nibble grouping,
 * GPS minute formula and payload truncation are preserved byte-for-byte.
 *
 * The explicit single-instance context replaces the file-scope per-field
 * statics; project data sources and the request/TX runtime are bound through
 * the hooks and process entry point described in P5 (D26/D28-D30).
 */

#include "telemetry/jeti_telem.h"

#include "protocol/jeti/jeti_exbus_protocol.h"

#include <string.h>

#define EXTEL_DATA_MSG 0x40u
#define EXTEL_UNMASK_TYPE 0x3fu
#define EXTEL_SYNC_LEN 1u
#define EXTEL_CRC_LEN 1u
#define EXTEL_HEADER_LEN 6u
#define EXTEL_MAX_LEN 26u
#define EXTEL_OVERHEAD (EXTEL_SYNC_LEN + EXTEL_HEADER_LEN + EXTEL_CRC_LEN)
#define EXTEL_MAX_PAYLOAD (EXTEL_MAX_LEN - EXTEL_OVERHEAD)
#define GPS_DEGREES_DIVIDER 10000000L

enum exTelHeader_e {
    EXTEL_HEADER_SYNC = 0,
    EXTEL_HEADER_TYPE_LEN,
    EXTEL_HEADER_USN_LB,
    EXTEL_HEADER_USN_HB,
    EXTEL_HEADER_LSN_LB,
    EXTEL_HEADER_LSN_HB,
    EXTEL_HEADER_RES,
    EXTEL_HEADER_ID,
    EXTEL_HEADER_DATA
};

enum exBusTransceive_e {
    EXBUS_TRANS_ZERO = 0,
    EXBUS_TRANS_RX_READY,
    EXBUS_TRANS_RX,
    EXBUS_TRANS_IS_TX_COMPLETED,
    EXBUS_TRANS_TX
};

enum exSensors_e {
    EX_VOLTAGE = 1,
    EX_CURRENT,
    EX_ALTITUDE,
    EX_CAPACITY,
    EX_POWER,
    EX_ROLL_ANGLE,
    EX_PITCH_ANGLE,
    EX_HEADING,
    EX_VARIO,
    EX_GPS_SATS,
    EX_GPS_LONG,
    EX_GPS_LAT,
    EX_GPS_SPEED,
    EX_GPS_DISTANCE_TO_HOME,
    EX_GPS_DIRECTION_TO_HOME,
    EX_GPS_HEADING = 17,
    EX_GPS_ALTITUDE,
    EX_GFORCE_X,
    EX_GFORCE_Y,
    EX_GFORCE_Z,
    EX_RPM,
    EX_TRIP_DISTANCE,
};

static const uint8_t exDataTypeLen[] = {
    [EX_TYPE_6b] = 1,
    [EX_TYPE_14b] = 2,
    [EX_TYPE_22b] = 3,
    [EX_TYPE_DT] = 3,
    [EX_TYPE_30b] = 4,
    [EX_TYPE_GPS] = 4
};

const jetiExSensor_t jetiExSensors[JETI_EX_SENSOR_COUNT] = {
    { "INAV D1",         "",     EX_TYPE_DES, DECIMAL_MASK(0) },
    { "Voltage",         "V",    EX_TYPE_22b, DECIMAL_MASK(2) },
    { "Current",         "A",    EX_TYPE_22b, DECIMAL_MASK(2) },
    { "Altitude",        "m",    EX_TYPE_22b, DECIMAL_MASK(2) },
    { "Capacity",        "mAh",  EX_TYPE_22b, DECIMAL_MASK(0) },
    { "Power",           "W",    EX_TYPE_22b, DECIMAL_MASK(0) },
    { "Roll angle",      "\xB0", EX_TYPE_22b, DECIMAL_MASK(1) },
    { "Pitch angle",     "\xB0", EX_TYPE_22b, DECIMAL_MASK(1) },
    { "Heading",         "\xB0", EX_TYPE_22b, DECIMAL_MASK(1) },
    { "Vario",           "m/s",  EX_TYPE_22b, DECIMAL_MASK(2) },
    { "GPS Sats",        "",     EX_TYPE_22b, DECIMAL_MASK(0) },
    { "GPS Long",        "",     EX_TYPE_GPS, DECIMAL_MASK(0) },
    { "GPS Lat",         "",     EX_TYPE_GPS, DECIMAL_MASK(0) },
    { "GPS Speed",       "m/s",  EX_TYPE_22b, DECIMAL_MASK(2) },
    { "GPS H-Distance",  "m",    EX_TYPE_22b, DECIMAL_MASK(0) },
    { "GPS H-Direction", "\xB0", EX_TYPE_22b, DECIMAL_MASK(1) },
    { "INAV D2",         "",     EX_TYPE_DES, DECIMAL_MASK(0) },
    { "GPS Heading",     "\xB0", EX_TYPE_22b, DECIMAL_MASK(1) },
    { "GPS Altitude",    "m",    EX_TYPE_22b, DECIMAL_MASK(2) },
    { "G-Force X",       "",     EX_TYPE_22b, DECIMAL_MASK(3) },
    { "G-Force Y",       "",     EX_TYPE_22b, DECIMAL_MASK(3) },
    { "G-Force Z",       "",     EX_TYPE_22b, DECIMAL_MASK(3) },
    { "RPM",             "",     EX_TYPE_22b, DECIMAL_MASK(0) },
    { "Trip Distance",   "m",    EX_TYPE_22b, DECIMAL_MASK(1) }
};

typedef struct {
    uint32_t (*enableMask)(void);
    bool (*gpsFeatureEnabled)(void);
    bool (*gpsAvailable)(void);
    int32_t (*sensorValue)(uint8_t sensor);
} jetiTelemHooks_t;

typedef struct {
    uint8_t exBusTelemetryFrame[EXBUS_MAX_CHANNEL_FRAME_SIZE];
    uint8_t exBusTransceiveState;
    uint32_t exSensorEnabled;
    uint8_t firstActiveSensor;
    bool hasActiveValueSensor;
    uint8_t requestLoop;
    uint8_t sensorDescriptionCounter;
    bool allSensorsActive;
    uint8_t item;
    bool initialized;
    uint16_t framesLost;
    jetiTelemHooks_t hooks;
} jetiTelemContext_t;

static jetiTelemContext_t s_telem;

static void recomputeActiveValueState(jetiTelemContext_t *ctx);
static void enableGpsTelemetry(jetiTelemContext_t *ctx, bool enable);
static uint8_t getNextActiveSensorForContext(const jetiTelemContext_t *ctx,
                                             uint8_t currentSensor);
static uint8_t createValueMessageForContext(jetiTelemContext_t *ctx,
                                            uint8_t *exMessage, uint8_t item);
static uint8_t buildTelemetryReply(jetiTelemContext_t *ctx, uint8_t packetID);

static int32_t defaultSensorValue(uint8_t sensor)
{
    if (sensor > 0u && sensor < JETI_EX_SENSOR_COUNT &&
        jetiExSensors[sensor].exDataType != EX_TYPE_DES) {
        return 0;
    }
    return -1;
}

static uint32_t defaultEnableMask(void)
{
    return 0u;
}

static bool defaultGpsFeatureEnabled(void)
{
    return false;
}

static bool defaultGpsAvailable(void)
{
    return false;
}

static bool sensorBitSet(const jetiTelemContext_t *ctx, uint8_t sensor)
{
    return (ctx->exSensorEnabled & ((uint32_t)1u << sensor)) != 0u;
}

static bool isValueSensor(uint8_t sensor)
{
    return sensor < JETI_EX_SENSOR_COUNT &&
           jetiExSensors[sensor].exDataType != EX_TYPE_DES;
}

static void recomputeActiveValueState(jetiTelemContext_t *ctx)
{
    uint8_t first = JETI_EX_SENSOR_COUNT;

    for (uint8_t i = 0u; i < JETI_EX_SENSOR_COUNT; i++) {
        if (isValueSensor(i) && sensorBitSet(ctx, i)) {
            first = i;
            break;
        }
    }
    ctx->firstActiveSensor = first;
    ctx->hasActiveValueSensor = first < JETI_EX_SENSOR_COUNT;
}

static void enableGpsTelemetry(jetiTelemContext_t *ctx, bool enable)
{
    static const uint8_t gpsSensors[] = {
        EX_GPS_SATS,
        EX_GPS_LONG,
        EX_GPS_LAT,
        EX_GPS_SPEED,
        EX_GPS_DISTANCE_TO_HOME,
        EX_GPS_DIRECTION_TO_HOME,
        EX_GPS_HEADING,
        EX_GPS_ALTITUDE,
        EX_TRIP_DISTANCE
    };

    for (uint8_t i = 0u; i < (uint8_t)(sizeof(gpsSensors) /
                                       sizeof(gpsSensors[0])); i++) {
        uint32_t bit = (uint32_t)1u << gpsSensors[i];

        if (enable) {
            ctx->exSensorEnabled |= bit;
        } else {
            ctx->exSensorEnabled &= ~bit;
        }
    }
    recomputeActiveValueState(ctx);
}

static bool gpsFeatureEnabledForContext(const jetiTelemContext_t *ctx)
{
    return ctx->hooks.gpsFeatureEnabled ? ctx->hooks.gpsFeatureEnabled()
                                        : false;
}

static bool gpsAvailableForContext(const jetiTelemContext_t *ctx)
{
    return ctx->hooks.gpsAvailable ? ctx->hooks.gpsAvailable() : false;
}

static int32_t sensorValueForContext(const jetiTelemContext_t *ctx,
                                     uint8_t sensor)
{
    if (ctx->hooks.sensorValue) {
        return ctx->hooks.sensorValue(sensor);
    }
    return defaultSensorValue(sensor);
}

static uint8_t getNextActiveSensorForContext(const jetiTelemContext_t *ctx,
                                             uint8_t currentSensor)
{
    while (++currentSensor < JETI_EX_SENSOR_COUNT) {
        if (isValueSensor(currentSensor) && sensorBitSet(ctx, currentSensor)) {
            break;
        }
    }
    if (currentSensor >= JETI_EX_SENSOR_COUNT) {
        currentSensor = ctx->firstActiveSensor;
    }
    return currentSensor;
}

void jetiTelemInit(void)
{
    jetiTelemContext_t *ctx = &s_telem;
    jetiTelemHooks_t hooks = ctx->hooks;
    uint8_t *frame = ctx->exBusTelemetryFrame;
    uint8_t *exFrame;

    memset(ctx, 0, sizeof(*ctx));
    ctx->hooks = hooks;
    if (!ctx->hooks.enableMask) {
        ctx->hooks.enableMask = defaultEnableMask;
    }
    if (!ctx->hooks.gpsFeatureEnabled) {
        ctx->hooks.gpsFeatureEnabled = defaultGpsFeatureEnabled;
    }
    if (!ctx->hooks.gpsAvailable) {
        ctx->hooks.gpsAvailable = defaultGpsAvailable;
    }
    if (!ctx->hooks.sensorValue) {
        ctx->hooks.sensorValue = defaultSensorValue;
    }

    frame[EXBUS_HEADER_SYNC] = 0x3bu;
    frame[EXBUS_HEADER_REQ] = 0x01u;
    frame[EXBUS_HEADER_DATA_ID] = EXBUS_EX_REQUEST;

    exFrame = &frame[EXBUS_HEADER_DATA];
    exFrame[EXTEL_HEADER_SYNC] = 0x9fu;
    exFrame[EXTEL_HEADER_USN_LB] = 0x1eu;
    exFrame[EXTEL_HEADER_USN_HB] = 0xa4u;
    exFrame[EXTEL_HEADER_LSN_LB] = 0x00u;
    exFrame[EXTEL_HEADER_LSN_HB] = 0x00u;
    exFrame[EXTEL_HEADER_RES] = 0x00u;

    ctx->exSensorEnabled = ctx->hooks.enableMask();
    enableGpsTelemetry(ctx, ctx->hooks.gpsFeatureEnabled());

    ctx->requestLoop = 0xffu;
    ctx->sensorDescriptionCounter = 0xffu;
    ctx->allSensorsActive = true;
    ctx->item = ctx->firstActiveSensor;
    ctx->exBusTransceiveState = EXBUS_TRANS_RX;
    ctx->initialized = true;
}

void jetiTelemProcess(void)
{
    /* Request mailbox and TX runtime integration belong to P5 D28-D30. */
}

int32_t getSensorValue(uint8_t sensor)
{
    return sensorValueForContext(&s_telem, sensor);
}

void createExTelemetryTextMessage(uint8_t *exMessage, uint8_t messageID,
                                  const jetiExSensor_t *sensor)
{
    uint8_t labelLength = (uint8_t)strlen(sensor->label);
    uint8_t unitLength = (uint8_t)strlen(sensor->unit);
    uint8_t typeLen =
        (uint8_t)(EXTEL_OVERHEAD + labelLength + unitLength);

    exMessage[EXTEL_HEADER_TYPE_LEN] = typeLen;
    exMessage[EXTEL_HEADER_LSN_LB] = (uint8_t)(messageID & 0xf0u);
    exMessage[EXTEL_HEADER_ID] = (uint8_t)(messageID & 0x0fu);
    exMessage[EXTEL_HEADER_DATA] =
        (uint8_t)((labelLength << 3) + unitLength);

    memcpy(&exMessage[EXTEL_HEADER_DATA + 1u], sensor->label, labelLength);
    memcpy(&exMessage[EXTEL_HEADER_DATA + 1u + labelLength], sensor->unit,
           unitLength);

    exMessage[typeLen + EXTEL_CRC_LEN] =
        calcCRC8(&exMessage[EXTEL_HEADER_TYPE_LEN], typeLen);
}

uint32_t calcGpsDDMMmmm(int32_t value, bool isLong)
{
    uint32_t absValue = (uint32_t)(value < 0 ? -value : value);
    uint16_t deg16 = (uint16_t)(absValue / (uint32_t)GPS_DEGREES_DIVIDER);
    uint16_t min16 = (uint16_t)((absValue -
                                 (uint32_t)deg16 * (uint32_t)GPS_DEGREES_DIVIDER) *
                                    6u /
                                1000u);
    union {
        int32_t vInt;
        uint16_t vWord[2];
    } exGps;

    exGps.vInt = 0;
    exGps.vWord[0] = min16;
    exGps.vWord[1] = deg16;
    exGps.vWord[1] |= isLong ? 0x2000u : 0u;
    exGps.vWord[1] |= (value < 0) ? 0x4000u : 0u;

    return (uint32_t)exGps.vInt;
}

static uint8_t createValueMessageForContext(jetiTelemContext_t *ctx,
                                            uint8_t *exMessage, uint8_t item)
{
    uint8_t startItem = item;
    uint8_t sensorItemMaxGroup = (uint8_t)((item & 0xf0u) + 0x10u);
    uint8_t messageSize;
    uint8_t *p;

    exMessage[EXTEL_HEADER_LSN_LB] = (uint8_t)(item & 0xf0u);
    p = &exMessage[EXTEL_HEADER_ID];

    while (item < sensorItemMaxGroup && item < JETI_EX_SENSOR_COUNT) {
        uint8_t type = jetiExSensors[item].exDataType;
        uint8_t iCount;
        uint32_t sensorValue;

        if (type == EX_TYPE_DES) {
            break;
        }
        *p++ = (uint8_t)(((item & 0x0fu) << 4) | type);

        sensorValue = (uint32_t)sensorValueForContext(ctx, item);
        iCount = exDataTypeLen[type];

        while (iCount > 1u) {
            *p++ = (uint8_t)sensorValue;
            sensorValue >>= 8;
            iCount--;
        }
        if (type != EX_TYPE_GPS) {
            *p++ = (uint8_t)((sensorValue & 0x9fu) |
                             jetiExSensors[item].decimals);
        } else {
            *p++ = (uint8_t)sensorValue;
        }

        item = getNextActiveSensorForContext(ctx, item);
        if (startItem >= item) {
            break;
        }
        if (item >= JETI_EX_SENSOR_COUNT ||
            jetiExSensors[item].exDataType == EX_TYPE_DES) {
            break;
        }
        if ((uint32_t)(p - &exMessage[EXTEL_HEADER_ID]) +
                exDataTypeLen[jetiExSensors[item].exDataType] + 1u >=
            EXTEL_MAX_PAYLOAD) {
            break;
        }
    }

    messageSize = (uint8_t)(EXTEL_HEADER_LEN +
                            (p - &exMessage[EXTEL_HEADER_ID]));
    exMessage[EXTEL_HEADER_TYPE_LEN] =
        (uint8_t)(EXTEL_DATA_MSG | messageSize);
    exMessage[messageSize + EXTEL_CRC_LEN] =
        calcCRC8(&exMessage[EXTEL_HEADER_TYPE_LEN], messageSize);

    return item;
}

uint8_t createExTelemetryValueMessage(uint8_t *exMessage, uint8_t item)
{
    return createValueMessageForContext(&s_telem, exMessage, item);
}

void createExBusMessage(uint8_t *exBusMessage, uint8_t *exMessage,
                        uint8_t packetID)
{
    uint8_t subLen = (uint8_t)((exMessage[EXTEL_HEADER_TYPE_LEN] &
                                EXTEL_UNMASK_TYPE) +
                               2u);
    uint8_t msgLen = (uint8_t)(EXBUS_OVERHEAD + subLen);
    uint16_t crc16;

    exBusMessage[EXBUS_HEADER_PACKET_ID] = packetID;
    exBusMessage[EXBUS_HEADER_SUBLEN] = subLen;
    exBusMessage[EXBUS_HEADER_MSG_LEN] = msgLen;

    crc16 = jetiExBusCalcCRC16(exBusMessage,
                               (uint8_t)(msgLen - EXBUS_CRC_LEN));
    exBusMessage[msgLen - EXBUS_CRC_LEN] = (uint8_t)(crc16 & 0xffu);
    exBusMessage[msgLen - 1u] = (uint8_t)(crc16 >> 8);
}

static uint8_t buildTelemetryReply(jetiTelemContext_t *ctx, uint8_t packetID)
{
    uint8_t *exFrame = &ctx->exBusTelemetryFrame[EXBUS_HEADER_DATA];

    if (ctx->requestLoop) {
        while (++ctx->sensorDescriptionCounter < JETI_EX_SENSOR_COUNT) {
            uint8_t counter = ctx->sensorDescriptionCounter;

            if (sensorBitSet(ctx, counter) ||
                jetiExSensors[counter].exDataType == EX_TYPE_DES) {
                break;
            }
        }
        if (ctx->sensorDescriptionCounter == JETI_EX_SENSOR_COUNT) {
            ctx->sensorDescriptionCounter = 0u;
        }

        createExTelemetryTextMessage(
            exFrame, ctx->sensorDescriptionCounter,
            &jetiExSensors[ctx->sensorDescriptionCounter]);
        createExBusMessage(ctx->exBusTelemetryFrame, exFrame, packetID);
        ctx->requestLoop--;
        if (ctx->requestLoop == 0u) {
            if (gpsFeatureEnabledForContext(ctx)) {
                enableGpsTelemetry(ctx, false);
                ctx->allSensorsActive = false;
            }
            ctx->item = ctx->firstActiveSensor;
        }
    } else {
        if (!ctx->allSensorsActive && gpsAvailableForContext(ctx)) {
            enableGpsTelemetry(ctx, true);
            ctx->allSensorsActive = true;
        }
        if (ctx->hasActiveValueSensor &&
            ctx->item >= JETI_EX_SENSOR_COUNT) {
            ctx->item = ctx->firstActiveSensor;
        }
        if (!ctx->hasActiveValueSensor ||
            ctx->item >= JETI_EX_SENSOR_COUNT) {
            ctx->item = JETI_EX_SENSOR_COUNT;
            return 0u;
        }

        ctx->item = createValueMessageForContext(ctx, exFrame, ctx->item);
        createExBusMessage(ctx->exBusTelemetryFrame, exFrame, packetID);
    }

    ctx->exBusTransceiveState = EXBUS_TRANS_IS_TX_COMPLETED;
    return ctx->exBusTelemetryFrame[EXBUS_HEADER_MSG_LEN];
}

#ifdef TEST_MODE
void jetiTelemTestSetHooks(jetiTelemEnableMaskFn enableMask,
                           jetiTelemGpsFn gpsFeature,
                           jetiTelemGpsFn gpsAvailable,
                           jetiTelemValueFn valueProvider)
{
    s_telem.hooks.enableMask =
        enableMask ? enableMask : defaultEnableMask;
    s_telem.hooks.gpsFeatureEnabled =
        gpsFeature ? gpsFeature : defaultGpsFeatureEnabled;
    s_telem.hooks.gpsAvailable =
        gpsAvailable ? gpsAvailable : defaultGpsAvailable;
    s_telem.hooks.sensorValue =
        valueProvider ? valueProvider : defaultSensorValue;
}

void jetiTelemTestSetEnabledMask(uint32_t mask)
{
    s_telem.exSensorEnabled = mask;
    recomputeActiveValueState(&s_telem);
}

uint32_t jetiTelemTestEnabledMask(void)
{
    return s_telem.exSensorEnabled;
}

uint8_t jetiTelemTestRequestLoop(void)
{
    return s_telem.requestLoop;
}

uint8_t jetiTelemTestDescriptionCounter(void)
{
    return s_telem.sensorDescriptionCounter;
}

uint8_t jetiTelemTestFirstActiveSensor(void)
{
    return s_telem.firstActiveSensor;
}

bool jetiTelemTestHasActiveValueSensor(void)
{
    return s_telem.hasActiveValueSensor;
}

uint8_t jetiTelemTestItem(void)
{
    return s_telem.item;
}

bool jetiTelemTestAllSensorsActive(void)
{
    return s_telem.allSensorsActive;
}

bool jetiTelemTestInitialized(void)
{
    return s_telem.initialized;
}

uint8_t jetiTelemTestTransceiveState(void)
{
    return s_telem.exBusTransceiveState;
}

void jetiTelemTestSetTransceiveState(uint8_t state)
{
    s_telem.exBusTransceiveState = state;
}

const uint8_t *jetiTelemTestFrame(void)
{
    return s_telem.exBusTelemetryFrame;
}

uint8_t jetiTelemTestBuildReply(uint8_t packetID)
{
    return buildTelemetryReply(&s_telem, packetID);
}
#endif
