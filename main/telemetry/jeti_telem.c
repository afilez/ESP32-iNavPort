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

#include "attitude/attitude.h"
#include "config/feature_map.h"
#include "config/param.h"
#include "control/mixer.h"
#include "fc/runtime_config.h"
#include "math/div64.h"
#include "math/fixed.h"
#include "nav/alt_estimator.h"
#include "nav/gnss_solution.h"
#include "nav/nmea.h"
#include "nav/position.h"
#include "nav/waypoint.h"
#include "platform.h"
#include "protocol/jeti/jeti_exbus_protocol.h"
#include "rx/rx_jetiexbus.h"
#include "sensors/battery.h"
#include "sensors/esc_sensor.h"
#include "sensors/sensor_bus.h"
#include "uart/serial_port.h"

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
    uint8_t reportCellVoltage;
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

static bool gnssFixForValue(gnssFix_t *fix)
{
    return gnssGetFix(fix) && fix->valid;
}

static int32_t positionAltitudeCm(void)
{
    const position_t *position = positionGet();

    if (position == NULL || !position->valid) {
        return 0;
    }
    /* Exact constant-reciprocal division preserves C truncation. */
    return fcDivS32By10(position->altMm);
}

static bool homeAvailable(const position_t **positionOut,
                          const waypoint_t **homeOut)
{
    const position_t *position = positionGet();
    const waypoint_t *home = waypointHome();
    int32_t latE7;
    int32_t lonE7;

    if (position == NULL || !position->valid || home == NULL) {
        return false;
    }
    if (!positionGetOrigin(&latE7, &lonE7)) {
        return false;
    }
    *positionOut = position;
    *homeOut = home;
    return true;
}

static int32_t defaultSensorValue(uint8_t sensor)
{
    switch (sensor) {
    case EX_VOLTAGE: {
        /* D27: report_cell_voltage is bound to this RAM field in
         * jetiTelemInit(); the value-message hot path never scans the
         * string-keyed parameter table. */
        if (s_telem.reportCellVoltage != 0u) {
            return (int32_t)getBatteryAverageCellVoltage();
        }
        return (int32_t)getBatteryVoltage();
    }
    case EX_CURRENT:
        return (int32_t)getAmperage();
    case EX_ALTITUDE:
    case EX_GPS_ALTITUDE:
        return positionAltitudeCm();
    case EX_CAPACITY:
        return getMAhDrawn();
    case EX_POWER:
        /* Exact constant-reciprocal division preserves C truncation. */
        return fcDivS32By10000((int32_t)getBatteryVoltage() *
                               (int32_t)getAmperage());
    case EX_ROLL_ANGLE:
    case EX_PITCH_ANGLE:
    case EX_HEADING: {
        attitudeSnapshot_t attitude;

        if (!attitudeGetSnapshot(&attitude) || !attitude.valid) {
            return 0;
        }
        if (sensor == EX_ROLL_ANGLE) {
            return fcDivS32By10(attitude.rollCentideg);
        }
        if (sensor == EX_PITCH_ANGLE) {
            return fcDivS32By10(attitude.pitchCentideg);
        }
        return fcDivS32By10(attitude.yawCentideg);
    }
    case EX_VARIO: {
        const altEstimate_t *estimate = altEstimatorGet();

        /* Q16.16 -> integer with C truncation (math/div64.h). */
        return estimate != NULL ? fcQ16ToInt(estimate->climbCms) : 0;
    }
    case EX_GPS_SATS: {
        gnssFix_t fix;

        return gnssFixForValue(&fix) ? (int32_t)fix.satellites : 0;
    }
    case EX_GPS_LONG: {
        gnssFix_t fix;

        return gnssFixForValue(&fix)
                   ? (int32_t)calcGpsDDMMmmm(fix.lonE7, true)
                   : 0;
    }
    case EX_GPS_LAT: {
        gnssFix_t fix;

        return gnssFixForValue(&fix)
                   ? (int32_t)calcGpsDDMMmmm(fix.latE7, false)
                   : 0;
    }
    case EX_GPS_SPEED: {
        gnssFix_t fix;

        return gnssFixForValue(&fix) ? fix.speedCms : 0;
    }
    case EX_GPS_DISTANCE_TO_HOME: {
        const position_t *position;
        const waypoint_t *home;
        int32_t distanceCm;

        if (!homeAvailable(&position, &home)) {
            return 0;
        }
        distanceCm = waypointDistanceCm(position, home);
        return distanceCm > 0 ? fcDivS32By100(distanceCm) : 0;
    }
    case EX_GPS_DIRECTION_TO_HOME: {
        const position_t *position;
        const waypoint_t *home;
        int32_t bearingCdeg;

        if (!homeAvailable(&position, &home)) {
            return 0;
        }
        bearingCdeg = waypointBearingCdeg(position, home);
        return bearingCdeg > 0 ? fcDivS32By100(bearingCdeg) : 0;
    }
    case EX_GPS_HEADING: {
        gnssFix_t fix;

        return gnssFixForValue(&fix) ? fcDivS32By10(fix.courseCdeg) : 0;
    }
    case EX_GFORCE_X:
    case EX_GFORCE_Y:
    case EX_GFORCE_Z: {
        imuSample_t imu;
        int16_t axis;

        if (!attitudeGetPreparedImu(&imu)) {
            return 0;
        }
        if (sensor == EX_GFORCE_X) {
            axis = imu.ax;
        } else if (sensor == EX_GFORCE_Y) {
            axis = imu.ay;
        } else {
            axis = imu.az;
        }
        /* 2048 LSB/g scaling: axis*1000 fits int32 and /2048 is exact. */
        return fcDivS32By2048((int32_t)axis * 1000);
    }
    case EX_RPM: {
        escSensorData_t *esc = escSensorGetData();

        if (esc == NULL || esc->dataAge > ESC_DATA_MAX_AGE) {
            return 0;
        }
        return (int32_t)esc->rpm;
    }
    case EX_TRIP_DISTANCE:
        /* D26: no total-travel source in this tree. */
        return 0;
    default:
        return -1;
    }
}

static uint32_t defaultEnableMask(void)
{
    uint32_t mask = 0u;
    const bool batteryVoltage = isBatteryVoltageConfigured();
    const bool amperage = isAmperageConfigured();
    const sensorHealth_t *health = sensorBusHealth();

    if (batteryVoltage) {
        mask |= (uint32_t)1u << EX_VOLTAGE;
    }
    if (amperage) {
        mask |= (uint32_t)1u << EX_CURRENT;
    }
    if (batteryVoltage && amperage) {
        mask |= (uint32_t)1u << EX_POWER;
        mask |= (uint32_t)1u << EX_CAPACITY;
    }
    if (sensorBusBaroDetected()) {
        mask |= (uint32_t)1u << EX_ALTITUDE;
        mask |= (uint32_t)1u << EX_VARIO;
    }
    if (health != NULL && health->imuPresent) {
        mask |= (uint32_t)1u << EX_ROLL_ANGLE;
        mask |= (uint32_t)1u << EX_PITCH_ANGLE;
        mask |= (uint32_t)1u << EX_GFORCE_X;
        mask |= (uint32_t)1u << EX_GFORCE_Y;
        mask |= (uint32_t)1u << EX_GFORCE_Z;
    }
    if (health != NULL && health->magPresent) {
        mask |= (uint32_t)1u << EX_HEADING;
    }
    if (serialFindFirstByFunction(PORT_FUNCTION_ESC_SENSOR) != NULL &&
        mixerGetRequiredMotorOutputs() > 0u) {
        mask |= (uint32_t)1u << EX_RPM;
    }
    return mask;
}

static bool defaultGpsFeatureEnabled(void)
{
    return feature(FEATURE_GPS);
}

static bool defaultGpsAvailable(void)
{
    return gnssSolutionHasCommunication() || STATE(GPS_ESTIMATED_FIX);
}

static bool sensorBitSet(const jetiTelemContext_t *ctx, uint8_t sensor)
{
    return (ctx->exSensorEnabled & ((uint32_t)1u << sensor)) != 0u;
}

static bool isValueSensor(uint8_t sensor)
{
    if (sensor == 0u || sensor == 16u || sensor >= JETI_EX_SENSOR_COUNT) {
        return false;
    }
    return jetiExSensors[sensor].exDataType != EX_TYPE_DES;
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
    uint8_t reportCellVoltage = ctx->reportCellVoltage;
    uint8_t *frame = ctx->exBusTelemetryFrame;
    uint8_t *exFrame;

    memset(ctx, 0, sizeof(*ctx));
    ctx->reportCellVoltage = reportCellVoltage;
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
    /* D27: bind report_cell_voltage to the context RAM field once at init.
     * paramBind() copies the stored value on the first bind and is idempotent
     * for the same field afterwards, so the pre-reset field value is retained
     * across memset.  CLI/MSP/storage writes then update this field directly;
     * the value-message path only reads it.  A failed bind leaves 0 (OFF). */
    if (!paramBind("report_cell_voltage", &ctx->reportCellVoltage)) {
        ctx->reportCellVoltage = 0u;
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

static void clearTelemetryRuntime(jetiTelemContext_t *ctx)
{
    jetiExbusResetRequest();
    ctx->exBusTransceiveState = EXBUS_TRANS_ZERO;
    ctx->initialized = false;
}

void jetiTelemProcess(void)
{
    jetiTelemContext_t *ctx = &s_telem;
    uint8_t requestFrame[EXBUS_MAX_REQUEST_FRAME_SIZE];
    uint32_t requestTimeUs = 0u;
    int portId;

    if (!feature(FEATURE_TELEMETRY)) {
        clearTelemetryRuntime(ctx);
        return;
    }

    portId = jetiExbusPortId();
    if (portId < 0) {
        return;
    }

    if (!ctx->initialized) {
        /* A request captured before/while telemetry was disabled is stale;
         * rebuild the enable table/description state before serving. */
        jetiExbusResetRequest();
        jetiTelemInit();
    }

    if (jetiExbusTakeRequest(requestFrame, &requestTimeUs)) {
        uint32_t timeDiff = platformMicros() - requestTimeUs;

        if (timeDiff > 3000u) {
            ctx->framesLost++;
            jetiExbusResetRequest();
            return;
        }
        if (requestFrame[EXBUS_HEADER_DATA_ID] != EXBUS_EX_REQUEST ||
            jetiExBusCalcCRC16(requestFrame,
                               requestFrame[EXBUS_HEADER_MSG_LEN]) != 0u) {
            jetiExbusResetRequest();
            return;
        }
        if (serialRxPending((uint8_t)portId) == 0u) {
            jetiTelemContext_t draft = *ctx;
            uint8_t replyLen;
            int written;

            draft.exBusTransceiveState = EXBUS_TRANS_TX;
            replyLen = buildTelemetryReply(&draft,
                                           requestFrame[EXBUS_HEADER_PACKET_ID]);
            if (replyLen == 0u) {
                /* D26: no active value sensor. Stay in RX, send nothing,
                 * do not call the value encoder, clear the request. */
                ctx->exBusTransceiveState = EXBUS_TRANS_RX;
                ctx->item = JETI_EX_SENSOR_COUNT;
                jetiExbusResetRequest();
                return;
            }
            written = serialTryWrite((uint8_t)portId,
                                     draft.exBusTelemetryFrame,
                                     (int)replyLen);
            if (written == (int)replyLen) {
                *ctx = draft;
                jetiExbusMarkProcessed();
            }
            return;
        }
    }

    if (ctx->exBusTransceiveState == EXBUS_TRANS_IS_TX_COMPLETED &&
        serialTxIdle((uint8_t)portId)) {
        ctx->exBusTransceiveState = EXBUS_TRANS_RX;
        jetiExbusResetRequest();
    }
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
    uint32_t absValue =
        (uint32_t)(value < 0 ? -(int64_t)value : (int64_t)value);
    /* E7 degrees / 10^7: exact reciprocal for all int32 magnitudes. */
    uint16_t deg16 =
        (uint16_t)fcDivS32By10000000((int32_t)absValue);
    uint32_t remainder =
        absValue - (uint32_t)deg16 * (uint32_t)GPS_DEGREES_DIVIDER;
    /* Minute fractions: remainder*6 <= 59999994 fits int32; exact /1000. */
    uint16_t min16 =
        (uint16_t)fcDivS32By1000((int32_t)(remainder * 6u));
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
