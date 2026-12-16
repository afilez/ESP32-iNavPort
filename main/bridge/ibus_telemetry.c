/*
 * IBUS telemetry policy.
 *
 * Faithful port of iNav 8.0's configurable iBUS telemetry:
 *   - SENSOR_ADDRESS_TYPE_LOOKUP (telemetry/ibus_shared.c:74-91) is the single
 *     {type, size, value} owner for addresses 0..15;
 *   - initIbusTelemetry() type branches (telemetry/ibus.c:185-286) rewrite rows
 *     through changeTypeIbusTelemetry();
 *   - dispatchMeasurementRequest() value semantics
 *     (telemetry/ibus_shared.c:138-388) fill the measurement value.
 *
 * The parameter ibus_telemetry_type (settings.yaml:3273-3278, default 0,
 * 0..255) selects the branch.  The high bit is the "speed" flag; the low seven
 * bits are the base type.  The table is rebuilt when the parameter changes and
 * its type/size columns are re-applied to the slave before every value update,
 * so a receiver re-init cannot leave stale default rows behind.
 *
 * The slave owns framing only (2-byte 6-byte frame, 4-byte 8-byte frame).
 * Values use the project's published sources; an absent source writes zero,
 * exactly like iNav's SENSOR_* gates.
 */

#include "ibus_telemetry.h"

#include <stdint.h>
#include <string.h>

#if !defined(TEST_MODE)
#include "target_config.h"
#endif

#include "attitude/attitude.h"
#include "config/param.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "nav/alt_estimator.h"
#include "nav/nav.h"
#include "nav/nmea.h"
#include "nav/position.h"
#include "nav/waypoint.h"
#include "protocol/ibus/ibus_slave.h"
#include "rc/failsafe.h"
#include "rc/rc_output.h"
#include "rx/rx.h"
#include "sensors/barometer.h"
#include "sensors/battery.h"
extern uint8_t batteryCurrentMeterType(void) __attribute__((weak));
#include "sensors/esc_sensor.h"
#include "sensors/sensor_bus.h"

/*
 * iNav SENSOR_GPS (ibus_shared.c:141-149,291-330) is the IBUS communication
 * gate, not GPS_FIX.  Weak so host tests can provide their own double.
 */
__attribute__((weak)) bool gnssSolutionHasCommunication(void);

/*
 * iNav getAirspeedEstimate() (pitotmeter.c:269) is cm/s.  The project's MSP/HIL
 * bridge publishes the same unit; weak so the narrow iBUS host binary can omit
 * the bridge.  bridgeHasValidReading() keeps a stale estimate from leaking out.
 */
extern float bridgeGetAirspeedCms(void) __attribute__((weak));
extern bool bridgeHasValidReading(void) __attribute__((weak));
/* Weak so reduced SIL/host links that omit the MSP sensor still build. */
extern bool mspSensorHilAirspeedFresh(void) __attribute__((weak));

#define IBUS_TELEMETRY_ADDRESS_COUNT IBUS_SLAVE_ADDRESS_COUNT
#define IBUS_TEMPERATURE_OFFSET      400 /* iNav ibus_shared.c:59 */
#define IBUS_M_PER_CM                100
/*
 * iNav currentSensor_e (sensors/battery_config_structs.h:29-36).  The only
 * virtual-current check the iBUS table performs compares against this value.
 */
#define IBUS_TELEMETRY_CURRENT_SENSOR_VIRTUAL 2u

/*
 * iNav flightModeForTelemetry_e (fc/runtime_config.h:157-172).  The local
 * selector only produces the modes this firmware can represent; CRUISE,
 * COURSE_HOLD and ANGLEHOLD have no project box and keep iNav's zero slots.
 */
typedef enum {
    IBUS_FLM_MANUAL = 0,
    IBUS_FLM_ACRO,
    IBUS_FLM_ACRO_AIR,
    IBUS_FLM_ANGLE,
    IBUS_FLM_HORIZON,
    IBUS_FLM_ALTITUDE_HOLD,
    IBUS_FLM_POSITION_HOLD,
    IBUS_FLM_RTH,
    IBUS_FLM_MISSION,
    IBUS_FLM_COURSE_HOLD,
    IBUS_FLM_CRUISE,
    IBUS_FLM_LAUNCH,
    IBUS_FLM_FAILSAFE,
    IBUS_FLM_ANGLEHOLD,
    IBUS_FLM_COUNT
} ibusFlightMode_e;

/*
 * iNav telemetry/ibus_shared.c:136-137.  Copied literally: the FAILSAFE and
 * ANGLEHOLD slots are zero because iNav's arrays stop at 12 initialisers.
 */
static const uint8_t kMode1[IBUS_FLM_COUNT] = {
    0, 1, 1, 3, 2, 5, 6, 7, 4, 4, 8, 9
};
static const uint8_t kMode2[IBUS_FLM_COUNT] = {
    5, 1, 1, 0, 7, 2, 8, 6, 3, 3, 4, 9
};

typedef struct {
    uint8_t type;
    uint8_t size;
    uint8_t value;
} ibusTelemetryRow_t;

/* iNav telemetry/ibus_shared.c:74-91 SENSOR_ADDRESS_TYPE_LOOKUP. */
static const ibusTelemetryRow_t kBaseTable[IBUS_TELEMETRY_ADDRESS_COUNT] = {
    { IBUS_MEAS_TYPE_INTERNAL_VOLTAGE, 2, IBUS_MEAS_VALUE_NONE },
    { IBUS_MEAS_TYPE_EXTERNAL_VOLTAGE, 2, IBUS_MEAS_VALUE_EXTERNAL_VOLTAGE },
    { IBUS_MEAS_TYPE_TEMPERATURE,      2, IBUS_MEAS_VALUE_TEMPERATURE },
    { IBUS_MEAS_TYPE_RPM,              2, IBUS_MEAS_VALUE_STATUS },
    { IBUS_MEAS_TYPE_RPM,              2, IBUS_MEAS_VALUE_ACC_Z },
    { IBUS_MEAS_TYPE_EXTERNAL_VOLTAGE, 2, IBUS_MEAS_VALUE_CURRENT },
    { IBUS_MEAS_TYPE_EXTERNAL_VOLTAGE, 2, IBUS_MEAS_VALUE_ALT },
    { IBUS_MEAS_TYPE_RPM,              2, IBUS_MEAS_VALUE_HEADING },
    { IBUS_MEAS_TYPE_RPM,              2, IBUS_MEAS_VALUE_DIST },
    { IBUS_MEAS_TYPE_RPM,              2, IBUS_MEAS_VALUE_COG },
    { IBUS_MEAS_TYPE_RPM,              2, IBUS_MEAS_VALUE_GALT },
    { IBUS_MEAS_TYPE_RPM,              2, IBUS_MEAS_VALUE_GPS_LAT2 },
    { IBUS_MEAS_TYPE_RPM,              2, IBUS_MEAS_VALUE_GPS_LON2 },
    { IBUS_MEAS_TYPE_EXTERNAL_VOLTAGE, 2, IBUS_MEAS_VALUE_GPS_LAT1 },
    { IBUS_MEAS_TYPE_EXTERNAL_VOLTAGE, 2, IBUS_MEAS_VALUE_GPS_LON1 },
    { IBUS_MEAS_TYPE_RPM,              2, IBUS_MEAS_VALUE_SPE },
};

static ibusTelemetryRow_t s_table[IBUS_TELEMETRY_ADDRESS_COUNT];
static uint32_t s_paramStamp;
static uint8_t s_typeParam;

/*
 * iNav changeTypeIbusTelemetry() (telemetry/ibus_shared.c:377-388): only
 * GPS_LAT/GPS_LON/ALT4/GALT4 use the 4-byte frame; GPS is a 14-byte packed
 * value that this slave does not implement because no type branch selects it.
 */
static void changeType(uint8_t id, uint8_t type, uint8_t value)
{
    if (id >= IBUS_TELEMETRY_ADDRESS_COUNT) {
        return;
    }
    s_table[id].type = type;
    s_table[id].value = value;
    if (value == IBUS_MEAS_VALUE_GPS) {
        s_table[id].size = 14;
    } else if (value == IBUS_MEAS_VALUE_GPS_LAT ||
               value == IBUS_MEAS_VALUE_GPS_LON ||
               value == IBUS_MEAS_VALUE_ALT4 ||
               value == IBUS_MEAS_VALUE_GALT4) {
        s_table[id].size = 4;
    } else {
        s_table[id].size = 2;
    }
}

/*
 * iNav sensors(SENSOR_PITOT) equivalent.  The only supported pitot source on
 * this board is the MSP stream (pitot_hardware = SENSOR_PITOT_MSP); a fresh
 * HIL airspeed also makes the simulated pitot available.
 */
static bool pitotAvailable(void)
{
    int32_t hardware = 0;

    if (paramGet("pitot_hardware", &hardware) &&
        hardware == SENSOR_PITOT_MSP) {
        return true;
    }
    return mspSensorHilAirspeedFresh != NULL && mspSensorHilAirspeedFresh();
}

/* iNav initIbusTelemetry() branches (telemetry/ibus.c:185-286). */
static void buildTable(uint8_t typeParam)
{
    const uint8_t speed = (uint8_t)(typeParam & 0x80u);
    const uint8_t type = (uint8_t)(typeParam & 0x7Fu);

    memcpy(s_table, kBaseTable, sizeof(s_table));

    if (type == 3) {
        changeType(3, IBUS_MEAS_TYPE_S85, IBUS_MEAS_VALUE_STATUS);
        changeType(4, IBUS_MEAS_TYPE_ACC_Z, IBUS_MEAS_VALUE_ACC_Z);
        changeType(5, IBUS_MEAS_TYPE_CURRENT, IBUS_MEAS_VALUE_CURRENT);
        changeType(6, IBUS_MEAS_TYPE_ALT, IBUS_MEAS_VALUE_ALT);
        changeType(7, IBUS_MEAS_TYPE_HEADING, IBUS_MEAS_VALUE_HEADING);
        changeType(8, IBUS_MEAS_TYPE_DIST, IBUS_MEAS_VALUE_DIST);
        changeType(9, IBUS_MEAS_TYPE_COG, IBUS_MEAS_VALUE_COG);
        changeType(11, IBUS_MEAS_TYPE_GPS_LON, IBUS_MEAS_VALUE_GPS_LON2);
        changeType(12, IBUS_MEAS_TYPE_GPS_LAT, IBUS_MEAS_VALUE_GPS_LAT2);
        changeType(13, IBUS_MEAS_TYPE_ACC_X, IBUS_MEAS_VALUE_GPS_LON1);
        changeType(14, IBUS_MEAS_TYPE_ACC_Y, IBUS_MEAS_VALUE_GPS_LAT1);
    }
    if (type == 4) {
        changeType(3, IBUS_MEAS_TYPE_S85, IBUS_MEAS_VALUE_STATUS);
        /* iNav telemetry/ibus.c:210-214: VSPEED with a pitot, else PRES. */
        if (pitotAvailable()) {
            changeType(11, IBUS_MEAS_TYPE_VSPEED, IBUS_MEAS_VALUE_VSPEED);
        } else {
            changeType(11, IBUS_MEAS_TYPE_PRES, IBUS_MEAS_VALUE_PRES);
        }
    }
    if (type == 5) {
        changeType(2, IBUS_MEAS_TYPE_ARMED, IBUS_MEAS_VALUE_ARMED);
        changeType(3, IBUS_MEAS_TYPE_MODE, IBUS_MEAS_VALUE_MODE);
        changeType(11, IBUS_MEAS_TYPE_CLIMB, IBUS_MEAS_VALUE_CLIMB);
    }
    if (type == 4 || type == 5) {
        changeType(4, IBUS_MEAS_TYPE_ACC_Z, IBUS_MEAS_VALUE_ACC_Z);
        changeType(5, IBUS_MEAS_TYPE_CURRENT, IBUS_MEAS_VALUE_CURRENT);
        changeType(6, IBUS_MEAS_TYPE_S8A, IBUS_MEAS_VALUE_ALT4);
        changeType(7, IBUS_MEAS_TYPE_HEADING, IBUS_MEAS_VALUE_HEADING);
        changeType(8, IBUS_MEAS_TYPE_DIST, IBUS_MEAS_VALUE_DIST);
        changeType(9, IBUS_MEAS_TYPE_COG, IBUS_MEAS_VALUE_COG);
        changeType(12, IBUS_MEAS_TYPE_GPS_STATUS, IBUS_MEAS_VALUE_GPS_STATUS);
        changeType(13, IBUS_MEAS_TYPE_S88, IBUS_MEAS_VALUE_GPS_LON);
        changeType(14, IBUS_MEAS_TYPE_S89, IBUS_MEAS_VALUE_GPS_LAT);
    }
    if (type == 2 || type == 3 || type == 4 || type == 5) {
        changeType(10, IBUS_MEAS_TYPE_GALT, IBUS_MEAS_VALUE_GALT);
    }
    if (type == 1 || type == 2 || type == 3 || type == 4 || type == 5) {
        changeType(15, IBUS_MEAS_TYPE_SPE, IBUS_MEAS_VALUE_SPE);
    }
    if ((type == 3 || type == 4 || type == 5) && speed) {
        changeType(15, IBUS_MEAS_TYPE_SPEED, IBUS_MEAS_VALUE_SPEED);
    }
    if (type == 6) {
        /* iNav telemetry/ibus.c:250-254: VSPEED with a pitot, else PRES. */
        if (pitotAvailable()) {
            changeType(9, IBUS_MEAS_TYPE1_VERTICAL_SPEED,
                       IBUS_MEAS_VALUE_VSPEED);
        } else {
            changeType(9, IBUS_MEAS_TYPE1_PRES, IBUS_MEAS_VALUE_PRES);
        }
        changeType(15, IBUS_MEAS_TYPE1_S85, IBUS_MEAS_VALUE_STATUS);
    }
    if (type == 7 || type == 8) {
        changeType(2, IBUS_MEAS_TYPE1_GPS_STATUS, IBUS_MEAS_VALUE_GPS_STATUS);
        changeType(9, IBUS_MEAS_TYPE1_ARMED, IBUS_MEAS_VALUE_ARMED);
        changeType(15, IBUS_MEAS_TYPE1_FLIGHT_MODE, IBUS_MEAS_VALUE_MODE);
    }
    if (type == 6 || type == 7 || type == 8) {
        if ((batteryCurrentMeterType != NULL
                 ? batteryCurrentMeterType()
                 : (uint8_t)batteryMetersConfig.current.type) ==
            IBUS_TELEMETRY_CURRENT_SENSOR_VIRTUAL) {
            changeType(3, IBUS_MEAS_TYPE1_FUEL, IBUS_MEAS_VALUE_FUEL);
        } else {
            changeType(3, IBUS_MEAS_TYPE1_BAT_CURR, IBUS_MEAS_VALUE_CURRENT);
        }
        changeType(4, IBUS_MEAS_TYPE1_CMP_HEAD, IBUS_MEAS_VALUE_HEADING);
        changeType(6, IBUS_MEAS_TYPE1_CLIMB_RATE, IBUS_MEAS_VALUE_CLIMB);
        changeType(5, IBUS_MEAS_TYPE1_COG, IBUS_MEAS_VALUE_COG);
        changeType(7, IBUS_MEAS_TYPE1_YAW, IBUS_MEAS_VALUE_ACC_Z);
        changeType(8, IBUS_MEAS_TYPE1_GPS_DIST, IBUS_MEAS_VALUE_DIST);
        if (speed) {
            changeType(10, IBUS_MEAS_TYPE1_GROUND_SPEED,
                       IBUS_MEAS_VALUE_SPEED);
        } else {
            changeType(10, IBUS_MEAS_TYPE1_SPE, IBUS_MEAS_VALUE_SPE);
        }
        changeType(11, IBUS_MEAS_TYPE1_GPS_LAT, IBUS_MEAS_VALUE_GPS_LAT);
        changeType(12, IBUS_MEAS_TYPE1_GPS_LON, IBUS_MEAS_VALUE_GPS_LON);
        changeType(13, IBUS_MEAS_TYPE1_GPS_ALT, IBUS_MEAS_VALUE_GALT4);
        changeType(14, IBUS_MEAS_TYPE1_ALT, IBUS_MEAS_VALUE_ALT4);
    }
}

static uint8_t readTypeParam(void)
{
    int32_t value = 0;

    if (!paramGet("ibus_telemetry_type", &value) || value < 0 ||
        value > 255) {
        return 0;
    }
    return (uint8_t)value;
}

static void loadTable(void)
{
    s_typeParam = readTypeParam();
    buildTable(s_typeParam);
    s_paramStamp = paramChangeCount();
}

static void applyTable(ibusSlaveState_t *state)
{
    for (uint8_t addr = 0; addr < IBUS_TELEMETRY_ADDRESS_COUNT; addr++) {
        ibusSlaveSetAddressTypeState(state, addr, s_table[addr].type,
                                     s_table[addr].size);
    }
}

static bool gnssReady(void)
{
    return gnssSolutionHasCommunication != NULL &&
           gnssSolutionHasCommunication();
}

static uint8_t flightModeForTelemetry(void)
{
    const uint32_t mask = rcModesGetBoxMask();
    const navState_t nav = navGetMode();

    if (FLIGHT_MODE(FAILSAFE_MODE)) {
        return IBUS_FLM_FAILSAFE;
    }
    if (mask & (1u << BOXMANUAL)) {
        return IBUS_FLM_MANUAL;
    }
    if (mask & (1u << BOXNAVLAUNCH)) {
        return IBUS_FLM_LAUNCH;
    }
    if (nav == NAV_RTH || (mask & (1u << BOXNAVRTH))) {
        return IBUS_FLM_RTH;
    }
    if (nav == NAV_LOITER || (mask & (1u << BOXNAVPOSHOLD))) {
        return IBUS_FLM_POSITION_HOLD;
    }
    if (nav == NAV_WP || (mask & (1u << BOXNAVWP))) {
        return IBUS_FLM_MISSION;
    }
    if (mask & (1u << BOXNAVALTHOLD)) {
        return IBUS_FLM_ALTITUDE_HOLD;
    }
    if (mask & (1u << BOXANGLE)) {
        return IBUS_FLM_ANGLE;
    }
    if (mask & (1u << BOXHORIZON)) {
        return IBUS_FLM_HORIZON;
    }
    return STATE(AIRMODE_ACTIVE) ? IBUS_FLM_ACRO_AIR : IBUS_FLM_ACRO;
}

/* iNav ibus_shared.c:141-149: NO_FIX -> 1, 2D -> 2, 3D -> 3. */
static uint8_t fixByte(const gnssFix_t *fix)
{
    if (fix->fixType >= 2U) {
        return 3U;
    }
    return (uint8_t)(fix->fixType + 1U);
}

/* iNav ibus_shared.c:231-245 IBUS_MEAS_VALUE_STATUS. */
static uint16_t statusWord(bool hasCommunication, const gnssFix_t *fix)
{
    uint16_t status = kMode1[flightModeForTelemetry()];
    uint8_t satellites;

    if (!hasCommunication) {
        return status;
    }
    if (fix == NULL) {
        return status;
    }
    satellites = fix->satellites > 99U ? 99U : fix->satellites;
    status = (uint16_t)(status + (uint16_t)satellites * 1000U);
    status = (uint16_t)(status + fixByte(fix) * 100U);
    if (positionGetOrigin(NULL, NULL)) {
        status = (uint16_t)(status + 500U);
    }
    {
        uint16_t hdop = (uint16_t)(fix->hdop / 1000U);

        if (hdop > 9U) {
            hdop = 9U;
        }
        status = (uint16_t)(status + hdop * 10U);
    }
    return status;
}

/* iNav ibus_shared.c:250-270: HOME_DIR and HOME_DIST from the active origin. */
static uint16_t homeBearingCdeg(void)
{
    int32_t latE7;
    int32_t lonE7;
    const position_t *pos = positionGet();

    if (pos == NULL || !pos->valid || !positionGetOrigin(&latE7, &lonE7)) {
        return 0;
    }
    return (uint16_t)waypointBearingCdeg(pos, waypointHome());
}

static uint32_t homeDistanceCm(void)
{
    int32_t latE7;
    int32_t lonE7;
    const position_t *pos = positionGet();
    int32_t distanceCm;

    if (pos == NULL || !pos->valid || !positionGetOrigin(&latE7, &lonE7)) {
        return 0;
    }
    distanceCm = waypointDistanceCm(pos, waypointHome());
    if (distanceCm <= 0) {
        return 0;
    }
    return (uint32_t)distanceCm;
}

/* iNav ibus_shared.c:151-160: baro temperature, else IMU temperature. */
static uint16_t temperatureValue(void)
{
    baroSample_t baro;
    imuSample_t imu;
    int16_t decideg = -400;

    if (sensorBusGetBaro(&baro)) {
        decideg = (int16_t)(baro.temperatureCentiC / 10);
    } else if (sensorBusGetImu(&imu)) {
        decideg = (int16_t)(imu.tempCentiC / 10);
    }
    if (decideg < -400) {
        decideg = -400;
    }
    return (uint16_t)(decideg + IBUS_TEMPERATURE_OFFSET);
}

/* iNav ibus_shared.c:162-193: ESC rpm/100, else throttle percent. */
static uint16_t rpmValue(void)
{
    escSensorData_t *esc = escSensorGetData();

    if (esc != NULL && esc->dataAge <= ESC_DATA_MAX_AGE) {
        return (uint16_t)(esc->rpm / 100u);
    }
    {
        int32_t throttle = rxGetChannelValue(RC_CHANNEL_THROTTLE);

        if (throttle < 1000) {
            throttle = 1000;
        } else if (throttle > 2000) {
            throttle = 2000;
        }
        return (uint16_t)((throttle - 1000) * 100 / 1000);
    }
}

/* iNav ibus_shared.c:218-221 IBUS_MEAS_VALUE_MODE (Mode2 table). */
static uint16_t modeValue(void)
{
    return kMode2[flightModeForTelemetry()];
}

/* iNav ibus_shared.c:213-217: ARMED is inverted for base types below 8. */
static uint16_t armedValue(uint8_t typeParam)
{
    const bool armed = rcOutputIsArmed();

    if ((typeParam & 0x7Fu) < 8u) {
        return armed ? 0u : 1u;
    }
    return armed ? 1u : 0u;
}

static uint32_t gpsGroundSpeed(const gnssFix_t *fix, bool ready)
{
    return ready ? (uint32_t)fix->speedCms : 0u;
}

static uint32_t gpsAltitudeCm(const gnssFix_t *fix, bool ready)
{
    return ready ? (uint32_t)(fix->altMm / 10) : 0u;
}

/*
 * iNav dispatchMeasurementRequest() (telemetry/ibus_shared.c:138-388).  The
 * return value is widened so a 4-byte row keeps its full int32 bit pattern;
 * 2-byte rows return the zero-extended uint16 iNav writes with
 * sendIbusMeasurement2().
 */
static uint32_t measurementValue(uint8_t value, uint8_t typeParam)
{
    gnssFix_t fix;
    attitudeSnapshot_t attitude;
    const bool haveFix = gnssGetFix(&fix);
    const bool ready = haveFix && gnssReady();
    const bool haveAttitude = attitudeGetSnapshot(&attitude) && attitude.valid;

    switch (value) {
    case IBUS_MEAS_VALUE_TEMPERATURE:
        return temperatureValue();
    case IBUS_MEAS_VALUE_RPM:
        return rpmValue();
    case IBUS_MEAS_VALUE_EXTERNAL_VOLTAGE:
        return getBatteryVoltage();
    case IBUS_MEAS_VALUE_CURRENT:
        return isAmperageConfigured() ? (uint16_t)getAmperage() : 0u;
    case IBUS_MEAS_VALUE_FUEL:
        return isAmperageConfigured() ? (uint32_t)getMAhDrawn() : 0u;
    case IBUS_MEAS_VALUE_CLIMB:
        return (uint32_t)(uint16_t)(altEstimatorGet()->climbCms / Q16_ONE);
    case IBUS_MEAS_VALUE_ACC_Z:
        return haveAttitude ? (uint16_t)attitude.yawCentideg : 0u;
    case IBUS_MEAS_VALUE_ACC_Y:
        return haveAttitude
                   ? (uint32_t)(uint16_t)(-attitude.pitchCentideg)
                   : 0u;
    case IBUS_MEAS_VALUE_ACC_X:
        return haveAttitude ? (uint16_t)attitude.rollCentideg : 0u;
    case IBUS_MEAS_VALUE_VSPEED: {
        float cms = 0.0f;

        if (bridgeGetAirspeedCms != NULL) {
            cms = bridgeGetAirspeedCms();
        }
        if (bridgeHasValidReading != NULL && !bridgeHasValidReading()) {
            cms = 0.0f;
        }
        /* iNav sends (uint16_t)getAirspeedEstimate(): cm/s, truncated. */
        if (!(cms > 0.0f)) {
            return 0u;
        }
        if (cms >= 65535.0f) {
            return 65535u;
        }
        return (uint32_t)(uint16_t)cms;
    }
    case IBUS_MEAS_VALUE_ARMED:
        return armedValue(typeParam);
    case IBUS_MEAS_VALUE_MODE:
        return modeValue();
    case IBUS_MEAS_VALUE_PRES: {
        baroSample_t baro;

        if (!sensorBusBaroDetected() || !sensorBusGetBaro(&baro) ||
            baro.pressurePa <= 0) {
            return 0u;
        }
        return (uint16_t)(baro.pressurePa / 10);
    }
    case IBUS_MEAS_VALUE_ALT:
        return sensorBusBaroDetected()
                   ? (uint16_t)baroGetLatestAltitude()
                   : 0u;
    case IBUS_MEAS_VALUE_ALT4:
        return sensorBusBaroDetected()
                   ? (uint32_t)(int32_t)baroGetLatestAltitude()
                   : 0u;
    case IBUS_MEAS_VALUE_STATUS: {
        const bool communication = gnssSolutionHasCommunication != NULL &&
                                   gnssSolutionHasCommunication();

        return statusWord(communication, haveFix ? &fix : NULL);
    }
    case IBUS_MEAS_VALUE_HEADING:
        return ready ? (uint16_t)(homeBearingCdeg() / 100) : 0u;
    case IBUS_MEAS_VALUE_DIST:
        return ready ? (uint16_t)(homeDistanceCm() / IBUS_M_PER_CM) : 0u;
    case IBUS_MEAS_VALUE_SPE:
        return ready ? (uint16_t)(gpsGroundSpeed(&fix, ready) * 36u / 100u)
                     : 0u;
    case IBUS_MEAS_VALUE_SPEED:
        return ready ? (uint16_t)gpsGroundSpeed(&fix, ready) : 0u;
    case IBUS_MEAS_VALUE_COG:
        return ready ? (uint16_t)(fix.courseCdeg / 100) : 0u;
    case IBUS_MEAS_VALUE_GPS_STATUS:
        return ready ? (uint16_t)(((uint16_t)fixByte(&fix) << 8) +
                                  fix.satellites)
                     : 0u;
    case IBUS_MEAS_VALUE_GPS_LAT:
        return ready ? (uint32_t)(int32_t)fix.latE7 : 0u;
    case IBUS_MEAS_VALUE_GPS_LON:
        return ready ? (uint32_t)(int32_t)fix.lonE7 : 0u;
    case IBUS_MEAS_VALUE_GPS_LAT1:
        return ready
                   ? (uint32_t)(uint16_t)(fix.latE7 / 100000)
                   : 0u;
    case IBUS_MEAS_VALUE_GPS_LON1:
        return ready
                   ? (uint32_t)(uint16_t)(fix.lonE7 / 100000)
                   : 0u;
    case IBUS_MEAS_VALUE_GPS_LAT2:
        return ready
                   ? (uint32_t)(uint16_t)((fix.latE7 % 100000) / 10)
                   : 0u;
    case IBUS_MEAS_VALUE_GPS_LON2:
        return ready
                   ? (uint32_t)(uint16_t)((fix.lonE7 % 100000) / 10)
                   : 0u;
    case IBUS_MEAS_VALUE_GALT4:
        return ready ? gpsAltitudeCm(&fix, ready) : 0u;
    case IBUS_MEAS_VALUE_GALT:
        return ready ? (uint16_t)(fix.altMm / 1000) : 0u;
    default:
        return 0u;
    }
}

bool ibusTelemetryInit(void)
{
    loadTable();
    applyTable(ibusSlaveDefaultState());
    return true;
}

void ibusTelemetryProcessState(ibusSlaveState_t *state)
{
    if (state == NULL) {
        return;
    }
    if (paramChangeCount() != s_paramStamp) {
        loadTable();
    }
    applyTable(state);
    for (uint8_t addr = 0; addr < IBUS_TELEMETRY_ADDRESS_COUNT; addr++) {
        ibusSlaveSetMeasurementState(
            state, addr, measurementValue(s_table[addr].value, s_typeParam));
    }
}

void ibusTelemetryProcess(void)
{
    ibusTelemetryProcessState(ibusSlaveDefaultState());
}
