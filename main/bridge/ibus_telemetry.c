/*
 * IBUS telemetry policy.
 *
 * The receiver polls the slave for every address in the iNav 8.0 default
 * table.  This module maps the project's existing sensor, attitude, battery,
 * GNSS and navigation values onto that 16-address measurement set following
 * iNav src/main/telemetry/ibus_shared.c:151-375.  A source that is not
 * available writes zero, exactly like iNav, so the table never carries stale
 * values.  Both links stay non-blocking: the getters are pure lookups.
 */

#include "ibus_telemetry.h"

#include <math.h>
#include <stdint.h>

#if !defined(TEST_MODE)
#include "target_config.h"
#endif

#include "attitude/attitude.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "nav/alt_estimator.h"
#include "nav/nav.h"
#include "nav/nmea.h"
#include "nav/position.h"
#include "nav/waypoint.h"
#include "protocol/ibus/ibus_slave.h"
#include "rc/failsafe.h"
#include "sensors/battery.h"
#include "sensors/sensor_bus.h"

/*
 * iNav SENSOR_GPS (ibus_shared.c:141-149,291-330) is the IBUS communication
 * gate, not GPS_FIX.  Weak so host tests can provide their own double.
 */
__attribute__((weak)) bool gnssSolutionHasCommunication(void);

#define IBUS_TELEMETRY_TEMPERATURE_OFFSET 400 /* iNav ibus_shared.c:59 */
#define IBUS_TELEMETRY_M_PER_CM 100

/* iNav flightModeForTelemetry_e, used by the STATUS packing. */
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
    IBUS_FLM_ANGLEHOLD
} ibusFlightMode_e;

/*
 * iNav flightModeToIBusTelemetryMode1[FLM_COUNT] (ibus_shared.c:145).
 * The project has no COURSE_HOLD/CRUISE/LAUNCH boxes, so those fall through
 * to ACRO/MANUAL through getFlightMode().
 */
static const uint8_t kIbusMode1[IBUS_FLM_ANGLEHOLD + 1] = {
    0, 1, 1, 3, 2, 5, 6, 7, 4, 4, 8, 9, 9, 0
};

static ibusFlightMode_e ibusTelemetryFlightMode(void)
{
    const uint32_t mask = rcModesGetBoxMask();
    const navState_t nav = navGetMode();

    if (FLIGHT_MODE(FAILSAFE_MODE)) {
        return IBUS_FLM_FAILSAFE;
    }
    if (mask & (1u << BOXMANUAL)) {
        return IBUS_FLM_MANUAL;
    }
    if (nav == NAV_RTH || (mask & (1u << BOXNAVRTH))) {
        return IBUS_FLM_RTH;
    }
    if (mask & (1u << BOXNAVPOSHOLD)) {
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
    return IBUS_FLM_ACRO;
}

/*
 * iNav IBUS_MEAS_VALUE_STATUS (ibus_shared.c:231-245): mode in the low
 * decimal digits, satellites x1000, fix x100, home flag 500, HDOP x10.
 */
static uint8_t ibusTelemetryFixByte(const gnssFix_t *fix)
{
    /* iNav ibus_shared.c:141-149: NO_FIX -> 1, 2D -> 2, 3D -> 3. */
    if (fix->fixType >= 2U) {
        return 3U;
    }
    return (uint8_t)(fix->fixType + 1U);
}

static uint16_t ibusTelemetryStatus(const gnssFix_t *fix,
                                    bool hasCommunication)
{
    const gnssFix_t noFix = { 0 };
    uint16_t status = kIbusMode1[ibusTelemetryFlightMode()];
    uint8_t satellites;

    /* Without SENSOR_GPS the status word carries the mode only. */
    if (!hasCommunication) {
        return status;
    }
    if (fix == NULL) {
        fix = &noFix;
    }
    satellites = fix->satellites > 99U ? 99U : fix->satellites;
    status = (uint16_t)(status + (uint16_t)satellites * 1000U);
    status = (uint16_t)(status + ibusTelemetryFixByte(fix) * 100U);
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

static uint16_t ibusTelemetryBaroTemperature(void)
{
    baroSample_t baro;
    int32_t decideg;

    if (!sensorBusGetBaro(&baro)) {
        return 0;
    }
    decideg = (int32_t)baro.temperatureCentiC / 10;
    if (decideg < -400) {
        decideg = -400;
    }
    return (uint16_t)(decideg + IBUS_TELEMETRY_TEMPERATURE_OFFSET);
}

extern const altEstimate_t *altEstimatorGet(void) __attribute__((weak));

/*
 * iNav's IBUS altitude row reports the ground-relative altitude, not the
 * absolute pressure altitude.  The fused Z estimator is the single altitude
 * source; an invalid or negative estimate writes zero like every other
 * unavailable IBUS measurement.
 */
static uint16_t ibusTelemetryBaroAltitudeCm(void)
{
    const altEstimate_t *estimate =
        altEstimatorGet != NULL ? altEstimatorGet() : NULL;

    if (estimate == NULL || !estimate->valid || estimate->altitudeCm <= 0) {
        return 0;
    }
    if (estimate->altitudeCm > (int32_t)UINT16_MAX) {
        return UINT16_MAX;
    }
    return (uint16_t)estimate->altitudeCm;
}

static uint16_t ibusTelemetryYawCdeg(void)
{
    attitudeSnapshot_t attitude;

    if (!attitudeGetSnapshot(&attitude) || !attitude.valid) {
        return 0;
    }
    return (uint16_t)attitude.yawCentideg;
}

static uint16_t ibusTelemetryCurrent01A(void)
{
    if (!isAmperageConfigured()) {
        return 0;
    }
    return (uint16_t)getAmperage();
}

static uint16_t ibusTelemetryHomeBearingCdeg(void)
{
    int32_t latE7;
    int32_t lonE7;
    const position_t *pos = positionGet();

    if (pos == NULL || !pos->valid ||
        !positionGetOrigin(&latE7, &lonE7)) {
        return 0;
    }
    return (uint16_t)waypointBearingCdeg(pos, waypointHome());
}

static uint16_t ibusTelemetryHomeDistanceM(void)
{
    int32_t latE7;
    int32_t lonE7;
    const position_t *pos = positionGet();
    int32_t distanceCm;

    if (pos == NULL || !pos->valid ||
        !positionGetOrigin(&latE7, &lonE7)) {
        return 0;
    }
    distanceCm = waypointDistanceCm(pos, waypointHome());
    if (distanceCm <= 0) {
        return 0;
    }
    return (uint16_t)(distanceCm / IBUS_TELEMETRY_M_PER_CM);
}

/*
 * GNSS rows follow iNav ibus_shared.c:274-330: course in whole degrees,
 * altitude in metres, latitude/longitude split into whole degrees and the
 * fractional seconds field, and GPS speed converted from cm/s to km/h.
 */
static uint16_t ibusTelemetryGnssCourseDeg(const gnssFix_t *fix)
{
    return (uint16_t)(fix->courseCdeg / 100);
}

static uint16_t ibusTelemetryGnssAltitudeM(const gnssFix_t *fix)
{
    return (uint16_t)(fix->altMm / 1000);
}

static uint16_t ibusTelemetryGnssLatSeconds(const gnssFix_t *fix)
{
    return (uint16_t)((fix->latE7 % 100000) / 10);
}

static uint16_t ibusTelemetryGnssLonSeconds(const gnssFix_t *fix)
{
    return (uint16_t)((fix->lonE7 % 100000) / 10);
}

static uint16_t ibusTelemetryGnssLatDegrees(const gnssFix_t *fix)
{
    return (uint16_t)(fix->latE7 / 100000);
}

static uint16_t ibusTelemetryGnssLonDegrees(const gnssFix_t *fix)
{
    return (uint16_t)(fix->lonE7 / 100000);
}

static uint16_t ibusTelemetryGnssSpeedKmh(const gnssFix_t *fix)
{
    return (uint16_t)(fix->speedCms * 36 / 100);
}

bool ibusTelemetryInit(void)
{
    return true;
}

void ibusTelemetryProcess(void)
{
    gnssFix_t fix;
    bool haveFix;
    bool hasCommunication;
    ibusSlaveState_t *state = ibusSlaveDefaultState();
    uint16_t gnss[7] = { 0 };

    hasCommunication = gnssSolutionHasCommunication != NULL &&
                       gnssSolutionHasCommunication();
    haveFix = gnssGetFix(&fix);
    if (haveFix && hasCommunication) {
        gnss[0] = ibusTelemetryGnssCourseDeg(&fix);
        gnss[1] = ibusTelemetryGnssAltitudeM(&fix);
        gnss[2] = ibusTelemetryGnssLatSeconds(&fix);
        gnss[3] = ibusTelemetryGnssLonSeconds(&fix);
        gnss[4] = ibusTelemetryGnssLatDegrees(&fix);
        gnss[5] = ibusTelemetryGnssLonDegrees(&fix);
        gnss[6] = ibusTelemetryGnssSpeedKmh(&fix);
    }

    ibusSlaveSetMeasurementState(state, 0, 0);
    ibusSlaveSetMeasurementState(state, 1, getBatteryVoltage());
    ibusSlaveSetMeasurementState(state, 2, ibusTelemetryBaroTemperature());
    ibusSlaveSetMeasurementState(
        state, 3, ibusTelemetryStatus(haveFix ? &fix : NULL, hasCommunication));
    ibusSlaveSetMeasurementState(state, 4, ibusTelemetryYawCdeg());
    ibusSlaveSetMeasurementState(state, 5, ibusTelemetryCurrent01A());
    ibusSlaveSetMeasurementState(state, 6, ibusTelemetryBaroAltitudeCm());
    ibusSlaveSetMeasurementState(state, 7, ibusTelemetryHomeBearingCdeg());
    ibusSlaveSetMeasurementState(state, 8, ibusTelemetryHomeDistanceM());
    ibusSlaveSetMeasurementState(state, 9, gnss[0]);
    ibusSlaveSetMeasurementState(state, 10, gnss[1]);
    ibusSlaveSetMeasurementState(state, 11, gnss[2]);
    ibusSlaveSetMeasurementState(state, 12, gnss[3]);
    ibusSlaveSetMeasurementState(state, 13, gnss[4]);
    ibusSlaveSetMeasurementState(state, 14, gnss[5]);
    ibusSlaveSetMeasurementState(state, 15, gnss[6]);
}
