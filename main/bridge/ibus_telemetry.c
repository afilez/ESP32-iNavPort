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
#include "bridge/fc_bridge.h"
#include "nav/nmea.h"
#include "nav/position.h"
#include "nav/waypoint.h"
#include "protocol/ibus/ibus_slave.h"
#include "rc/rc_channels.h"
#include "sensors/battery.h"
#include "sensors/sensor_bus.h"

#ifndef TARGET_THROTTLE_CHANNEL
#define TARGET_THROTTLE_CHANNEL 3
#endif

#define IBUS_TELEMETRY_TEMPERATURE_OFFSET 400 /* iNav ibus_shared.c:59 */
#define IBUS_TELEMETRY_M_PER_CM 100

/*
 * Address 3 defaults to the RPM type with the STATUS value; with no ESC
 * sensor iNav falls back to throttle percent (ibus_shared.c:171-184).
 */
static uint16_t ibusTelemetryThrottlePercent(void)
{
    const rcChannels_t *rc = fcBridgeGetChannels();
    uint32_t us;
    uint8_t index;

    if (rc == NULL || !rc->valid || TARGET_THROTTLE_CHANNEL < 1) {
        return 0;
    }
    index = (uint8_t)(TARGET_THROTTLE_CHANNEL - 1);
    if (index >= RC_CHANNEL_COUNT) {
        return 0;
    }
    us = rc->us[index];
    if (us <= RC_CHANNEL_MIN_US) {
        return 0;
    }
    if (us >= RC_CHANNEL_MAX_US) {
        return 100;
    }
    return (uint16_t)((us - RC_CHANNEL_MIN_US) * 100u /
                      (RC_CHANNEL_MAX_US - RC_CHANNEL_MIN_US));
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

/*
 * iNav reports baro.BaroAlt, which is measured against a ground calibration.
 * This tree keeps baro pressure only, so the OSD pressure-to-altitude relation
 * is the available barometric altitude; zero when no baro sample exists.
 */
static uint16_t ibusTelemetryBaroAltitudeCm(void)
{
    baroSample_t baro;
    float ratio;
    float altitudeM;

    if (!sensorBusGetBaro(&baro) || baro.pressurePa <= 0) {
        return 0;
    }
    ratio = (float)baro.pressurePa / 101325.0f;
    altitudeM = 44330.0f * (1.0f - powf(ratio, 0.1903f));
    if (altitudeM <= 0.0f) {
        return 0;
    }
    return (uint16_t)(altitudeM * (float)IBUS_TELEMETRY_M_PER_CM);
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
    ibusSlaveState_t *state = ibusSlaveDefaultState();
    uint16_t gnss[7] = { 0 };

    haveFix = gnssGetFix(&fix) && fix.valid;
    if (haveFix) {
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
    ibusSlaveSetMeasurementState(state, 3, ibusTelemetryThrottlePercent());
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
