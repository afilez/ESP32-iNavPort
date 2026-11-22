/*
 * MSP rangefinder driver.
 *
 * Port of iNav 8.0 io/rangefinder_msp.c:47-88.  The frame payload is iNav
 * mspSensorRangefinderDataMessage_t (msp/msp_protocol_v2_sensor_msg.h:33-36):
 * packed { u8 quality; i32 distanceMm; }.
 */
#include "sensors/rangefinder.h"

#include <stdbool.h>
#include <stdint.h>

#include "protocol/msp/msp_protocol.h"

/* iNav io/rangefinder_msp.c:47-48. */
static bool s_hasNewData = false;
static int32_t s_sensorData = RANGEFINDER_NO_NEW_DATA;

/* iNav io/rangefinder_msp.c:50-54. */
static bool mspRangefinderDetect(void)
{
    return true;
}

/* iNav io/rangefinder_msp.c:56-62. */
static void mspRangefinderInit(void)
{
}

static void mspRangefinderUpdate(void)
{
}

/* iNav io/rangefinder_msp.c:64-73. */
static int32_t mspRangefinderGetDistance(void)
{
    if (s_hasNewData) {
        s_hasNewData = false;
        return (s_sensorData > 0) ? s_sensorData : RANGEFINDER_OUT_OF_RANGE;
    }

    return RANGEFINDER_NO_NEW_DATA;
}

/* iNav io/rangefinder_msp.c:75-81. */
void mspRangefinderReceiveNewData(uint8_t *bufferPtr)
{
    const mspSensorRangefinderDataMessage_t *pkt =
        (const mspSensorRangefinderDataMessage_t *)bufferPtr;

    s_sensorData = pkt->distanceMm / 10;
    s_hasNewData = true;
}

/* iNav io/rangefinder_msp.c:83-88. */
virtualRangefinderVTable_t rangefinderMSPVtable = {
    .detect = mspRangefinderDetect,
    .init = mspRangefinderInit,
    .update = mspRangefinderUpdate,
    .read = mspRangefinderGetDistance
};