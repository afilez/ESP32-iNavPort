/*
 * Fake rangefinder driver for SIL and tests.
 *
 * Port of iNav 8.0 io/rangefinder_fake.c:44-83; read semantics are copied
 * verbatim: one injected sample per read, then NO_NEW_DATA.
 */
#include "sensors/rangefinder.h"

#include <stdbool.h>
#include <stdint.h>

/* iNav io/rangefinder_fake.c:44-45. */
static bool s_hasNewData = false;
static int32_t s_sensorData = RANGEFINDER_NO_NEW_DATA;

/* iNav io/rangefinder_fake.c:47-51. */
static bool fakeRangefinderDetect(void)
{
    return true;
}

/* iNav io/rangefinder_fake.c:53-59. */
static void fakeRangefinderInit(void)
{
}

static void fakeRangefinderUpdate(void)
{
}

/* iNav io/rangefinder_fake.c:61-70. */
static int32_t fakeRangefinderGetDistance(void)
{
    if (s_hasNewData) {
        s_hasNewData = false;
        return (s_sensorData > 0) ? s_sensorData : RANGEFINDER_OUT_OF_RANGE;
    }

    return RANGEFINDER_NO_NEW_DATA;
}

/* iNav io/rangefinder_fake.c:72-76. */
void fakeRangefindersSetData(int32_t data)
{
    s_sensorData = data;
    s_hasNewData = true;
}

/* iNav io/rangefinder_fake.c:78-83. */
virtualRangefinderVTable_t rangefinderFakeVtable = {
    .detect = fakeRangefinderDetect,
    .init = fakeRangefinderInit,
    .update = fakeRangefinderUpdate,
    .read = fakeRangefinderGetDistance
};