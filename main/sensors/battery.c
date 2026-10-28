/*
 * Battery configuration predicates.
 *
 * Provenance: iNav 6.0 src/main/sensors/battery.c:450-453,521-524.  iNav gates
 * the voltage predicate on FEATURE_VBAT and the amperage predicate on
 * FEATURE_CURRENT_METER; this tree has neither feature bit nor an ADC HAL, so
 * the fixed judgement is the source selection alone.
 */
#include "sensors/battery.h"

#include "config/pg.h"

bool isBatteryVoltageConfigured(void)
{
    return batteryMetersConfig.voltageSource != 0u;
}

bool isAmperageConfigured(void)
{
    return batteryMetersConfig.current.type != 0u;
}

const batteryProfile_t *batteryProfileGet(uint8_t index)
{
    if (index >= MAX_BATTERY_PROFILE_COUNT) {
        return NULL;
    }
    return &batteryProfiles[index];
}

const batteryProfile_t *currentBatteryProfile(void)
{
    uint8_t index = systemConfig.current_battery_profile_index;

    if (index >= MAX_BATTERY_PROFILE_COUNT) {
        index = 0;
    }
    return &batteryProfiles[index];
}
