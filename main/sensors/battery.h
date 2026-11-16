/*
 * PG_BATTERY_PROFILES and PG_BATTERY_METERS_CONFIG payloads.
 *
 * Provenance: iNav 7.1.0-RC1 src/main/sensors/battery_config_structs.h
 * (batteryProfile_t, batteryMetersConfig_t).  The ADC voltage section
 * (USE_ADC) and USE_POWER_LIMITS are not ported, so the stored structs are the
 * reduced shapes from the project's PG block width table.
 *
 * current.type and voltageSource are iNav enums; the wire layout needs four
 * bytes for each, so they are stored as uint32_t here.  The trailing byte of
 * batteryMetersConfig_t is implicit struct padding, not a field.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define MAX_BATTERY_PROFILE_COUNT 3

typedef struct {
    struct {
        uint32_t value;
        uint32_t warning;
        uint32_t critical;
        uint8_t unit;
    } capacity;

    uint8_t controlRateProfile;

    struct {
        float throttleIdle;
        float throttleScale;
    } motor;

    uint16_t failsafe_throttle;

    /* iNav 7.1.0-RC1 battery_config_structs.h: nav.fw, in declaration order
     * (cruise_throttle, min_throttle, max_throttle, pitch_to_throttle,
     * launch_idle_throttle, launch_throttle) = 11 bytes, padded to 12. */
    struct {
        uint16_t cruise_throttle;
        uint16_t min_throttle;
        uint16_t max_throttle;
        uint8_t pitch_to_throttle;
        uint16_t launch_idle_throttle;
        uint16_t launch_throttle;
    } nav;
} batteryProfile_t;

typedef struct {
    struct {
        int16_t scale;
        int16_t offset;
        uint32_t type;
    } current;

    uint32_t voltageSource;
    uint32_t cruise_power;
    uint16_t idle_power;
    uint8_t rth_energy_margin;
    float throttle_compensation_weight;
} batteryMetersConfig_t;

_Static_assert(sizeof(batteryProfile_t) == 44,
               "batteryProfile_t must match the PG block width table");
_Static_assert(sizeof(batteryMetersConfig_t) == 24,
               "batteryMetersConfig_t must match the PG block width table");

extern batteryProfile_t batteryProfiles[MAX_BATTERY_PROFILE_COUNT];
extern batteryMetersConfig_t batteryMetersConfig;

/*
 * iNav 8.0 src/main/sensors/battery.h:66,78 predicates, reduced to the sources
 * this board can have.  USE_ADC is not ported, so the only selectable sources
 * are "none" and the ESC telemetry link: voltageSource 0 is the unconfigured
 * value (BAT_VOLTAGE_RAW) and current.type 0 is CURRENT_SENSOR_NONE.  The
 * amperage predicate also requires FEATURE_CURRENT_METER (battery.c:521-524).
 */
bool isBatteryVoltageConfigured(void);
bool isAmperageConfigured(void);

/*
 * iNav 8.0 sensors/battery.h:83-88.  Values and order are the wire/OSD
 * contract, so the enumerators keep iNav's numbering.
 */
typedef enum {
    BATTERY_OK = 0,
    BATTERY_WARNING,
    BATTERY_CRITICAL,
    BATTERY_NOT_PRESENT
} batteryState_e;

/* Reset the measurement state; iNav battery.c:198-205. */
void batteryInit(void);

/*
 * One battery monitor tick.  iNav fc_tasks.c:644-649 schedules it at 50 Hz;
 * timeDeltaUs is the elapsed microseconds since the previous call.
 */
void batteryUpdate(uint32_t timeDeltaUs);

/* Filtered pack voltage in 0.01 V, zero while no pack is present. */
uint16_t getBatteryVoltage(void);

/* iNav sensors/battery.c:526-529: filtered current in 0.01 A. */
int16_t getAmperage(void);

/* iNav sensors/battery.c:536-539: consumed charge since boot in mAh. */
int32_t getMAhDrawn(void);

/* Present/absent as batteryUpdate() last resolved it. */
batteryState_e getBatteryState(void);

/* iNav 8.0 battery.c:440-447,487-518; zero while no pack is present. */
uint8_t getBatteryCellCount(void);
uint16_t getBatteryAverageCellVoltage(void);
uint32_t getBatteryRemainingCapacity(void);
bool batteryWasFullWhenPluggedIn(void);
bool batteryUsesCapacityThresholds(void);

/* NULL for an index outside [0, MAX_BATTERY_PROFILE_COUNT). */
const batteryProfile_t *batteryProfileGet(uint8_t index);
/* The active profile; a corrupt index falls back to profile 0. */
const batteryProfile_t *currentBatteryProfile(void);
