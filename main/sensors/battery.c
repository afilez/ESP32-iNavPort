/*
 * Battery configuration predicates and the measurement model.
 *
 * Provenance: iNav 6.0 src/main/sensors/battery.c:450-453,521-524 for the
 * predicates; iNav 8.0 sensors/battery.c:265-312,344-447,463-470 and
 * common/filter.c:47-50,93-104 for the model.
 *
 * iNav gates the voltage predicate on FEATURE_VBAT and the amperage predicate
 * on FEATURE_CURRENT_METER; this tree has neither feature bit nor an ADC HAL,
 * so the fixed judgement is the source selection alone.
 */
#include "sensors/battery.h"

#include "config/param.h"
#include "config/pg.h"
#include "fc/hil.h"
#include "platform.h"
#include "protocol/ibus/ibus_esc.h"

/* iNav sensors/battery.c:66-72 */
#define VBATT_PRESENT_THRESHOLD 220
#define VBATT_STABLE_DELAY      40
#define VBATT_LPF_FREQ          1

/* iNav sensors/esc_sensor.h:42 */
#define ESC_DATA_MAX_AGE        10

/* iNav sensors/battery_config_structs.h:38-43 */
#define VOLTAGE_SENSOR_NONE     0
#define VOLTAGE_SENSOR_ADC      1
#define VOLTAGE_SENSOR_ESC      2

#define TWO_PI_F 6.28318530717958647692f

static uint16_t s_vbat;
static batteryState_e s_batteryState = BATTERY_NOT_PRESENT;
static float s_vbatFilterState;
static float s_vbatFilterRc;
static bool s_stablePending;
static uint32_t s_stableDetectMs;

/*
 * PT1 low pass, iNav common/filter.c:47-50,93-104.  The returned value is the
 * filter state; the caller stores it as an integer like iNav's uint16_t vbat.
 */
static float pt1FilterApply4(float *state, float *rc, float input, float fCut,
                             float dT)
{
    float alpha;

    if (*rc == 0.0f) {
        *rc = 1.0f / (TWO_PI_F * fCut);
    }
    alpha = dT / (*rc + dT);
    *state = *state + alpha * (input - *state);
    return *state;
}

/*
 * iNav sensors/battery.c:265-297 source switch, reading the parameter that
 * currently owns vbat_meter_type.  The PG block migration is task 2.2.
 */
static uint16_t sampleBatteryVoltage(void)
{
    int32_t meterType = VOLTAGE_SENSOR_NONE;

    (void)paramGet("vbat_meter_type", &meterType);
    switch (meterType) {
        case VOLTAGE_SENSOR_ESC:
            {
                ibusEscVoltage_t esc;

                /* iNav battery.c:274-286 takes the ESC sample only while it is
                 * fresh (esc_sensor.h:42); the project struct carries the
                 * millisecond stamp instead of a data age. */
                if (ibusEscGetVoltage(&esc) && esc.valid &&
                    (uint32_t)(platformMillis() - esc.lastUpdateMs) <=
                        ESC_DATA_MAX_AGE) {
                    return esc.voltage01V;
                }
                return 0u;
            }
        case VOLTAGE_SENSOR_ADC:
            /* iNav battery.c:267-271 calls getVBatSample(); this board has no
             * ADC voltage meter, so the sample is zero. */
        case VOLTAGE_SENSOR_NONE:
        default:
            return 0u;
    }
}

/*
 * iNav sensors/battery.c:265-312.  The HIL override runs after the source
 * switch and returns before the filter, so a simulated pack is never smoothed.
 */
static void updateBatteryVoltage(uint32_t timeDeltaUs, bool justConnected)
{
    uint16_t sample = sampleBatteryVoltage();

    s_vbat = sample;

    if (hilIsActive() &&
        (hilGetSimulatorFlags() & HIL_FLAG_SIMULATE_BATTERY) != 0u) {
        uint8_t simulatorVbatDeciVolt = 0;

        /* battery.c:300-303; the sample stamp is milliseconds, converted to
         * the 0.01 V unit the rest of the model uses. */
        (void)hilGetVbat(&simulatorVbatDeciVolt);
        s_vbat = (uint16_t)simulatorVbatDeciVolt * 10u;
        return;
    }

    if (justConnected) {
        s_vbatFilterState = (float)sample;
    } else {
        s_vbat = (uint16_t)pt1FilterApply4(&s_vbatFilterState,
                                           &s_vbatFilterRc, (float)sample,
                                           VBATT_LPF_FREQ,
                                           (float)timeDeltaUs * 0.000001f);
    }
}

void batteryInit(void)
{
    /* iNav battery.c:198-205 clears the state machine; the filter is a
     * function-static in iNav and starts at zero, which this module state has
     * to do explicitly. */
    s_batteryState = BATTERY_NOT_PRESENT;
    s_vbat = 0;
    s_vbatFilterState = 0.0f;
    s_vbatFilterRc = 0.0f;
    s_stablePending = false;
    s_stableDetectMs = 0;
}

void batteryUpdate(uint32_t timeDeltaUs)
{
    if (s_batteryState == BATTERY_NOT_PRESENT &&
        s_vbat > VBATT_PRESENT_THRESHOLD) {
        /* iNav battery.c:344-350 changes the state immediately, then blocks
         * for VBATT_STABLE_DELAY before reading the settled sample.  Blocking
         * the 50 Hz slot is not allowed here, so the detection instant is
         * recorded and the reset runs on the first tick at or after 40 ms.
         * The sample and the reset value are the same; only the sampling
         * instant moves by at most one task period. */
        s_batteryState = BATTERY_OK;
        s_stablePending = true;
        s_stableDetectMs = platformMillis();
        return;
    }

    if (s_stablePending) {
        if ((uint32_t)(platformMillis() - s_stableDetectMs) <
            VBATT_STABLE_DELAY) {
            return;
        }
        s_stablePending = false;
        updateBatteryVoltage(timeDeltaUs, true);
        return;
    }

    updateBatteryVoltage(timeDeltaUs, false);

    /* iNav battery.c:373-379: the filter capacitor discharges slowly, so the
     * absent transition uses the same present threshold. */
    if (s_batteryState != BATTERY_NOT_PRESENT &&
        s_vbat <= VBATT_PRESENT_THRESHOLD) {
        s_batteryState = BATTERY_NOT_PRESENT;
    }
}

uint16_t getBatteryVoltage(void)
{
    /* iNav battery.c:463-470 returns sagCompensatedVBat for
     * BAT_VOLTAGE_SAG_COMP.  Sag compensation needs the power meter that
     * powerMeterUpdate()/sagCompensatedVBatUpdate() drive from an ADC, which
     * this tree does not have, so both selections report the measured value
     * instead of inventing a compensated one. */
    return s_vbat;
}

batteryState_e getBatteryState(void)
{
    return s_batteryState;
}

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
