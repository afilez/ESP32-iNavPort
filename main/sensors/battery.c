/*
 * Battery configuration predicates and the measurement model.
 *
 * Provenance: iNav 7.1.0-RC1 src/main/sensors/battery.c:450-453 for the predicates;
 * iNav 8.0 sensors/battery.c:265-312,344-447,463-470,487-524 and
 * common/filter.c:47-50,93-104 for the model.
 *
 * iNav stores the cell count, the four cell thresholds and the capacity
 * triple in batteryProfile_t under USE_ADC (battery_config_structs.h:63-137);
 * this tree keeps them in ordinary parameters and in the battery profile PG
 * block.  Field ownership:
 *
 *   batteryProfile_t.cells            -> parameter bat_cells
 *   batteryProfile_t.voltage.cellDetect  -> parameter vbat_cell_detect_voltage
 *   batteryProfile_t.voltage.cellMax     -> parameter vbat_max_cell_voltage
 *   batteryProfile_t.voltage.cellMin     -> parameter vbat_min_cell_voltage
 *   batteryProfile_t.voltage.cellWarning -> parameter
 *                                            vbat_warning_cell_voltage
 *   batteryProfile_t.capacity.value      -> batteryProfiles[].capacity.value
 *   batteryProfile_t.capacity.warning    -> batteryProfiles[].capacity.warning
 *   batteryProfile_t.capacity.critical   -> batteryProfiles[].capacity.critical
 *   batteryMetersConfig_t.capacity_unit -> batteryProfiles[].capacity.unit
 *                                          (single owner, also the wire field)
 *   vbat_scale/vbat_meter_type/vbat_adc_channel
 *   current_meter_scale/offset/type/current_adc_channel/bat_voltage_src
 *                                     -> parameter table (writable authority)
 *   batteryMetersConfig_t.current.*, voltageSource
 *                                     -> runtime projection refreshed from the
 *                                        parameter table
 */
#include "sensors/battery.h"

#include "config/feature_map.h"
#include "config/param.h"
#include "config/pg.h"
#include "fc/hil.h"
#include "math/div64.h"
#include "platform.h"
#include "units.h"
#include "sensors/adc.h"
#include "sensors/esc_sensor.h"

/* iNav sensors/battery.c:66-72 */
#define VBATT_PRESENT_THRESHOLD 220
#define VBATT_STABLE_DELAY      40
#define VBATT_LPF_FREQ          1
#define VBATT_CELL_FULL_MAX_DIFF 10
#define VBATT_HYSTERESIS        10

/* iNav sensors/battery_config_structs.h:47-50 */
#define BAT_CAPACITY_UNIT_MWH   1

/* iNav sensors/esc_sensor.h:42 */
#define ESC_DATA_MAX_AGE        10

/* iNav sensors/battery.c:73 */
#define AMPERAGE_LPF_FREQ       1

/*
 * Host tests provide a fake adcGetMillivolts(); the firmware links
 * sensors/adc.c.  The sample is already calibrated pin voltage, so the
 * formulas below keep vbat_scale as the divider ratio only.
 */
extern uint32_t adcGetMillivolts(uint8_t channel) __attribute__((weak));

/* Authoritative typed runtime fields, bound to the parameter table by
 * batteryInit().  Battery/target defaults live here until paramBind copies the
 * loaded value. */
static int32_t s_currentMeterScale;
static int32_t s_currentMeterOffset;
static uint8_t s_currentMeterType;
static uint8_t s_voltageSource;
static uint16_t s_vbatScale;
static uint8_t s_vbatMeterType;
static uint8_t s_vbatAdcChannel;
static uint8_t s_currentAdcChannel;
static uint8_t s_batteryCells;
static uint16_t s_vbatCellDetectVoltage = 425;
static uint16_t s_vbatMaxCellVoltage = 420;
static uint16_t s_vbatMinCellVoltage = 330;
static uint16_t s_vbatWarningCellVoltage = 350;

static uint16_t s_vbat;
static batteryState_e s_batteryState = BATTERY_NOT_PRESENT;
/* PT1 state in Q16.16 volts and the Q16.16 time constant in seconds. */
static int64_t s_vbatFilterState;
static int32_t s_vbatFilterRc;
static bool s_stablePending;
static uint32_t s_stableDetectMs;

/* iNav sensors/battery.c:78-84 */
static uint8_t s_batteryCellCount;
static uint16_t s_batteryFullVoltage;
static uint16_t s_batteryWarningVoltage;
static uint16_t s_batteryCriticalVoltage;
static uint32_t s_batteryRemainingCapacity;
static bool s_batteryUseCapacityThresholds;
static bool s_batteryFullWhenPluggedIn;

/* iNav sensors/battery.c:91-92.  currentMeterUpdate() feeds the ESC sample
 * into the same counters; mWh remains zero because power metering is absent. */
static int16_t s_amperage;
static int64_t s_amperageFilterState;
static int32_t s_amperageFilterRc;
static int64_t s_mAhDrawnRaw;
static int32_t s_mAhDrawn;
static int32_t s_mWhDrawn;

static void batteryBindParams(void)
{
    /* The first eight are the meter projection; the cell fields keep the 50 Hz
     * detectBatteryPack() path free of string lookups. */
    (void)paramBind("current_meter_scale", &s_currentMeterScale);
    (void)paramBind("current_meter_offset", &s_currentMeterOffset);
    (void)paramBind("current_meter_type", &s_currentMeterType);
    (void)paramBind("bat_voltage_src", &s_voltageSource);
    (void)paramBind("vbat_scale", &s_vbatScale);
    (void)paramBind("vbat_meter_type", &s_vbatMeterType);
    (void)paramBind("vbat_adc_channel", &s_vbatAdcChannel);
    (void)paramBind("current_adc_channel", &s_currentAdcChannel);
    (void)paramBind("bat_cells", &s_batteryCells);
    (void)paramBind("vbat_cell_detect_voltage", &s_vbatCellDetectVoltage);
    (void)paramBind("vbat_max_cell_voltage", &s_vbatMaxCellVoltage);
    (void)paramBind("vbat_min_cell_voltage", &s_vbatMinCellVoltage);
    (void)paramBind("vbat_warning_cell_voltage", &s_vbatWarningCellVoltage);
}

/* PG block 45 serialization helpers called from pg.c.  The typed fields above
 * are the runtime authority; the uint32/int16 view conversions live here. */
void batteryMetersPublishView(void)
{
    batteryMetersConfig.current.scale = (int16_t)s_currentMeterScale;
    batteryMetersConfig.current.offset = (int16_t)s_currentMeterOffset;
    batteryMetersConfig.current.type = (uint32_t)s_currentMeterType;
    batteryMetersConfig.voltageSource = (uint32_t)s_voltageSource;
}

void batteryMetersAdoptView(void)
{
    s_currentMeterScale = batteryMetersConfig.current.scale;
    s_currentMeterOffset = batteryMetersConfig.current.offset;
    s_currentMeterType = (uint8_t)batteryMetersConfig.current.type;
    s_voltageSource = (uint8_t)batteryMetersConfig.voltageSource;
    /* Keep the parameter table in step; batteryInit() may bind later. */
    (void)paramSetFromStorage("current_meter_scale", s_currentMeterScale);
    (void)paramSetFromStorage("current_meter_offset", s_currentMeterOffset);
    (void)paramSetFromStorage("current_meter_type", s_currentMeterType);
    (void)paramSetFromStorage("bat_voltage_src", s_voltageSource);
}

static uint32_t readAdcMillivolts(uint8_t channel)
{
    if (adcGetMillivolts == NULL) {
        return 0;
    }
    return adcGetMillivolts(channel);
}

/*
 * iNav sensors/battery.c:456-460: 0.01 V, no voltage offset.  The ESP32 raw
 * conversion is replaced by calibrated pin millivolts; vbat_scale stays the
 * divider ratio and never absorbs ADC chip error.
 */
static uint16_t getVBatSample(void)
{
    uint32_t pinMv = readAdcMillivolts(s_vbatAdcChannel);

    /* pinMv <= 65535 and vbatScale <= 65535, so the product fits uint32.
     * A single 32-bit divu replaces __udivdi3 (audit section 8.3). */
    return (uint16_t)(((uint32_t)pinMv * (uint32_t)s_vbatScale) / 1000U);
}

/*
 * iNav sensors/battery.c:531-535: current in 0.01 A.  scale is 0.1 mV/A and
 * offset is mV.  The pin millivolts come from the calibrated ADC path, so the
 * raw-count scaling of iNav is replaced by the calibrated voltage.
 */
static int16_t getAmperageSample(void)
{
    int32_t scale = s_currentMeterScale;
    int32_t offset = s_currentMeterOffset;
    uint32_t pinMv = readAdcMillivolts(s_currentAdcChannel);
    int32_t microvolts;
    int32_t amperage;

    if (scale == 0) {
        return 0;
    }

    microvolts = (int32_t)pinMv * 1000 - offset * 1000;
    amperage = microvolts / scale;
    if (amperage > INT16_MAX) {
        amperage = INT16_MAX;
    } else if (amperage < INT16_MIN) {
        amperage = INT16_MIN;
    }
    return (int16_t)amperage;
}

/*
 * PT1 low pass, iNav common/filter.c:47-50,93-104, evaluated in Q16.16.
 * rc = 1/(2*pi*fCut) seconds, alpha = dT/(rc+dT); the integer rounding is
 * below one 0.01 V step for the 50 Hz tick, and the state stays in volts.
 */
static int32_t pt1FilterApply4(int64_t *state, int32_t *rc, int32_t input,
                               uint16_t fCut, uint32_t dTUs)
{
    int64_t sample = (int64_t)input << 16;
    int32_t dT;
    int32_t alpha;

    if (*rc == 0) {
        *rc = (int32_t)(((int64_t)Q16_ONE * Q16_ONE) /
                        ((int64_t)RAD_2PI * fCut));
    }
    /* 65536/1e6 = 1024/15625; dTUs is a 50 Hz delta and fits int32 here.
     * The alpha denominator is rc+dT in Q16 ms, also int32. */
    dT = ((int32_t)dTUs * 1024) / 15625;
    alpha = ((int32_t)dT * Q16_ONE) / (*rc + dT);
    *state += ((sample - *state) * alpha) >> 16;
    return (int32_t)((*state + (Q16_ONE / 2)) >> 16);
}

/* iNav sensors/battery.c:265-297 voltage source switch. */
static uint16_t sampleBatteryVoltage(void)
{
    switch (s_vbatMeterType) {
        case VOLTAGE_SENSOR_ESC:
            {
                escSensorData_t *esc = escSensorGetData();

                /* iNav battery.c:274-286 takes the ESC sample only while it is
                 * fresh (esc_sensor.h:42). */
                if (esc != NULL && esc->dataAge <= ESC_DATA_MAX_AGE) {
                    return (uint16_t)esc->voltage;
                }
                return 0u;
            }
        case VOLTAGE_SENSOR_ADC:
            return getVBatSample();
        case VOLTAGE_SENSOR_NONE:
        default:
            return 0u;
    }
}

/*
 * iNav sensors/battery.c:551-617.  ADC and HALL_ADC share the raw ADC formula;
 * VIRTUAL and FAKE have no source in this firmware and report zero.
 */
static void currentMeterUpdate(uint32_t timeDeltaUs)
{
    bool haveSample = false;
    int32_t sample = 0;

    if (feature(FEATURE_CURRENT_METER)) {
        switch (s_currentMeterType) {
            case CURRENT_SENSOR_ADC:
            case CURRENT_SENSOR_HALL_ADC:
                sample = getAmperageSample();
                haveSample = true;
                break;
            case CURRENT_SENSOR_ESC:
                {
                    escSensorData_t *esc = escSensorGetData();

                    if (esc != NULL && esc->dataAge <= ESC_DATA_MAX_AGE) {
                        sample = (int32_t)esc->current;
                        haveSample = true;
                    }
                }
                break;
            case CURRENT_SENSOR_VIRTUAL:
            case CURRENT_SENSOR_FAKE:
            case CURRENT_SENSOR_NONE:
            default:
                break;
        }
    }

    if (haveSample) {
        int32_t filtered = pt1FilterApply4(
            &s_amperageFilterState, &s_amperageFilterRc, sample,
            AMPERAGE_LPF_FREQ, timeDeltaUs);

        s_amperage = filtered > INT16_MAX ? INT16_MAX : (int16_t)filtered;
        if (s_amperage < 0) {
            s_amperage = 0;
        }
    } else {
        s_amperage = 0;
    }

    /* The product was already evaluated in int32 before the old int64 cast;
     * keep that bound and use a 32-bit divu by 1000. */
    s_mAhDrawnRaw +=
        ((int32_t)s_amperage * (int32_t)timeDeltaUs) / 1000;
    /* 3600*100 = 16*22500: two fast 4-limb stages instead of __divdi3. */
    s_mAhDrawn = (int32_t)fcDivS64U32(
        fcDivS64U32(s_mAhDrawnRaw, 16), 22500);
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
        s_vbatFilterState = (int64_t)sample << 16;
    } else {
        s_vbat = (uint16_t)pt1FilterApply4(&s_vbatFilterState, &s_vbatFilterRc,
                                           sample, VBATT_LPF_FREQ,
                                           timeDeltaUs);
    }
}

/* iNav sensors/battery.c:314-340. */
static batteryState_e checkBatteryVoltageState(void)
{
    uint16_t stateVoltage = getBatteryVoltage();

    switch (s_batteryState) {
        case BATTERY_OK:
            if (stateVoltage <= (s_batteryWarningVoltage - VBATT_HYSTERESIS)) {
                return BATTERY_WARNING;
            }
            break;
        case BATTERY_WARNING:
            if (stateVoltage <= (s_batteryCriticalVoltage - VBATT_HYSTERESIS)) {
                return BATTERY_CRITICAL;
            } else if (stateVoltage >
                       (s_batteryWarningVoltage + VBATT_HYSTERESIS)) {
                return BATTERY_OK;
            }
            break;
        case BATTERY_CRITICAL:
            if (stateVoltage > (s_batteryCriticalVoltage + VBATT_HYSTERESIS)) {
                return BATTERY_WARNING;
            }
            break;
        default:
            break;
    }

    return s_batteryState;
}

/* iNav sensors/battery.c:343-350. */
static void checkBatteryCapacityState(void)
{
    const batteryProfile_t *profile = currentBatteryProfile();

    if (s_batteryRemainingCapacity == 0) {
        s_batteryState = BATTERY_CRITICAL;
    } else if (s_batteryRemainingCapacity <=
               profile->capacity.warning - profile->capacity.critical) {
        s_batteryState = BATTERY_WARNING;
    }
}

/*
 * iNav sensors/battery.c:363-392.  The cell count, pack thresholds and the
 * full-pack flag are computed once, right after the 40 ms stable sample.
 */
static void detectBatteryPack(void)
{
    const batteryProfile_t *profile = currentBatteryProfile();
    uint16_t cellDetect = s_vbatCellDetectVoltage;
    uint16_t cellMax = s_vbatMaxCellVoltage;
    uint16_t cellMin = s_vbatMinCellVoltage;
    uint16_t cellWarning = s_vbatWarningCellVoltage;
    uint8_t configuredCells = s_batteryCells;

    if (configuredCells > 0) {
        s_batteryCellCount = configuredCells;
    } else {
        s_batteryCellCount = (s_vbat / cellDetect) + 1;
        /* Assume there are no 7S, 9S and 11S batteries so round up to 8S,
         * 10S and 12S respectively. */
        if (s_batteryCellCount == 7 || s_batteryCellCount == 9 ||
            s_batteryCellCount == 11) {
            s_batteryCellCount += 1;
        }
        if (s_batteryCellCount > 12) {
            s_batteryCellCount = 12;
        }
    }

    s_batteryFullVoltage = (uint16_t)s_batteryCellCount * cellMax;
    s_batteryWarningVoltage = (uint16_t)s_batteryCellCount * cellWarning;
    s_batteryCriticalVoltage = (uint16_t)s_batteryCellCount * cellMin;

    s_batteryFullWhenPluggedIn =
        s_vbat >= (s_batteryFullVoltage -
                   (uint16_t)s_batteryCellCount * VBATT_CELL_FULL_MAX_DIFF);
    s_batteryUseCapacityThresholds =
        isAmperageConfigured() && s_batteryFullWhenPluggedIn &&
        (profile->capacity.value > 0) && (profile->capacity.warning > 0) &&
        (profile->capacity.critical > 0);
}

void batteryInit(void)
{
    /* iNav battery.c:198-205 clears the state machine; the filter is a
     * function-static in iNav and starts at zero, which this module state has
     * to do explicitly. */
    /* Static initialisers hold the old pre-param fallbacks; paramBind copies
     * the defaults/loaded values on the first call and leaves a bound field
     * untouched on later calls. */
    batteryBindParams();
    s_batteryState = BATTERY_NOT_PRESENT;
    s_vbat = 0;
    s_vbatFilterState = 0.0f;
    s_vbatFilterRc = 0.0f;
    s_stablePending = false;
    s_stableDetectMs = 0;
    s_batteryCellCount = 0;
    s_batteryFullVoltage = 0;
    s_batteryWarningVoltage = 0;
    s_batteryCriticalVoltage = 0;
    s_amperage = 0;
    s_amperageFilterState = 0;
    s_amperageFilterRc = 0;
    s_mAhDrawnRaw = 0;
    s_mAhDrawn = 0;
    s_mWhDrawn = 0;
}

void batteryUpdate(uint32_t timeDeltaUs)
{
    currentMeterUpdate(timeDeltaUs);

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
        detectBatteryPack();
    } else {
        updateBatteryVoltage(timeDeltaUs, false);

        /* iNav battery.c:373-379: the filter capacitor discharges slowly, so
         * the absent transition uses the same present threshold. */
        if (s_batteryState != BATTERY_NOT_PRESENT &&
            s_vbat <= VBATT_PRESENT_THRESHOLD) {
            s_batteryState = BATTERY_NOT_PRESENT;
            s_batteryCellCount = 0;
            s_batteryWarningVoltage = 0;
            s_batteryCriticalVoltage = 0;
        }
    }

    /* iNav battery.c:405-437.  The beeper calls at battery.c:433-443 are
     * omitted: this firmware has no beeper subsystem. */
    if (s_batteryState != BATTERY_NOT_PRESENT) {
        const batteryProfile_t *profile = currentBatteryProfile();

        if (profile->capacity.value > 0 && s_batteryFullWhenPluggedIn) {
            uint32_t capacityDiffBetweenFullAndEmpty =
                profile->capacity.value - profile->capacity.critical;
            int32_t drawn = (profile->capacity.unit == BAT_CAPACITY_UNIT_MWH)
                                ? s_mWhDrawn
                                : s_mAhDrawn;

            s_batteryRemainingCapacity =
                (drawn > (int32_t)capacityDiffBetweenFullAndEmpty)
                    ? 0
                    : capacityDiffBetweenFullAndEmpty - (uint32_t)drawn;
        }

        if (s_batteryUseCapacityThresholds) {
            checkBatteryCapacityState();
        } else {
            s_batteryState = checkBatteryVoltageState();
        }
    }
}

int16_t getAmperage(void)
{
    return s_amperage;
}

int32_t getMAhDrawn(void)
{
    return s_mAhDrawn;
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

/* iNav sensors/battery.c:487-518. */
uint8_t getBatteryCellCount(void)
{
    return s_batteryCellCount;
}

uint16_t getBatteryAverageCellVoltage(void)
{
    if (s_batteryCellCount > 0) {
        return getBatteryVoltage() / s_batteryCellCount;
    }
    return 0;
}

uint32_t getBatteryRemainingCapacity(void)
{
    return s_batteryRemainingCapacity;
}

/* iNav sensors/battery.c:440-447. */
bool batteryWasFullWhenPluggedIn(void)
{
    return s_batteryFullWhenPluggedIn;
}

bool batteryUsesCapacityThresholds(void)
{
    return s_batteryUseCapacityThresholds;
}

uint8_t batteryCurrentMeterType(void)
{
    return s_currentMeterType;
}

bool isBatteryVoltageConfigured(void)
{
    return feature(FEATURE_VBAT) && s_vbatMeterType != VOLTAGE_SENSOR_NONE;
}

bool isAmperageConfigured(void)
{
    /* iNav sensors/battery.c:521-524. */
    return feature(FEATURE_CURRENT_METER) &&
           s_currentMeterType != CURRENT_SENSOR_NONE;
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
