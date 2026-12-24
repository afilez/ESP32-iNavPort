#include "fc/legacy_config.h"

#include <string.h>

#include "config/param.h"
#include "config/pg.h"
#include "sensors/battery.h"

/*
 * min_command / max_throttle are owned by the C1 table (E5); the legacy fields
 * are read-through mirrors so old MSP_MISC clients and the storage blob keep
 * working without a second source of truth.
 */
#define LEGACY_MIN_COMMAND_DEFAULT  1000
#define LEGACY_MAX_THROTTLE_DEFAULT 1850
#define LEGACY_MOTOR_POLES_DEFAULT  14u

static mspLegacyConfig_t s_config;

static uint16_t s_minCommandParam = LEGACY_MIN_COMMAND_DEFAULT;
static uint16_t s_maxThrottleParam = LEGACY_MAX_THROTTLE_DEFAULT;
static uint8_t s_motorPolesParam = LEGACY_MOTOR_POLES_DEFAULT;
static uint32_t s_throttleBindGeneration;
static bool s_throttleBound;

static void bindThrottleParams(void)
{
    uint32_t generation = paramTableGeneration();

    if (s_throttleBound && generation == s_throttleBindGeneration) {
        return;
    }
    s_throttleBindGeneration = generation;
    s_throttleBound = paramBind("min_command", &s_minCommandParam) &&
                      paramBind("max_throttle", &s_maxThrottleParam) &&
                      paramBind("motor_poles", &s_motorPolesParam);
}

uint16_t legacyMinCommandUs(void)
{
    bindThrottleParams();
    return s_minCommandParam;
}

uint16_t legacyMaxThrottleUs(void)
{
    bindThrottleParams();
    return s_maxThrottleParam;
}

uint8_t legacyMotorPoles(void)
{
    bindThrottleParams();
    if (!s_throttleBound || s_motorPolesParam < 4u) {
        return LEGACY_MOTOR_POLES_DEFAULT;
    }
    return s_motorPolesParam;
}

static uint16_t throttleParamOr(const char *name, uint16_t fallback)
{
    int32_t value = 0;

    if (!paramGet(name, &value) || value < 0 || value > (int32_t)UINT16_MAX) {
        return fallback;
    }
    return (uint16_t)value;
}

void mspLegacyConfigInit(void)
{
    memset(&s_config, 0, sizeof(s_config));
    bindThrottleParams();

    s_config.midrc = 1500;
    s_config.minthrottle = 1000;
    s_config.maxthrottle = s_maxThrottleParam;
    s_config.mincommand = s_minCommandParam;
    s_config.failsafeThrottle = 1000;
    s_config.gpsType = 0;
    s_config.gpsBaudrate = 0;
    s_config.gpsSbas = 0;
    s_config.multiwiiCurrentOutput = 0;
    s_config.rssiChannel = 0;
    s_config.placeholder2 = 0;
    s_config.magDeclination = 0;
    s_config.vbatScale = 110;
    s_config.vbatMinCellVoltage = 33;
    s_config.vbatMaxCellVoltage = 42;
    s_config.vbatWarningCellVoltage = 35;

    s_config.deadbandLow = 1406;
    s_config.deadbandHigh = 1514;
    s_config.neutral = 1460;

    s_config.rcDeadband = 0;
    s_config.yawDeadband = 0;
    s_config.altHoldDeadband = 0;
    s_config.midThrottleDeadband = 50;

    s_config.pidSumLimit = 0;
    s_config.axisAccelerationLimitRollPitch = 0;
    s_config.axisAccelerationLimitYaw = 0;

    s_config.magHoldRateLimit = 90;
    s_config.magHoldErrorLpfFrequency = 2;
    s_config.gyroscopeLpf = 0;
    s_config.accSoftLpfHz = 15;

    s_config.gyroSoftLpfHz = 0;
    s_config.dtermLpfHz = 0;
    s_config.yawLpfHz = 0;
    s_config.gyroNotchCutoff1 = 1;
    s_config.dtermNotchCutoff = 1;
    s_config.gyroNotchCutoff2 = 1;
    s_config.accNotchHz = 0;
    s_config.accNotchCutoff = 1;
    s_config.gyroStage2LowpassHz = 0;

    s_config.rcRate8 = 100;
    s_config.rcExpo8 = 0;
    s_config.rates[0] = 0;
    s_config.rates[1] = 0;
    s_config.rates[2] = 0;
    s_config.throttleDynPid = 0;
    s_config.throttleRcMid8 = 50;
    s_config.throttleRcExpo8 = 0;
    s_config.throttlePaBreakpoint = 1500;
    s_config.rcYawExpo8 = 0;

    s_config.accTrimPitch = 0;
    s_config.accTrimRoll = 0;
    s_config.advancedConfig[0] = 1;
    s_config.advancedConfig[1] = 1;
    s_config.advancedConfig[2] = 1;
    s_config.advancedConfig[3] = 0;
    s_config.advancedConfig[4] = 0;
    s_config.advancedConfig[5] = 0;
    s_config.advancedConfig[6] = 50;  /* servo PWM rate, Hz */
    s_config.advancedConfig[7] = 0;
    s_config.advancedConfig[8] = 0;

}

mspLegacyConfig_t *mspLegacyConfig(void)
{
    return &s_config;
}

const mspLegacyConfig_t *mspLegacyConfigConst(void)
{
    return &s_config;
}

static void putU8(uint8_t *p, uint8_t v) { *p = v; }
static uint8_t getU8(const uint8_t *p) { return *p; }
static void putI8(uint8_t *p, int8_t v) { *p = (uint8_t)v; }
static int8_t getI8(const uint8_t *p) { return (int8_t)*p; }
static void putU16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}
static uint16_t getU16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}
static void putI32(uint8_t *p, int32_t v) { putU16(p, (uint16_t)v); putU16(p + 2, (uint16_t)((uint32_t)v >> 16)); }
static int32_t getI32(const uint8_t *p) { return (int32_t)((uint32_t)getU16(p) | ((uint32_t)getU16(p + 2) << 16)); }

size_t mspLegacyConfigStorageBlob(uint8_t *out, size_t capacity)
{
    size_t o = 0;

    if (out == NULL || capacity < MSP_LEGACY_CONFIG_BLOB_SIZE) {
        return 0;
    }
    putU16(&out[o], s_config.midrc); o += 2;
    putU16(&out[o], s_config.minthrottle); o += 2;
    putU16(&out[o], throttleParamOr("max_throttle",
                                    LEGACY_MAX_THROTTLE_DEFAULT)); o += 2;
    putU16(&out[o], throttleParamOr("min_command",
                                    LEGACY_MIN_COMMAND_DEFAULT)); o += 2;
    putU16(&out[o], s_config.failsafeThrottle); o += 2;
    putU8(&out[o++], s_config.gpsType);
    putU8(&out[o++], s_config.gpsBaudrate);
    putI8(&out[o++], s_config.gpsSbas);
    putU8(&out[o++], s_config.multiwiiCurrentOutput);
    putU8(&out[o++], s_config.rssiChannel);
    putU8(&out[o++], s_config.placeholder2);
    putU16(&out[o], (uint16_t)s_config.magDeclination); o += 2;
    putU8(&out[o++], s_config.vbatScale);
    putU8(&out[o++], s_config.vbatMinCellVoltage);
    putU8(&out[o++], s_config.vbatMaxCellVoltage);
    putU8(&out[o++], s_config.vbatWarningCellVoltage);
    putU16(&out[o], s_config.deadbandLow); o += 2;
    putU16(&out[o], s_config.deadbandHigh); o += 2;
    putU16(&out[o], s_config.neutral); o += 2;
    putU8(&out[o++], s_config.rcDeadband);
    putU8(&out[o++], s_config.yawDeadband);
    putU8(&out[o++], s_config.altHoldDeadband);
    putU16(&out[o], s_config.midThrottleDeadband); o += 2;
    putU16(&out[o], s_config.rollPitchItermIgnoreRate); o += 2;
    putU16(&out[o], s_config.yawItermIgnoreRate); o += 2;
    putU16(&out[o], s_config.yawPLimit); o += 2;
    putU8(&out[o++], s_config.deltaMethod);
    putU8(&out[o++], s_config.vbatPidCompensation);
    putU8(&out[o++], s_config.setpointRelaxRatio);
    putU8(&out[o++], s_config.dtermSetpointWeight);
    putU16(&out[o], s_config.pidSumLimit); o += 2;
    putU8(&out[o++], s_config.itermThrottleGain);
    putU16(&out[o], s_config.axisAccelerationLimitRollPitch); o += 2;
    putU16(&out[o], s_config.axisAccelerationLimitYaw); o += 2;
    putU8(&out[o++], s_config.asynchronousMode);
    putU16(&out[o], s_config.accelerometerTaskFrequency); o += 2;
    putU16(&out[o], s_config.attitudeTaskFrequency); o += 2;
    putU8(&out[o++], s_config.magHoldRateLimit);
    putU8(&out[o++], s_config.magHoldErrorLpfFrequency);
    putU16(&out[o], s_config.yawJumpPreventionLimit); o += 2;
    putU8(&out[o++], s_config.gyroscopeLpf);
    putU8(&out[o++], s_config.accSoftLpfHz);
    putU8(&out[o++], s_config.gyroSoftLpfHz);
    putU16(&out[o], s_config.dtermLpfHz); o += 2;
    putU16(&out[o], s_config.yawLpfHz); o += 2;
    putU16(&out[o], s_config.gyroNotchHz1); o += 2;
    putU16(&out[o], s_config.gyroNotchCutoff1); o += 2;
    putU16(&out[o], s_config.dtermNotchHz); o += 2;
    putU16(&out[o], s_config.dtermNotchCutoff); o += 2;
    putU16(&out[o], s_config.gyroNotchHz2); o += 2;
    putU16(&out[o], s_config.gyroNotchCutoff2); o += 2;
    putU16(&out[o], s_config.accNotchHz); o += 2;
    putU16(&out[o], s_config.accNotchCutoff); o += 2;
    putU16(&out[o], s_config.gyroStage2LowpassHz); o += 2;
    putU8(&out[o++], s_config.rcRate8);
    putU8(&out[o++], s_config.rcExpo8);
    putU8(&out[o++], s_config.rates[0]);
    putU8(&out[o++], s_config.rates[1]);
    putU8(&out[o++], s_config.rates[2]);
    putU8(&out[o++], s_config.throttleDynPid);
    putU8(&out[o++], s_config.throttleRcMid8);
    putU8(&out[o++], s_config.throttleRcExpo8);
    putU16(&out[o], s_config.throttlePaBreakpoint); o += 2;
    putU8(&out[o++], s_config.rcYawExpo8);
    for (uint8_t i = 0; i < MSP_LEGACY_ADJUSTMENT_RANGE_COUNT; i++) {
        putU8(&out[o++], s_config.adjustments[i].adjustmentIndex);
        putU8(&out[o++], s_config.adjustments[i].auxChannelIndex);
        putU8(&out[o++], s_config.adjustments[i].startStep);
        putU8(&out[o++], s_config.adjustments[i].endStep);
        putU8(&out[o++], s_config.adjustments[i].adjustmentFunction);
        putU8(&out[o++], s_config.adjustments[i].auxSwitchChannelIndex);
    }
    for (uint8_t i = 0; i < MSP_LEGACY_GVAR_COUNT; i++) {
        putI32(&out[o], s_config.globalVariables[i]); o += 4;
    }
    for (uint8_t i = 0; i < MSP_LEGACY_PROGRAMMING_PID_COUNT; i++) {
        const mspLegacyProgrammingPid_t *pid = &s_config.programmingPids[i];
        putI8(&out[o++], pid->enabled);
        putI8(&out[o++], pid->setpointType);
        putI32(&out[o], pid->setpointValue); o += 4;
        putI8(&out[o++], pid->measurementType);
        putI32(&out[o], pid->measurementValue); o += 4;
        putU16(&out[o], (uint16_t)pid->gainP); o += 2;
        putU16(&out[o], (uint16_t)pid->gainI); o += 2;
        putU16(&out[o], (uint16_t)pid->gainD); o += 2;
        putU16(&out[o], (uint16_t)pid->gainFF); o += 2;
    }
    putU16(&out[o], (uint16_t)s_config.accTrimPitch); o += 2;
    putU16(&out[o], (uint16_t)s_config.accTrimRoll); o += 2;
    for (uint8_t i = 0; i < 9; i++) {
        putU8(&out[o++], s_config.advancedConfig[i]);
    }
    return o;
}

bool mspLegacyConfigStorageLoad(const uint8_t *in, size_t length)
{
    size_t o = 0;

    if (in == NULL || length != MSP_LEGACY_CONFIG_BLOB_SIZE) {
        mspLegacyConfigInit();
        return false;
    }
    s_config.midrc = getU16(&in[o]); o += 2;
    s_config.minthrottle = getU16(&in[o]); o += 2;
    {
        uint16_t maxThrottle = getU16(&in[o]);

        o += 2;
        (void)paramSetFromStorage("max_throttle", (int32_t)maxThrottle);
        s_config.maxthrottle = throttleParamOr("max_throttle", maxThrottle);
    }
    {
        uint16_t minCommand = getU16(&in[o]);

        o += 2;
        (void)paramSetFromStorage("min_command", (int32_t)minCommand);
        s_config.mincommand = throttleParamOr("min_command", minCommand);
    }
    s_config.failsafeThrottle = getU16(&in[o]); o += 2;
    s_config.gpsType = getU8(&in[o++]);
    s_config.gpsBaudrate = getU8(&in[o++]);
    s_config.gpsSbas = getI8(&in[o++]);
    s_config.multiwiiCurrentOutput = getU8(&in[o++]);
    s_config.rssiChannel = getU8(&in[o++]);
    s_config.placeholder2 = getU8(&in[o++]);
    s_config.magDeclination = (int16_t)getU16(&in[o]); o += 2;
    s_config.vbatScale = getU8(&in[o++]);
    s_config.vbatMinCellVoltage = getU8(&in[o++]);
    s_config.vbatMaxCellVoltage = getU8(&in[o++]);
    s_config.vbatWarningCellVoltage = getU8(&in[o++]);
    s_config.deadbandLow = getU16(&in[o]); o += 2;
    s_config.deadbandHigh = getU16(&in[o]); o += 2;
    s_config.neutral = getU16(&in[o]); o += 2;
    s_config.rcDeadband = getU8(&in[o++]);
    s_config.yawDeadband = getU8(&in[o++]);
    s_config.altHoldDeadband = getU8(&in[o++]);
    s_config.midThrottleDeadband = getU16(&in[o]); o += 2;
    s_config.rollPitchItermIgnoreRate = getU16(&in[o]); o += 2;
    s_config.yawItermIgnoreRate = getU16(&in[o]); o += 2;
    s_config.yawPLimit = getU16(&in[o]); o += 2;
    s_config.deltaMethod = getU8(&in[o++]);
    s_config.vbatPidCompensation = getU8(&in[o++]);
    s_config.setpointRelaxRatio = getU8(&in[o++]);
    s_config.dtermSetpointWeight = getU8(&in[o++]);
    s_config.pidSumLimit = getU16(&in[o]); o += 2;
    s_config.itermThrottleGain = getU8(&in[o++]);
    s_config.axisAccelerationLimitRollPitch = getU16(&in[o]); o += 2;
    s_config.axisAccelerationLimitYaw = getU16(&in[o]); o += 2;
    s_config.asynchronousMode = getU8(&in[o++]);
    s_config.accelerometerTaskFrequency = getU16(&in[o]); o += 2;
    s_config.attitudeTaskFrequency = getU16(&in[o]); o += 2;
    s_config.magHoldRateLimit = getU8(&in[o++]);
    s_config.magHoldErrorLpfFrequency = getU8(&in[o++]);
    s_config.yawJumpPreventionLimit = getU16(&in[o]); o += 2;
    s_config.gyroscopeLpf = getU8(&in[o++]);
    s_config.accSoftLpfHz = getU8(&in[o++]);
    s_config.gyroSoftLpfHz = getU8(&in[o++]);
    s_config.dtermLpfHz = getU16(&in[o]); o += 2;
    s_config.yawLpfHz = getU16(&in[o]); o += 2;
    s_config.gyroNotchHz1 = getU16(&in[o]); o += 2;
    s_config.gyroNotchCutoff1 = getU16(&in[o]); o += 2;
    s_config.dtermNotchHz = getU16(&in[o]); o += 2;
    s_config.dtermNotchCutoff = getU16(&in[o]); o += 2;
    s_config.gyroNotchHz2 = getU16(&in[o]); o += 2;
    s_config.gyroNotchCutoff2 = getU16(&in[o]); o += 2;
    s_config.accNotchHz = getU16(&in[o]); o += 2;
    s_config.accNotchCutoff = getU16(&in[o]); o += 2;
    s_config.gyroStage2LowpassHz = getU16(&in[o]); o += 2;
    s_config.rcRate8 = getU8(&in[o++]);
    s_config.rcExpo8 = getU8(&in[o++]);
    s_config.rates[0] = getU8(&in[o++]);
    s_config.rates[1] = getU8(&in[o++]);
    s_config.rates[2] = getU8(&in[o++]);
    s_config.throttleDynPid = getU8(&in[o++]);
    s_config.throttleRcMid8 = getU8(&in[o++]);
    s_config.throttleRcExpo8 = getU8(&in[o++]);
    s_config.throttlePaBreakpoint = getU16(&in[o]); o += 2;
    s_config.rcYawExpo8 = getU8(&in[o++]);
    for (uint8_t i = 0; i < MSP_LEGACY_ADJUSTMENT_RANGE_COUNT; i++) {
        s_config.adjustments[i].adjustmentIndex = getU8(&in[o++]);
        s_config.adjustments[i].auxChannelIndex = getU8(&in[o++]);
        s_config.adjustments[i].startStep = getU8(&in[o++]);
        s_config.adjustments[i].endStep = getU8(&in[o++]);
        s_config.adjustments[i].adjustmentFunction = getU8(&in[o++]);
        s_config.adjustments[i].auxSwitchChannelIndex = getU8(&in[o++]);
    }
    for (uint8_t i = 0; i < MSP_LEGACY_GVAR_COUNT; i++) {
        s_config.globalVariables[i] = getI32(&in[o]); o += 4;
    }
    for (uint8_t i = 0; i < MSP_LEGACY_PROGRAMMING_PID_COUNT; i++) {
        mspLegacyProgrammingPid_t *pid = &s_config.programmingPids[i];
        pid->enabled = getI8(&in[o++]);
        pid->setpointType = getI8(&in[o++]);
        pid->setpointValue = getI32(&in[o]); o += 4;
        pid->measurementType = getI8(&in[o++]);
        pid->measurementValue = getI32(&in[o]); o += 4;
        pid->gainP = (int16_t)getU16(&in[o]); o += 2;
        pid->gainI = (int16_t)getU16(&in[o]); o += 2;
        pid->gainD = (int16_t)getU16(&in[o]); o += 2;
        pid->gainFF = (int16_t)getU16(&in[o]); o += 2;
    }
    s_config.accTrimPitch = (int16_t)getU16(&in[o]); o += 2;
    s_config.accTrimRoll = (int16_t)getU16(&in[o]); o += 2;
    for (uint8_t i = 0; i < 9; i++) {
        s_config.advancedConfig[i] = getU8(&in[o++]);
    }
    return o == MSP_LEGACY_CONFIG_BLOB_SIZE;
}

/* IEEE-754 binary32 raw bits -> signed Q16.16, nearest rounding, integer-only
 * so the legacy object stays free of soft-float pulls. */
int32_t floatBitsToQ16(uint32_t bits)
{
    uint32_t exponentBits = (bits >> 23) & 0xFFU;
    uint32_t mantissa;
    int32_t exponent;
    int32_t shift;
    int64_t q;

    if (exponentBits == 0U) {
        return 0;
    }
    if (exponentBits == 0xFFU) {
        return (bits >> 31) != 0U ? INT32_MIN : INT32_MAX;
    }
    mantissa = (bits & 0x7FFFFFU) | 0x800000U;
    exponent = (int32_t)exponentBits - 127;
    /* value = mantissa * 2^(exponent-23), Q16 = *2^16. */
    shift = 7 - exponent;
    if (shift <= 0) {
        if (-shift >= 39) {
            return (bits >> 31) != 0U ? INT32_MIN : INT32_MAX;
        }
        q = (int64_t)mantissa << -shift;
    } else if (shift >= 32) {
        q = 0;
    } else {
        q = ((int64_t)mantissa + ((int64_t)1 << (shift - 1))) >> shift;
    }
    if ((bits >> 31) != 0U) {
        q = -q;
    }
    if (q > INT32_MAX) {
        return INT32_MAX;
    }
    if (q < INT32_MIN) {
        return INT32_MIN;
    }
    return (int32_t)q;
}

uint16_t getThrottleIdleValue(void)
{
    uint8_t index = systemConfig.current_battery_profile_index;
    int32_t minCommand;
    int32_t maxThrottle;
    int32_t idleQ16;
    int64_t idle;
    uint32_t bits;

    bindThrottleParams();
    if (index >= MAX_BATTERY_PROFILE_COUNT) {
        index = 0;
    }
    minCommand = (int32_t)s_minCommandParam;
    maxThrottle = (int32_t)s_maxThrottleParam;
    if (maxThrottle <= minCommand) {
        minCommand = (int32_t)LEGACY_MIN_COMMAND_FALLBACK_US;
        maxThrottle = (int32_t)LEGACY_MAX_THROTTLE_FALLBACK_US;
    }
    memcpy(&bits, &batteryProfiles[index].motor.throttleIdle, sizeof(bits));
    idleQ16 = floatBitsToQ16(bits);
    if (idleQ16 < 0) {
        idleQ16 = 0;
    } else if (idleQ16 > 30 * 65536) {
        idleQ16 = 30 * 65536;
    }
    idle = (int64_t)minCommand +
           ((int64_t)(maxThrottle - minCommand) * (int64_t)idleQ16) /
               (100LL * 65536LL);
    if (idle < 0) {
        return 0;
    }
    if (idle > (int64_t)UINT16_MAX) {
        return UINT16_MAX;
    }
    return (uint16_t)idle;
}
