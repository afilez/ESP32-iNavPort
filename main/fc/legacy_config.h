/*
 * Legacy MSP configuration blocks that iNav exposes through the v1 command
 * set but this firmware had not stored yet: MSP_MISC, MSP_3D, MSP_RC_DEADBAND,
 * MSP_INAV_PID, MSP_PID_ADVANCED, MSP_FILTER_CONFIG, MSP_RC_TUNING,
 * MSP_ADJUSTMENT_RANGES, MSP2_INAV_GVAR_STATUS and the programming-PID
 * records.
 *
 * The field order and defaults follow the iNav 7.1.0-RC1 structures named in
 * main/protocol/msp/msp_fc.c.  Keeping them in one block gives every legacy
 * command the same persisted backing store instead of per-handler constants.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define MSP_LEGACY_ADJUSTMENT_RANGE_COUNT 20u
#define MSP_LEGACY_GVAR_COUNT              8u
#define MSP_LEGACY_PROGRAMMING_PID_COUNT   4u
#define MSP_LEGACY_PROGRAMMING_PID_SIZE   19u

typedef struct {
    uint8_t adjustmentIndex;
    uint8_t auxChannelIndex;
    uint8_t startStep;
    uint8_t endStep;
    uint8_t adjustmentFunction;
    uint8_t auxSwitchChannelIndex;
} mspLegacyAdjustmentRange_t;

typedef struct {
    int8_t enabled;
    int8_t setpointType;
    int32_t setpointValue;
    int8_t measurementType;
    int32_t measurementValue;
    int16_t gainP;
    int16_t gainI;
    int16_t gainD;
    int16_t gainFF;
} mspLegacyProgrammingPid_t;

typedef struct {
    /* MSP_MISC */
    uint16_t midrc;
    uint16_t minthrottle;
    uint16_t maxthrottle;
    uint16_t mincommand;
    uint16_t failsafeThrottle;
    uint8_t gpsType;
    uint8_t gpsBaudrate;
    int8_t gpsSbas;
    uint8_t multiwiiCurrentOutput;
    uint8_t rssiChannel;
    uint8_t placeholder2;
    int16_t magDeclination;
    uint8_t vbatScale;
    uint8_t vbatMinCellVoltage;
    uint8_t vbatMaxCellVoltage;
    uint8_t vbatWarningCellVoltage;

    /* MSP_3D */
    uint16_t deadbandLow;
    uint16_t deadbandHigh;
    uint16_t neutral;

    /* MSP_RC_DEADBAND */
    uint8_t rcDeadband;
    uint8_t yawDeadband;
    uint8_t altHoldDeadband;
    uint16_t midThrottleDeadband;

    /* MSP_PID_ADVANCED */
    uint16_t rollPitchItermIgnoreRate;
    uint16_t yawItermIgnoreRate;
    uint16_t yawPLimit;
    uint8_t deltaMethod;
    uint8_t vbatPidCompensation;
    uint8_t setpointRelaxRatio;
    uint8_t dtermSetpointWeight;
    uint16_t pidSumLimit;
    uint8_t itermThrottleGain;
    uint16_t axisAccelerationLimitRollPitch;
    uint16_t axisAccelerationLimitYaw;

    /* MSP_INAV_PID */
    uint8_t asynchronousMode;
    uint16_t accelerometerTaskFrequency;
    uint16_t attitudeTaskFrequency;
    uint8_t magHoldRateLimit;
    uint8_t magHoldErrorLpfFrequency;
    uint16_t yawJumpPreventionLimit;
    uint8_t gyroscopeLpf;
    uint8_t accSoftLpfHz;

    /* MSP_FILTER_CONFIG */
    uint8_t gyroSoftLpfHz;
    uint16_t dtermLpfHz;
    uint16_t yawLpfHz;
    uint16_t gyroNotchHz1;
    uint16_t gyroNotchCutoff1;
    uint16_t dtermNotchHz;
    uint16_t dtermNotchCutoff;
    uint16_t gyroNotchHz2;
    uint16_t gyroNotchCutoff2;
    uint16_t accNotchHz;
    uint16_t accNotchCutoff;
    uint16_t gyroStage2LowpassHz;

    /* MSP_RC_TUNING */
    uint8_t rcRate8;
    uint8_t rcExpo8;
    uint8_t rates[3];
    uint8_t throttleDynPid;
    uint8_t throttleRcMid8;
    uint8_t throttleRcExpo8;
    uint16_t throttlePaBreakpoint;
    uint8_t rcYawExpo8;

    mspLegacyAdjustmentRange_t adjustments[MSP_LEGACY_ADJUSTMENT_RANGE_COUNT];
    int32_t globalVariables[MSP_LEGACY_GVAR_COUNT];
    mspLegacyProgrammingPid_t programmingPids[MSP_LEGACY_PROGRAMMING_PID_COUNT];

    /* MSP_ACC_TRIM and MSP_SET_ADVANCED_CONFIG. */
    int16_t accTrimPitch;
    int16_t accTrimRoll;
    uint8_t advancedConfig[9];
} mspLegacyConfig_t;

#define MSP_LEGACY_CONFIG_BLOB_SIZE 336u

/* Shared invalid min_command/max_throttle fallback used by idle and mixer. */
#define LEGACY_MIN_COMMAND_FALLBACK_US  1000u
#define LEGACY_MAX_THROTTLE_FALLBACK_US 1850u

void mspLegacyConfigInit(void);
mspLegacyConfig_t *mspLegacyConfig(void);
const mspLegacyConfig_t *mspLegacyConfigConst(void);

uint16_t legacyMinCommandUs(void);
uint16_t legacyMaxThrottleUs(void);
/* iNav 8.0 PG_MOTOR_CONFIG motorPoleCount bound to the C1 motor_poles row. */
uint8_t legacyMotorPoles(void);

size_t mspLegacyConfigStorageBlob(uint8_t *out, size_t capacity);
bool mspLegacyConfigStorageLoad(const uint8_t *in, size_t length);

/*
 * IEEE-754 binary32 raw bits -> signed Q16.16, rounded to nearest; integer-only
 * so callers stay free of soft-float pulls.  Non-finite inputs saturate.
 */
int32_t floatBitsToQ16(uint32_t bits);

/*
 * iNav flight/mixer.c:110-117 getThrottleIdleValue(): min_command plus the
 * active battery profile's throttleIdle percentage (0..30) of the
 * min_command..max_throttle span, computed in Q16 and truncated to
 * microseconds.  Invalid ranges use the shared 1000..1850 fallback.
 */
uint16_t getThrottleIdleValue(void);
