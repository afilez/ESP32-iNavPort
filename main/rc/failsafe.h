/*
 * iNav 8.0 failsafe service.
 *
 * Port of src/main/flight/failsafe.h and the service behaviour of
 * src/main/flight/failsafe.c (iNav 8.0.0).  The module owns the RX-link
 * judgement, the eight-phase failsafe machine, procedure selection and
 * execution, the FAILSAFE_MODE lifecycle, the ARMING_DISABLED_FAILSAFE_SYSTEM
 * latch and the control-input override.  It never reads a UART and never
 * writes PWM.
 *
 * The two time periods are the only delay applications:
 *   failure  = PERIOD_RXDATA_FAILURE  + failsafe_delay          * 100 ms
 *   recovery = PERIOD_RXDATA_RECOVERY + failsafe_recovery_delay * 100 ms
 * The RX core calls failsafeOnValidDataReceived/Failed() exactly once per
 * aggregation; no other module evaluates RC age.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "rc_channels.h"

/*
 * iNav target/common.h:75 compiles the GPS fix estimation branch by default.
 * Only the estimator producer is a separate checkpoint; the failsafe consumer
 * branch is part of this service.
 */
#ifndef USE_GPS_FIX_ESTIMATION
#define USE_GPS_FIX_ESTIMATION 1
#endif

/* iNav flight/failsafe.h:22-28. */
#define FAILSAFE_POWER_ON_DELAY_US (1000 * 1000 * 5)
#define MILLIS_PER_TENTH_SECOND 100
#define MILLIS_PER_SECOND 1000
#define PERIOD_OF_1_SECONDS 1000
#define PERIOD_OF_3_SECONDS 3000
#define PERIOD_OF_30_SECONDS 30000
#define PERIOD_RXDATA_FAILURE 200
#define PERIOD_RXDATA_RECOVERY 200

/* iNav flight/failsafe.h:32-50, same field order and units. */
typedef struct {
    uint16_t failsafe_throttle_low_delay;       /* tenths of a second */
    uint8_t failsafe_delay;                     /* tenths of a second */
    uint8_t failsafe_recovery_delay;            /* tenths of a second */
    uint8_t failsafe_off_delay;                 /* tenths of a second */
    uint8_t failsafe_procedure;                 /* failsafeProcedure_e */
    int16_t failsafe_fw_roll_angle;             /* deci-degrees */
    int16_t failsafe_fw_pitch_angle;            /* deci-degrees */
    int16_t failsafe_fw_yaw_rate;               /* degrees per second */
    uint16_t failsafe_stick_motion_threshold;   /* RC stick motion delta */
    uint16_t failsafe_min_distance;             /* centimetres; 0 = off */
    uint8_t failsafe_min_distance_procedure;    /* failsafeProcedure_e */
    int16_t failsafe_mission_delay;             /* seconds; -1 = never */
#ifdef USE_GPS_FIX_ESTIMATION
    int16_t failsafe_gps_fix_estimation_delay;  /* seconds; -1 = never */
#endif
} failsafeConfig_t;

/* iNav flight/failsafe.h:53-114, exact names and order. */
typedef enum {
    FAILSAFE_IDLE = 0,
    FAILSAFE_RX_LOSS_DETECTED,
    FAILSAFE_RX_LOSS_IDLE,
    FAILSAFE_RETURN_TO_HOME,
    FAILSAFE_LANDING,
    FAILSAFE_LANDED,
    FAILSAFE_RX_LOSS_MONITORING,
    FAILSAFE_RX_LOSS_RECOVERED
} failsafePhase_e;

/* iNav flight/failsafe.h:116-119. */
typedef enum {
    FAILSAFE_RXLINK_DOWN = 0,
    FAILSAFE_RXLINK_UP
} failsafeRxLinkState_e;

/* iNav flight/failsafe.h:121-126. */
typedef enum {
    FAILSAFE_PROCEDURE_AUTO_LANDING = 0,
    FAILSAFE_PROCEDURE_DROP_IT,
    FAILSAFE_PROCEDURE_RTH,
    FAILSAFE_PROCEDURE_NONE
} failsafeProcedure_e;

/* iNav flight/failsafe.h:141-168; timeMs_t is uint32_t here. */
typedef struct {
    int16_t events;
    bool monitoring;
    bool suspended;
    bool active;
    bool controlling;
    uint32_t rxDataFailurePeriod;
    uint32_t rxDataRecoveryPeriod;
    uint32_t validRxDataReceivedAt;
    uint32_t validRxDataFailedAt;
    uint32_t throttleLowPeriod;
    uint32_t landingShouldBeFinishedAt;
    uint32_t receivingRxDataPeriod;
    uint32_t receivingRxDataPeriodPreset;
    uint32_t wpModeDelayedFailsafeStart;
#ifdef USE_GPS_FIX_ESTIMATION
    uint32_t wpModeGPSFixEstimationDelayedFailsafeStart;
#endif
    failsafeProcedure_e activeProcedure;
    failsafePhase_e phase;
    failsafeRxLinkState_e rxLinkState;
    int16_t lastGoodRcCommand[4];
} failsafeState_t;

/*
 * iNav rcCommand units: RPY -500..+500, throttle 1000..2000 us.  One command
 * is computed per control tick by controlComputeRcCommand(); the service stores
 * it while inactive and overwrites it according to the procedure while
 * controlling.
 */
typedef struct {
    int16_t roll;
    int16_t pitch;
    int16_t yaw;
    uint16_t throttleUs;
} failsafeRcCommand_t;

/* Live configuration; failsafeReset() reloads it from the parameter store. */
extern failsafeConfig_t s_failsafeConfig;

void failsafeInit(void);
void failsafeReset(void);

void failsafeStartMonitoring(void);
void failsafeUpdateState(void);

failsafePhase_e failsafePhase(void);
bool failsafeIsMonitoring(void);
bool failsafeIsActive(void);
bool failsafeIsReceivingRxData(void);
bool failsafeArmingDisabledBySystem(void);
bool failsafeArmingDisabledByRxLink(void);
void failsafeOnRxSuspend(void);
void failsafeOnRxResume(void);
bool failsafeMayRequireNavigationMode(void);
void failsafeApplyControlInput(failsafeRcCommand_t *out);
bool failsafeRequiresAngleMode(void);
bool failsafeShouldApplyControlInput(void);
bool failsafeBypassNavigation(void);
void failsafeUpdateRcCommandValues(const failsafeRcCommand_t *cmd);

void failsafeOnValidDataReceived(void);
void failsafeOnValidDataFailed(void);

#ifdef USE_GPS_FIX_ESTIMATION
/* iNav flight/failsafe.c:376-399.  True when it activated forced RTH. */
bool checkGPSFixFailsafe(void);
#endif
