/*
 * T3 - software-in-the-loop harness.
 *
 * Contract: docs/fc/components/t3-sil-harness.md sections 3, 4 and 5.
 *
 * The harness runs the production FC loop (fc_main.c) on the host with a fixed
 * 2 ms fake clock. IMU and barometer samples are injected through the mock I2C
 * bus, RC frames are supplied by a replay source, and GNSS rows are rendered
 * as NMEA sentences for the production parser.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "nav/waypoint.h"

typedef enum {
    SIL_MODE_REPLAY = 0,
    SIL_MODE_CLOSED_LOOP = 1
} silScenarioMode_t;

typedef struct {
    const char *name;
    uint32_t durationMs;
    const char *imuFile;
    const char *gnssFile;
    const char *rcFile;
    uint8_t waypointCount;
    const waypoint_t *waypoints;
    /* V5-3 override; 0 keeps the default 10 m cross-track limit. */
    int32_t crossTrackLimitCm;
    /* V5-4: every loaded waypoint must be reached (four-waypoint mission). */
    bool requireArrival;
    /* V4-1: require recorded step, overshoot, settling and windup metrics. */
    bool requireStepMetrics;
    /* V4-4a: no IMU, ARM gating and aux-table mode derivation assertions. */
    bool requireManualNoImu;
    /* Bind ANGLE to a free aux condition so the loop runs in STAB. */
    bool stabMode;
    /* Positional initialisers omit this and default to replay. */
    silScenarioMode_t mode;
    /* Closed-loop ANGLE follow check: the plant is fed the stick angle and the
     * attitude must track it in the final window. */
    bool requireAngleTracking;
    /* The open-loop step replay pins the legacy PID outer loop, which is the
     * behaviour its overshoot/settling limits were recorded against.  The
     * fixed-wing PIFF outer loop is covered by angle_step's closed loop. */
    bool legacyPid;
    /* Ignore the attitude filter's start-up ramp (the closed-loop plant is on
     * the ground under the navigation throttle for the first samples). */
    uint32_t attitudeSettleMs;
    /* P10: assert a fixed-wing autoland touchdown inside the approach
     * corridor.  The scenario starts on a NAV_WP mission whose active
     * waypoint action is LAND and sets the approach fixture in
     * silHostConfigure(). */
    bool requireAutolandTouchdown;
    /* P10: request an emergency landing and require the iNav FINISHED
     * state.  The trigger is the same activateForcedEmergLanding() event
     * failsafe landing uses. */
    bool requireEmergencyLanding;
    /* G5: activate the internal send-to FSM through navSendToActivate() and
     * require INITIALIZE/IN_PROGRESS/FINISHED without a public nav mode. */
    bool requireSendToPhase;
} silScenario_t;

typedef enum {
    SIL_FAIL_NONE = 0,
    SIL_FAIL_INVALID_SCENARIO,
    SIL_FAIL_MISSING_FILE,
    SIL_FAIL_ATTITUDE_SERVICE,
    SIL_FAIL_OUTPUT_INVALID,
    SIL_FAIL_PEAK_ATTITUDE,
    SIL_FAIL_RMS_ATTITUDE,
    SIL_FAIL_CROSS_TRACK,
    SIL_FAIL_RTH_DISTANCE,
    SIL_FAIL_ALTITUDE,
    SIL_FAIL_GNSS_LOSS,
    SIL_FAIL_RC_DIRECTION,
    SIL_FAIL_FAILSAFE_OUTPUT,
    SIL_FAIL_LEVEL_HOLD,
    SIL_FAIL_STEP_RESPONSE,
    SIL_FAIL_WINDUP,
    SIL_FAIL_WAYPOINT_ARRIVAL,
    SIL_FAIL_IMU_PRESENT,
    SIL_FAIL_MANUAL_STICK,
    SIL_FAIL_MODE_TABLE,
    SIL_FAIL_ANGLE_TRACKING,
    SIL_FAIL_AUTOLAND_TOUCHDOWN,
    SIL_FAIL_EMERGENCY_LANDING,
    SIL_FAIL_SEND_TO_PHASE
} silFailure_t;

typedef struct {
    bool passed;
    silFailure_t failure;
    const char *failureReason;
    const char *failureFile;

    int32_t peakAttitudeErrorCdeg;
    int32_t rmsAttitudeErrorCdeg;
    int32_t crossTrackMaxCm;
    int32_t rthDistanceCm;
    int32_t altitudeErrorMm;
    uint32_t gnssLossTransitionMs;

    uint32_t steps;
    uint32_t samples;
    uint32_t csvRows;
    uint32_t missingImu;
    uint32_t missingRc;
    uint32_t missingGnss;

    int32_t finalMode;
    int32_t finalNavState;
    int32_t finalFailsafeState;
    int32_t finalThrottleUs;

    /* Per-axis step metrics in PWM microseconds; axes are roll, pitch, yaw. */
    uint32_t stepCount[3];
    int32_t stepOvershootUs[3];
    int32_t stepSettleMs[3];
    int32_t stepPeakUs[3];
    int32_t stepSteadyUs[3];
    int32_t windupDriftUs;
    int32_t windupResidualUs;

    uint8_t waypointsReached;

    /* V4-4a manual/no-IMU assertions. */
    uint32_t attValidSamples;
    int32_t disarmedThrottleMaxDevUs;
    int32_t armedThrottleMaxDevUs;
    int32_t auxModeManual;
    int32_t auxModeStab;
    int32_t auxModeNav;
    int32_t loopModeManual;
    int32_t loopModeStab;
    int32_t loopModeNavBand;

    /* Closed-loop ANGLE follow check, centidegrees. */
    int32_t angleTrackErrorCdeg;

    /* G5 internal send-to phase mask (1 << navSendToPhase_t) and the
     * number of ticks that flew send-to while a public nav mode was set. */
    uint32_t sendToPhaseMask;
    int32_t sendToPublicModeViolations;
    bool sendToActiveSeen;

    /* P10 autoland touchdown relative to the LAND waypoint, centimetres. */
    bool touchdownSeen;
    int32_t touchdownDistanceCm;
    int32_t touchdownLateralCm;
    int32_t touchdownAlongCm;
} silResult_t;

/* Run one scenario. Stepping is rejected before fcMain() when the scenario is
 * invalid or an input file cannot be opened. One call per process: the
 * production modules keep static state. */
bool silRun(const silScenario_t *scenario, silResult_t *result);
