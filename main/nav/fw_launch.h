/*
 * P12 - fixed-wing NAV LAUNCH state machine.
 *
 * Provenance: iNav 8.0 navigation/navigation_fw_launch.c:85-99 (the twelve
 * FW_LAUNCH_STATE_* states) and :63-99 (the event table), the onEntry handlers
 * and public methods in the same file, plus navigation.c:4944-4947
 * isNavLaunchEnabled() and fc/fc_msp_box.c:271-274 (box registered only while
 * FEATURE_FW_LAUNCH is off).
 *
 * The module is platform-free: the caller supplies the body-frame acceleration,
 * rotation, tilt cosine, GNSS heading validity/speed, stick positions and the
 * current altitude.  The FSM owns the iNav state names, order, transitions and
 * the 17 nav_fw_launch_* settings (task 8.4 exposes the parameters; this module
 * reads them into the iNav-shaped struct).
 *
 * All timing is integer milliseconds.  The project runs the FSM in the 10 Hz
 * navigation slot, so a threshold is reached on the first tick at or after it;
 * the acceptance allows one task period (100 ms) of granularity.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/*
 * navigation_fw_launch.c:37-38 constants.  LAUNCH_MOTOR_IDLE_SPINUP_TIME is a
 * fixed 1500 ms idle ramp, not a setting.
 */
#define FW_LAUNCH_SWING_MIN_ROTATION_DPS 100
#define FW_LAUNCH_MOTOR_IDLE_SPINUP_MS   1500

/* navigation_fw_launch.c:85-99, exact names and order. */
typedef enum {
    FW_LAUNCH_STATE_WAIT_THROTTLE = 0,
    FW_LAUNCH_STATE_IDLE_WIGGLE_WAIT,
    FW_LAUNCH_STATE_IDLE_MOTOR_DELAY,
    FW_LAUNCH_STATE_MOTOR_IDLE,
    FW_LAUNCH_STATE_WAIT_DETECTION,
    FW_LAUNCH_STATE_DETECTED,           /* FW_LAUNCH_DETECTED = 5 */
    FW_LAUNCH_STATE_MOTOR_DELAY,
    FW_LAUNCH_STATE_MOTOR_SPINUP,
    FW_LAUNCH_STATE_IN_PROGRESS,
    FW_LAUNCH_STATE_FINISH,
    FW_LAUNCH_STATE_ABORTED,            /* FW_LAUNCH_ABORTED = 10 */
    FW_LAUNCH_STATE_FLYING,             /* FW_LAUNCH_FLYING = 11 */
    FW_LAUNCH_STATE_COUNT
} fwLaunchState_t;

/* navigation_fw_launch.c:60-67, exact event names and order. */
typedef enum {
    FW_LAUNCH_EVENT_NONE = 0,
    FW_LAUNCH_EVENT_SUCCESS,
    FW_LAUNCH_EVENT_GOTO_DETECTION,
    FW_LAUNCH_EVENT_ABORT,
    FW_LAUNCH_EVENT_THROTTLE_LOW,
    FW_LAUNCH_EVENT_COUNT
} fwLaunchEvent_t;

/*
 * navigation.h navFwConfig_t fields used by the launch controller.  The 17
 * settings are global PG-group-2026 parameters (task 8.4); this mirror keeps
 * iNav's field names so the port stays traceable.
 */
typedef struct {
    uint16_t launch_throttle;
    uint16_t launch_idle_throttle;
    uint16_t launch_velocity_thresh;
    uint16_t launch_accel_thresh;
    uint8_t  launch_max_angle;
    uint16_t launch_time_thresh;
    uint16_t launch_idle_motor_timer;
    uint8_t  launch_wiggle_wake_idle;
    uint16_t launch_motor_timer;
    uint16_t launch_motor_spinup_time;
    uint16_t launch_end_time;
    uint16_t launch_min_time;
    uint16_t launch_timeout;
    uint16_t launch_max_altitude;
    uint8_t  launch_climb_angle;
    uint8_t  launch_manual_throttle;
    uint16_t launch_land_abort_deadband;
} fwLaunchConfig_t;

/*
 * One navigation-slot sample.  Accel is body-frame cm/s/s (x forward,
 * y right), rotationZ is degrees per second, tiltCosQ16 is
 * cos(roll)*cos(pitch) in Q16.16 (iNav calculateCosTiltAngle()).
 */
typedef struct {
    int32_t accelXCms2;
    int32_t accelYCms2;
    int32_t rotationZDps;
    int32_t tiltCosQ16;
    bool gpsHeadingValid;
    int32_t gpsGroundSpeedCms;
    bool throttleStickLow;
    uint16_t throttleStickUs;
    uint16_t rollStickUs;
    uint16_t pitchStickUs;
    int32_t actualAltCm;
    uint16_t throttleIdleUs;
    uint16_t maxThrottleUs;
    bool isProbablyNotFlying;
} fwLaunchInput_t;

/* State carried between navigation-slot calls. */
typedef struct {
    fwLaunchState_t state;
    uint32_t stateTimeMs;
    uint8_t pitchAngle;          /* smoothed launch climb angle, degrees */
    uint16_t throttleUs;
    bool resetPids;
    bool idleMotorAboutToStart;

    /* hasIdleWakeWiggleSucceeded() function-static state. */
    uint32_t wiggleTimeMs;
    uint32_t wigglesTimeMs;
    int8_t wiggleStageOne;
    uint8_t wiggleCount;
} fwLaunch_t;

/* The live config, bound to the 17 nav_fw_launch_* parameters on demand. */
const fwLaunchConfig_t *fwLaunchConfig(void);

/* The iNav settings.yaml defaults, used when a parameter lookup fails. */
const fwLaunchConfig_t *fwLaunchConfigDefault(void);

/* Refresh the 17 parameter bindings once (initialisation/configuration). */
void fwLaunchConfigReload(void);

/*
 * navigation_fw_launch.c:590-599 resetFixedWingLaunchController():
 * manual throttle starts in IN_PROGRESS, everything else in WAIT_THROTTLE.
 */
void fwLaunchReset(fwLaunch_t *launch, uint32_t nowMs);

/* navigation_fw_launch.c:601-604 enableFixedWingLaunchController(). */
void fwLaunchEnable(fwLaunch_t *launch, uint32_t nowMs);

/* navigation_fw_launch.c:606-609 abortFixedWingLaunch(). */
void fwLaunchAbort(fwLaunch_t *launch);

/*
 * navigation_fw_launch.c:552-585 applyFixedWingLaunchController(): run the
 * state machine until an onEntry returns NONE.
 */
void fwLaunchUpdate(fwLaunch_t *launch, const fwLaunchInput_t *in,
                    uint32_t nowMs);

fwLaunchState_t fwLaunchStatus(const fwLaunch_t *launch);

/* True while NAV_CTL_LAUNCH still owns the output (state < ABORTED). */
bool fwLaunchControls(const fwLaunch_t *launch);

/*
 * NAV_CTL_LAUNCH as published by the FC scheduler: true while the live
 * launch controller owns the output.  Implemented in main/fc_main.c, which
 * owns the single fwLaunch_t instance.
 */
bool fcLaunchIsActive(void);
