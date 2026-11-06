/*
 * P12 - fixed-wing NAV LAUNCH state machine.
 *
 * Provenance: iNav 8.0 navigation/navigation_fw_launch.c.  The state table,
 * onEntry handlers, timing constants and transitions are copied by name from
 * that file; the only substitutions are the caller-owned input/output (instead
 * of iNav's rcCommand/posControl globals) and integer fixed-point arithmetic.
 */

#include "nav/fw_launch.h"

#include <stddef.h>

#include "config/param.h"
#include "math/fixed.h"

#define FW_LAUNCH_STICK_MIDDLE_US 1500
#define FW_LAUNCH_IDLE_WARNING_MS 5000U
#define FW_LAUNCH_WIGGLE_STAGE_TIMEOUT_MS 100U
#define FW_LAUNCH_WIGGLE_RESET_MS 500U

static fwLaunchConfig_t s_config;
static bool s_configLoaded;

static uint16_t readU16(const char *name, uint16_t fallback)
{
    int32_t value;

    if (!paramGet(name, &value)) {
        return fallback;
    }
    if (value < 0) {
        return 0;
    }
    if (value > UINT16_MAX) {
        return UINT16_MAX;
    }
    return (uint16_t)value;
}

static uint8_t readU8(const char *name, uint8_t fallback)
{
    int32_t value;

    if (!paramGet(name, &value)) {
        return fallback;
    }
    if (value < 0) {
        return 0;
    }
    if (value > UINT8_MAX) {
        return UINT8_MAX;
    }
    return (uint8_t)value;
}

const fwLaunchConfig_t *fwLaunchConfigDefault(void)
{
    static const fwLaunchConfig_t defaults = {
        .launch_throttle = 1700,
        .launch_idle_throttle = 1000,
        .launch_velocity_thresh = 300,
        .launch_accel_thresh = 1863,
        .launch_max_angle = 45,
        .launch_time_thresh = 40,
        .launch_idle_motor_timer = 0,
        .launch_wiggle_wake_idle = 0,
        .launch_motor_timer = 500,
        .launch_motor_spinup_time = 100,
        .launch_end_time = 3000,
        .launch_min_time = 0,
        .launch_timeout = 5000,
        .launch_max_altitude = 0,
        .launch_climb_angle = 18,
        .launch_manual_throttle = 0,
        .launch_land_abort_deadband = 100,
    };

    return &defaults;
}

void fwLaunchConfigReload(void)
{
    const fwLaunchConfig_t *def = fwLaunchConfigDefault();

    s_config = *def;
    s_configLoaded = true;

    s_config.launch_throttle =
        readU16("nav_fw_launch_thr", def->launch_throttle);
    s_config.launch_idle_throttle =
        readU16("nav_fw_launch_idle_thr", def->launch_idle_throttle);
    s_config.launch_velocity_thresh =
        readU16("nav_fw_launch_velocity", def->launch_velocity_thresh);
    s_config.launch_accel_thresh =
        readU16("nav_fw_launch_accel", def->launch_accel_thresh);
    s_config.launch_max_angle =
        readU8("nav_fw_launch_max_angle", def->launch_max_angle);
    s_config.launch_time_thresh =
        readU16("nav_fw_launch_detect_time", def->launch_time_thresh);
    s_config.launch_idle_motor_timer =
        readU16("nav_fw_launch_idle_motor_delay",
                def->launch_idle_motor_timer);
    s_config.launch_wiggle_wake_idle =
        readU8("nav_fw_launch_wiggle_to_wake_idle",
               def->launch_wiggle_wake_idle);
    s_config.launch_motor_timer =
        readU16("nav_fw_launch_motor_delay", def->launch_motor_timer);
    s_config.launch_motor_spinup_time =
        readU16("nav_fw_launch_spinup_time", def->launch_motor_spinup_time);
    s_config.launch_end_time =
        readU16("nav_fw_launch_end_time", def->launch_end_time);
    s_config.launch_min_time =
        readU16("nav_fw_launch_min_time", def->launch_min_time);
    s_config.launch_timeout =
        readU16("nav_fw_launch_timeout", def->launch_timeout);
    s_config.launch_max_altitude =
        readU16("nav_fw_launch_max_altitude", def->launch_max_altitude);
    s_config.launch_climb_angle =
        readU8("nav_fw_launch_climb_angle", def->launch_climb_angle);
    s_config.launch_manual_throttle =
        readU8("nav_fw_launch_manual_throttle",
               def->launch_manual_throttle);
    s_config.launch_land_abort_deadband =
        readU16("nav_fw_launch_land_abort_deadband",
                def->launch_land_abort_deadband);
}

const fwLaunchConfig_t *fwLaunchConfig(void)
{
    if (!s_configLoaded) {
        fwLaunchConfigReload();
    }
    return &s_config;
}

static int32_t absI32(int32_t value)
{
    return value < 0 ? -value : value;
}

static uint32_t elapsedMs(const fwLaunch_t *launch, uint32_t nowMs)
{
    return nowMs - launch->stateTimeMs;
}

static void setCurrentState(fwLaunch_t *launch, fwLaunchState_t next,
                            uint32_t nowMs)
{
    launch->state = next;
    launch->stateTimeMs = nowMs;
}

static uint16_t scaleRamp(uint32_t value, uint32_t maxValue, uint16_t from,
                          uint16_t to)
{
    int32_t result;

    if (maxValue == 0U) {
        return to;
    }
    if (value > maxValue) {
        value = maxValue;
    }
    result = (int32_t)from +
             (((int32_t)to - (int32_t)from) * (int32_t)value) /
                 (int32_t)maxValue;
    if (result < 0) {
        return 0;
    }
    if (result > UINT16_MAX) {
        return UINT16_MAX;
    }
    return (uint16_t)result;
}

static uint16_t desiredThrottle(const fwLaunchInput_t *in, uint16_t value,
                                bool allowMotorStop)
{
    uint16_t idle = in->throttleIdleUs;
    uint16_t max = in->maxThrottleUs;

    if (max < idle) {
        max = idle;
    }
    if (allowMotorStop && value < idle) {
        return value;
    }
    if (value < idle) {
        value = idle;
    }
    if (value > max) {
        value = max;
    }
    return value;
}

static void applyThrottleIdleLogic(fwLaunch_t *launch,
                                   const fwLaunchInput_t *in,
                                   const fwLaunchConfig_t *config,
                                   bool forceMixerIdle)
{
    if (forceMixerIdle) {
        launch->throttleUs = in->throttleIdleUs;
    } else {
        launch->throttleUs = desiredThrottle(in, config->launch_idle_throttle,
                                             true);
    }
}

static int32_t maxAngleCosQ16(const fwLaunchConfig_t *config)
{
    q15_t sinValue;
    q15_t cosValue;

    radSinCos(cdegToRad((int32_t)config->launch_max_angle * 100),
              &sinValue, &cosValue);
    (void)sinValue;
    return (int32_t)cosValue * 2;
}

static bool sticksDeflected(const fwLaunchInput_t *in,
                            const fwLaunchConfig_t *config)
{
    int32_t deadband = (int32_t)config->launch_land_abort_deadband;
    int32_t roll = (int32_t)in->rollStickUs - FW_LAUNCH_STICK_MIDDLE_US;
    int32_t pitch = (int32_t)in->pitchStickUs - FW_LAUNCH_STICK_MIDDLE_US;

    return absI32(roll) > deadband || absI32(pitch) > deadband;
}

static bool sticksMoved(const fwLaunch_t *launch, const fwLaunchInput_t *in,
                        const fwLaunchConfig_t *config,
                        uint16_t initialTimeMs, uint32_t nowMs)
{
    uint32_t elapsed = elapsedMs(launch, nowMs);

    return (elapsed + (uint32_t)initialTimeMs) >= config->launch_min_time &&
           sticksDeflected(in, config);
}

static bool hasIdleWakeWiggleSucceeded(fwLaunch_t *launch,
                                       const fwLaunchInput_t *in,
                                       const fwLaunchConfig_t *config,
                                       uint32_t nowMs)
{
    bool withinLaunchAngle =
        in->tiltCosQ16 >= maxAngleCosQ16(config);
    uint8_t wiggleStrength =
        (config->launch_wiggle_wake_idle == 1) ? 50 : 40;
    int8_t wiggleDirection = 0;
    int16_t yawRate =
        (int16_t)((int32_t)in->rotationZDps * 40 / 164);

    if ((yawRate < -(int16_t)wiggleStrength ||
         yawRate > (int16_t)wiggleStrength) &&
        withinLaunchAngle) {
        wiggleDirection = (yawRate > 0) ? 1 : -1;

        if (launch->wiggleStageOne == 0) {
            launch->wiggleStageOne = wiggleDirection;
            launch->wigglesTimeMs = nowMs;
        } else if (launch->wiggleStageOne != wiggleDirection) {
            launch->wiggleStageOne = 0;
            launch->wiggleCount++;

            if (launch->wiggleCount == config->launch_wiggle_wake_idle) {
                return true;
            }
        }

        launch->wiggleTimeMs = nowMs;
    }

    if (((launch->wiggleStageOne != 0) &&
         (nowMs > launch->wiggleTimeMs +
                       FW_LAUNCH_WIGGLE_STAGE_TIMEOUT_MS)) ||
        ((launch->wiggleCount != 0) &&
         (nowMs > launch->wigglesTimeMs + FW_LAUNCH_WIGGLE_RESET_MS))) {
        launch->wiggleStageOne = 0;
        launch->wiggleCount = 0;
    }

    return false;
}

static bool launchMaxAltitudeReached(const fwLaunchConfig_t *config,
                                     const fwLaunchInput_t *in)
{
    return config->launch_max_altitude > 0 &&
           in->actualAltCm >= (int32_t)config->launch_max_altitude;
}

static fwLaunchEvent_t waitThrottle(fwLaunch_t *launch,
                                    const fwLaunchInput_t *in,
                                    uint32_t nowMs)
{
    const fwLaunchConfig_t *config = fwLaunchConfig();

    (void)nowMs;

    if (!in->throttleStickLow) {
        if (config->launch_idle_throttle > in->throttleIdleUs) {
            return FW_LAUNCH_EVENT_SUCCESS;
        }
        launch->pitchAngle = config->launch_climb_angle;
        return FW_LAUNCH_EVENT_GOTO_DETECTION;
    }

    applyThrottleIdleLogic(launch, in, config, true);
    launch->pitchAngle = 0;
    return FW_LAUNCH_EVENT_NONE;
}

static fwLaunchEvent_t idleWiggleWait(fwLaunch_t *launch,
                                      const fwLaunchInput_t *in,
                                      uint32_t nowMs)
{
    const fwLaunchConfig_t *config = fwLaunchConfig();

    if (in->throttleStickLow) {
        return FW_LAUNCH_EVENT_THROTTLE_LOW;
    }
    if (config->launch_wiggle_wake_idle == 0 ||
        config->launch_idle_motor_timer > 0) {
        return FW_LAUNCH_EVENT_GOTO_DETECTION;
    }

    applyThrottleIdleLogic(launch, in, config, true);

    if (hasIdleWakeWiggleSucceeded(launch, in, config, nowMs)) {
        launch->idleMotorAboutToStart = false;
        return FW_LAUNCH_EVENT_SUCCESS;
    }

    return FW_LAUNCH_EVENT_NONE;
}

static fwLaunchEvent_t idleMotorDelay(fwLaunch_t *launch,
                                      const fwLaunchInput_t *in,
                                      uint32_t nowMs)
{
    const fwLaunchConfig_t *config = fwLaunchConfig();
    uint32_t elapsed;

    if (in->throttleStickLow) {
        return FW_LAUNCH_EVENT_THROTTLE_LOW;
    }

    applyThrottleIdleLogic(launch, in, config, true);
    elapsed = elapsedMs(launch, nowMs);

    if (elapsed > config->launch_idle_motor_timer ||
        (config->launch_wiggle_wake_idle > 0 &&
         hasIdleWakeWiggleSucceeded(launch, in, config, nowMs))) {
        launch->idleMotorAboutToStart = false;
        return FW_LAUNCH_EVENT_SUCCESS;
    }

    launch->idleMotorAboutToStart =
        config->launch_idle_motor_timer > elapsed &&
        (config->launch_idle_motor_timer - elapsed) <
            FW_LAUNCH_IDLE_WARNING_MS;

    return FW_LAUNCH_EVENT_NONE;
}

static fwLaunchEvent_t motorIdle(fwLaunch_t *launch,
                                 const fwLaunchInput_t *in,
                                 uint32_t nowMs)
{
    const fwLaunchConfig_t *config = fwLaunchConfig();
    uint32_t elapsed;

    if (in->throttleStickLow) {
        return FW_LAUNCH_EVENT_THROTTLE_LOW;
    }

    elapsed = elapsedMs(launch, nowMs);
    if (elapsed > FW_LAUNCH_MOTOR_IDLE_SPINUP_MS) {
        applyThrottleIdleLogic(launch, in, config, false);
        return FW_LAUNCH_EVENT_SUCCESS;
    }

    launch->throttleUs =
        scaleRamp(elapsed, FW_LAUNCH_MOTOR_IDLE_SPINUP_MS,
                  in->throttleIdleUs, config->launch_idle_throttle);
    launch->pitchAngle =
        (uint8_t)scaleRamp(elapsed, FW_LAUNCH_MOTOR_IDLE_SPINUP_MS, 0,
                           config->launch_climb_angle);

    return FW_LAUNCH_EVENT_NONE;
}

static fwLaunchEvent_t waitDetection(fwLaunch_t *launch,
                                     const fwLaunchInput_t *in,
                                     uint32_t nowMs)
{
    const fwLaunchConfig_t *config = fwLaunchConfig();
    int32_t swingVelocity = 0;
    bool isForwardAccelerationHigh;
    bool isAircraftAlmostLevel;
    bool isBungeeLaunched;
    bool isSwingLaunched;
    bool isForwardLaunched;

    if (in->throttleStickLow) {
        return FW_LAUNCH_EVENT_THROTTLE_LOW;
    }

    if (absI32(in->rotationZDps) > FW_LAUNCH_SWING_MIN_ROTATION_DPS) {
        int32_t rotationMilliRadPerSec =
            (int32_t)in->rotationZDps * 17453 / 1000;

        if (rotationMilliRadPerSec != 0) {
            swingVelocity =
                (int32_t)(((int64_t)in->accelYCms2 * 1000) /
                          rotationMilliRadPerSec);
        }
    }

    isForwardAccelerationHigh =
        in->accelXCms2 > (int32_t)config->launch_accel_thresh;
    isAircraftAlmostLevel =
        in->tiltCosQ16 >= maxAngleCosQ16(config);
    isBungeeLaunched = isForwardAccelerationHigh && isAircraftAlmostLevel;
    isSwingLaunched =
        swingVelocity > (int32_t)config->launch_velocity_thresh &&
        in->accelXCms2 > 0;
    isForwardLaunched =
        in->gpsHeadingValid &&
        in->gpsGroundSpeedCms > (int32_t)config->launch_velocity_thresh &&
        in->accelXCms2 > 0;

    applyThrottleIdleLogic(launch, in, config, false);

    if (isBungeeLaunched || isSwingLaunched || isForwardLaunched) {
        if (elapsedMs(launch, nowMs) > config->launch_time_thresh) {
            return FW_LAUNCH_EVENT_SUCCESS;
        }
    } else {
        launch->stateTimeMs = nowMs;
    }

    return FW_LAUNCH_EVENT_NONE;
}

static fwLaunchEvent_t detected(fwLaunch_t *launch,
                                const fwLaunchInput_t *in,
                                uint32_t nowMs)
{
    const fwLaunchConfig_t *config = fwLaunchConfig();

    (void)nowMs;

    applyThrottleIdleLogic(launch, in, config, false);
    return FW_LAUNCH_EVENT_NONE;
}

static fwLaunchEvent_t motorDelay(fwLaunch_t *launch,
                                  const fwLaunchInput_t *in,
                                  uint32_t nowMs)
{
    const fwLaunchConfig_t *config = fwLaunchConfig();

    applyThrottleIdleLogic(launch, in, config, false);

    if (sticksMoved(launch, in, config, 0, nowMs)) {
        return FW_LAUNCH_EVENT_ABORT;
    }
    if (elapsedMs(launch, nowMs) > config->launch_motor_timer) {
        return FW_LAUNCH_EVENT_SUCCESS;
    }

    return FW_LAUNCH_EVENT_NONE;
}

static fwLaunchEvent_t motorSpinup(fwLaunch_t *launch,
                                   const fwLaunchInput_t *in,
                                   uint32_t nowMs)
{
    const fwLaunchConfig_t *config = fwLaunchConfig();
    uint32_t elapsed;
    uint16_t motorSpinUpMs;
    uint16_t launchThrottle;
    uint16_t minIdleThrottle;

    if (sticksMoved(launch, in, config, config->launch_motor_timer, nowMs)) {
        return FW_LAUNCH_EVENT_ABORT;
    }

    elapsed = elapsedMs(launch, nowMs);
    motorSpinUpMs = config->launch_motor_spinup_time;
    launchThrottle = desiredThrottle(in, config->launch_throttle, false);

    if (elapsed > motorSpinUpMs) {
        launch->throttleUs = launchThrottle;
        return FW_LAUNCH_EVENT_SUCCESS;
    }

    minIdleThrottle = in->throttleIdleUs;
    if (config->launch_idle_throttle > minIdleThrottle) {
        minIdleThrottle = config->launch_idle_throttle;
    }
    launch->throttleUs =
        scaleRamp(elapsed, motorSpinUpMs, minIdleThrottle, launchThrottle);

    return FW_LAUNCH_EVENT_NONE;
}

static fwLaunchEvent_t inProgress(fwLaunch_t *launch,
                                  const fwLaunchInput_t *in,
                                  uint32_t nowMs)
{
    const fwLaunchConfig_t *config = fwLaunchConfig();
    uint16_t initialTime = 0;

    if (config->launch_manual_throttle) {
        if (in->throttleStickLow) {
            launch->stateTimeMs = nowMs;
            launch->pitchAngle = 0;
            launch->throttleUs = in->throttleStickUs;
            if (sticksDeflected(in, config)) {
                return FW_LAUNCH_EVENT_ABORT;
            }
        } else {
            if (in->isProbablyNotFlying) {
                launch->stateTimeMs = nowMs;
            }
            launch->pitchAngle = config->launch_climb_angle;
            launch->throttleUs = in->throttleStickUs;
        }
    } else {
        initialTime = config->launch_motor_timer +
                      config->launch_motor_spinup_time;
        launch->throttleUs = desiredThrottle(in, config->launch_throttle,
                                             false);
    }

    if (launchMaxAltitudeReached(config, in)) {
        return FW_LAUNCH_EVENT_SUCCESS;
    }
    if (sticksMoved(launch, in, config, initialTime, nowMs)) {
        return FW_LAUNCH_EVENT_ABORT;
    }
    if (elapsedMs(launch, nowMs) > config->launch_timeout) {
        return FW_LAUNCH_EVENT_SUCCESS;
    }

    return FW_LAUNCH_EVENT_NONE;
}

static fwLaunchEvent_t finish(fwLaunch_t *launch,
                              const fwLaunchInput_t *in,
                              uint32_t nowMs)
{
    const fwLaunchConfig_t *config = fwLaunchConfig();
    uint32_t elapsed = elapsedMs(launch, nowMs);
    uint32_t endTimeMs = config->launch_end_time;

    if (elapsed > endTimeMs || sticksDeflected(in, config)) {
        return FW_LAUNCH_EVENT_SUCCESS;
    }

    if (!config->launch_manual_throttle) {
        launch->throttleUs =
            scaleRamp(elapsed, endTimeMs, config->launch_throttle,
                      launch->throttleUs);
    }
    launch->pitchAngle =
        (uint8_t)scaleRamp(elapsed, endTimeMs, config->launch_climb_angle,
                           launch->pitchAngle);

    return FW_LAUNCH_EVENT_NONE;
}

static fwLaunchEvent_t aborted(fwLaunch_t *launch,
                               const fwLaunchInput_t *in,
                               uint32_t nowMs)
{
    (void)launch;
    (void)in;
    (void)nowMs;
    return FW_LAUNCH_EVENT_NONE;
}

static fwLaunchEvent_t flying(fwLaunch_t *launch,
                              const fwLaunchInput_t *in,
                              uint32_t nowMs)
{
    (void)launch;
    (void)in;
    (void)nowMs;
    return FW_LAUNCH_EVENT_NONE;
}

typedef struct {
    fwLaunchEvent_t (*onEntry)(fwLaunch_t *, const fwLaunchInput_t *,
                               uint32_t);
    fwLaunchEvent_t onEvent[FW_LAUNCH_EVENT_COUNT];
} fwLaunchStateDescriptor_t;

static const fwLaunchStateDescriptor_t s_launchStateMachine
    [FW_LAUNCH_STATE_COUNT] = {
        [FW_LAUNCH_STATE_WAIT_THROTTLE] = {
            .onEntry = waitThrottle,
            .onEvent = {
                [FW_LAUNCH_EVENT_SUCCESS] = FW_LAUNCH_STATE_IDLE_WIGGLE_WAIT,
                [FW_LAUNCH_EVENT_GOTO_DETECTION] =
                    FW_LAUNCH_STATE_WAIT_DETECTION,
            },
        },
        [FW_LAUNCH_STATE_IDLE_WIGGLE_WAIT] = {
            .onEntry = idleWiggleWait,
            .onEvent = {
                [FW_LAUNCH_EVENT_SUCCESS] = FW_LAUNCH_STATE_MOTOR_IDLE,
                [FW_LAUNCH_EVENT_GOTO_DETECTION] =
                    FW_LAUNCH_STATE_IDLE_MOTOR_DELAY,
                [FW_LAUNCH_EVENT_THROTTLE_LOW] =
                    FW_LAUNCH_STATE_WAIT_THROTTLE,
            },
        },
        [FW_LAUNCH_STATE_IDLE_MOTOR_DELAY] = {
            .onEntry = idleMotorDelay,
            .onEvent = {
                [FW_LAUNCH_EVENT_SUCCESS] = FW_LAUNCH_STATE_MOTOR_IDLE,
                [FW_LAUNCH_EVENT_THROTTLE_LOW] =
                    FW_LAUNCH_STATE_WAIT_THROTTLE,
            },
        },
        [FW_LAUNCH_STATE_MOTOR_IDLE] = {
            .onEntry = motorIdle,
            .onEvent = {
                [FW_LAUNCH_EVENT_SUCCESS] = FW_LAUNCH_STATE_WAIT_DETECTION,
                [FW_LAUNCH_EVENT_THROTTLE_LOW] =
                    FW_LAUNCH_STATE_WAIT_THROTTLE,
            },
        },
        [FW_LAUNCH_STATE_WAIT_DETECTION] = {
            .onEntry = waitDetection,
            .onEvent = {
                [FW_LAUNCH_EVENT_SUCCESS] = FW_LAUNCH_STATE_DETECTED,
                [FW_LAUNCH_EVENT_THROTTLE_LOW] =
                    FW_LAUNCH_STATE_WAIT_THROTTLE,
            },
        },
        [FW_LAUNCH_STATE_DETECTED] = {
            .onEntry = detected,
            .onEvent = {
                /* Waiting for the navigation layer to call
                 * fwLaunchEnable(). */
            },
        },
        [FW_LAUNCH_STATE_MOTOR_DELAY] = {
            .onEntry = motorDelay,
            .onEvent = {
                [FW_LAUNCH_EVENT_SUCCESS] = FW_LAUNCH_STATE_MOTOR_SPINUP,
                [FW_LAUNCH_EVENT_ABORT] = FW_LAUNCH_STATE_ABORTED,
            },
        },
        [FW_LAUNCH_STATE_MOTOR_SPINUP] = {
            .onEntry = motorSpinup,
            .onEvent = {
                [FW_LAUNCH_EVENT_SUCCESS] = FW_LAUNCH_STATE_IN_PROGRESS,
                [FW_LAUNCH_EVENT_ABORT] = FW_LAUNCH_STATE_ABORTED,
            },
        },
        [FW_LAUNCH_STATE_IN_PROGRESS] = {
            .onEntry = inProgress,
            .onEvent = {
                [FW_LAUNCH_EVENT_SUCCESS] = FW_LAUNCH_STATE_FINISH,
                [FW_LAUNCH_EVENT_ABORT] = FW_LAUNCH_STATE_ABORTED,
            },
        },
        [FW_LAUNCH_STATE_FINISH] = {
            .onEntry = finish,
            .onEvent = {
                [FW_LAUNCH_EVENT_SUCCESS] = FW_LAUNCH_STATE_FLYING,
            },
        },
        [FW_LAUNCH_STATE_ABORTED] = {
            .onEntry = aborted,
        },
        [FW_LAUNCH_STATE_FLYING] = {
            .onEntry = flying,
        },
    };

void fwLaunchReset(fwLaunch_t *launch, uint32_t nowMs)
{
    const fwLaunchConfig_t *config;

    if (launch == NULL) {
        return;
    }
    fwLaunchConfigReload();
    config = fwLaunchConfig();

    launch->pitchAngle = 0;
    launch->throttleUs = 0;
    launch->resetPids = false;
    launch->idleMotorAboutToStart = false;
    launch->wiggleTimeMs = 0;
    launch->wigglesTimeMs = 0;
    launch->wiggleStageOne = 0;
    launch->wiggleCount = 0;

    setCurrentState(launch,
                    config->launch_manual_throttle
                        ? FW_LAUNCH_STATE_IN_PROGRESS
                        : FW_LAUNCH_STATE_WAIT_THROTTLE,
                    nowMs);
}

void fwLaunchEnable(fwLaunch_t *launch, uint32_t nowMs)
{
    if (launch == NULL) {
        return;
    }
    setCurrentState(launch, FW_LAUNCH_STATE_MOTOR_DELAY, nowMs);
}

void fwLaunchAbort(fwLaunch_t *launch)
{
    if (launch == NULL) {
        return;
    }
    setCurrentState(launch, FW_LAUNCH_STATE_ABORTED, 0);
}

void fwLaunchUpdate(fwLaunch_t *launch, const fwLaunchInput_t *in,
                    uint32_t nowMs)
{
    const fwLaunchConfig_t *config;

    if (launch == NULL || in == NULL) {
        return;
    }

    fwLaunchConfigReload();
    config = fwLaunchConfig();

    if ((unsigned)launch->state >= FW_LAUNCH_STATE_COUNT) {
        launch->state = FW_LAUNCH_STATE_WAIT_THROTTLE;
        launch->stateTimeMs = nowMs;
    }

    while (s_launchStateMachine[launch->state].onEntry != NULL) {
        fwLaunchEvent_t event =
            s_launchStateMachine[launch->state].onEntry(launch, in, nowMs);
        fwLaunchState_t next;

        if (event == FW_LAUNCH_EVENT_NONE) {
            break;
        }
        next = s_launchStateMachine[launch->state].onEvent[event];
        if ((unsigned)next >= FW_LAUNCH_STATE_COUNT) {
            break;
        }
        setCurrentState(launch, next, nowMs);
    }

    launch->resetPids =
        launch->state < FW_LAUNCH_STATE_MOTOR_SPINUP ||
        in->isProbablyNotFlying ||
        (config->launch_manual_throttle && in->throttleStickLow);
    if (!fwLaunchControls(launch)) {
        launch->resetPids = false;
    }
}

fwLaunchState_t fwLaunchStatus(const fwLaunch_t *launch)
{
    return launch != NULL ? launch->state : FW_LAUNCH_STATE_WAIT_THROTTLE;
}

bool fwLaunchControls(const fwLaunch_t *launch)
{
    return launch != NULL && launch->state < FW_LAUNCH_STATE_ABORTED;
}
