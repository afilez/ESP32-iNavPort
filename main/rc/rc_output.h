/*
 * O3 - output layer.
 *
 * The only module that writes PWM. It sanitises the RC channel frame, runs
 * the ARM/rearm state machine, applies failsafe pulses and dispatches the
 * selected mode:
 *
 *   MANUAL, ctl == NULL, TARGET_MANUAL_MIXER == 0   passthrough (bridge)
 *   MANUAL, ctl == NULL, TARGET_MANUAL_MIXER == 1   controlComputeRcCommand()
 *                                                   -> rcCommand -> axes
 *                                                   (weak-seam raw-us fallback
 *                                                   only for host link guards)
 *   MANUAL, ctl != NULL                             ctl axes -> mixer
 *   STAB / NAV                                      ctl -> mixer
 *   STAB / NAV, ctl NULL or invalid                 manual fallback
 *
 * An IMU fault is advisory: only a lost RC link or a nav fault failsafes.
 *
 * Contract: docs/fc/components/o3-output-layer.md sections 3, 4 and 5.
 */
#pragma once

#include <stdbool.h>

#include "control/setpoint.h"
#include "failsafe.h"
#include "rc_channels.h"

bool rcOutputInit(void);

/*
 * Start hardware PWM generation. Called once after boot initialization has
 * completed and rcOutputInit() has preloaded the disarmed pulses; before this
 * call the HAL emits no PWM. Returns false when output init failed or start
 * could not be completed (outputs are then left disabled).
 */
bool rcOutputStart(void);

/* Stop PWM generation and disable further output writes (boot abort path). */
void rcOutputStop(void);

/* Bind the cached servo_protocol value before boot-only SBUS setup. */
void rcOutputBindServoProtocol(void);

/* True when the active servo protocol drives the SBUS transmitter. */
bool rcOutputUsesSbus(void);

/*
 * dtUs is the measured loop period; it drives the servo mixer speed limiter.
 */
void rcOutputProcess(const rcChannels_t *rc,
                     const controlSetpoint_t *ctl,
                     outputMode_t mode,
                     uint32_t dtUs);

/*
 * The only public manual setpoint builder.  axis[0..2] are copied unchanged
 * from the iNav rcCommand domain (RPY -500..+500, yaw already negated by
 * controlComputeRcCommand()); throttleUs is converted to axis[3] in Q15 here.
 */
void rcOutputBuildManualSetpointFromCommand(const failsafeRcCommand_t *cmd,
                                            controlSetpoint_t *out);

/* iNav getThrottleIdleValue(): min_command + idle% of the throttle range. */
uint16_t rcOutputThrottleIdleUs(void);

/* ARM state exported for consumers such as the ESC frame builder. */
bool rcOutputIsArmed(void);

/*
 * The cached arming-disable mask (iNav runtime_config.h:21-40 bit positions)
 * refreshed by every rcOutputProcess() call.  The arm decision is
 * "mask == 0", so a reported reason can never disagree with it.
 */
uint32_t rcOutputArmingDisableFlags(void);

/* Latches on the first arm and never clears on disarm (iNav WAS_EVER_ARMED). */
bool rcOutputWasEverArmed(void);

/*
 * Failsafe disarm entry (iNav disarm(DISARM_FAILSAFE), flight/failsafe.c:588):
 * clears the arm state.  The next rcOutputProcess() writes the existing
 * disarmed outputs.
 */
void rcOutputForceDisarm(void);

/* HIL session hook: forces disarm and the rearm latch on either transition, so
 * a simulator session can never arm or keep outputs live.  Called by hil.c. */
void rcOutputHilSetActive(bool active);

/*
 * True once the boot output layer has initialized and output writes are
 * enabled. Hardware PWM generation remains stopped until rcOutputStart().
 */
bool rcOutputOutputsReady(void);

/* PWM pool size installed at init from the target pin-resource table. */
uint8_t rcOutputCount(void);

/*
 * Legacy runtime remap entry.  Output mapping is frozen after boot, so this is
 * a side-effect-free stub that always returns false and never touches the HAL.
 */
bool rcOutputReconfigurePwm(void);
