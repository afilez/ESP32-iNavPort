/*
 * O5 - control service.
 *
 * Runs the 100 Hz mode dispatch, the STAB angle/rate cascade and the rate PID
 * instances, then hands one setpoint (or NULL in MANUAL) to the output layer.
 * It never writes PWM; rc_output.c remains the only output writer.
 *
 * Contract: docs/fc/components/o5-control-service.md sections 3, 4 and 5.
 *
 * Integration extension: the component document shows controlProcess(void).
 * The 100 Hz slot supplies its inputs through the documented setpoint path, so
 * this build uses controlProcess(rc, attitude, failsafe, dtUs). The setpoint
 * type and the mode API are unchanged.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "attitude/attitude.h"
#include "pid.h"
#include "rc/failsafe.h"
#include "rc/rc_channels.h"
#include "setpoint.h"

bool controlInit(void);

/*
 * Hand the N5 navigation setpoint to the control service. The 10 Hz nav slot
 * calls this after every navUpdate. The setpoint is used only in NAV mode;
 * rollDeg/pitchDeg are desired angles, yawRateDps is a desired rate and the
 * throttle is axis[3] in Q15.
 *
 * A NULL or invalid setpoint, or one not refreshed within
 * CONTROL_NAV_TIMEOUT_MS, makes NAV fall back to MANUAL. NAV runs the same
 * angle/rate PID path as STAB and then calls the output layer.
 */
#define CONTROL_NAV_TIMEOUT_MS 250U
void controlSetNavSetpoint(const controlSetpoint_t *setpoint);

/* One 100 Hz step. rc, attitude or failsafe may be NULL. dtUs is the elapsed
 * time from the scheduler and is passed unchanged to the PID instances. */
void controlProcess(const rcChannels_t *rc,
                    const attitudeSnapshot_t *attitude,
                    const failsafeVerdict_t *failsafe,
                    uint32_t dtUs);

void controlSetMode(outputMode_t mode);
outputMode_t controlGetMode(void);

/*
 * Copy the configured gain bank for MSP2_PID. Only PID_ROLL, PID_PITCH and
 * PID_YAW are populated; every other pidIndex_e item stays zero. Returns false
 * before controlInit().
 */
bool controlGetPidBank(pidBank_t *out);
