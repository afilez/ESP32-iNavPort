/*
 * O4 - failsafe service.
 *
 * Aggregates RC link, IMU and navigation health into one request that the
 * output layer (O3) uses as an override. It never writes PWM and never arms
 * anything.
 *
 * Contract: docs/fc/components/o4-failsafe.md sections 3, 4 and 5.
 * The component document names main/control/failsafe.h; this build keeps the
 * module next to the RC/output layer as required by the integration task, so
 * the public interface below is unchanged.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "rc_channels.h"
#include "target_config.h"

#ifndef TARGET_RC_FAILSAFE_MS
#define TARGET_RC_FAILSAFE_MS 100u
#endif

/* Documented IMU age limit, ms (o4-failsafe.md section 3.1). */
#define FAILSAFE_IMU_TIMEOUT_MS 200u

/* RC loss is latched by TARGET_RC_FAILSAFE_MS (documented by B1).  LINK_LOST
 * holds safe output while the condition is confirmed; FAILSAFE is the same
 * safe output after the confirmation window, and RECOVERING holds safe output
 * until one fresh valid frame has been seen for the recovery window. */
#define FAILSAFE_CONFIRM_MS  TARGET_RC_FAILSAFE_MS
#define FAILSAFE_RECOVERY_MS TARGET_RC_FAILSAFE_MS

typedef struct {
    bool rcLost;
    bool imuUnhealthy;  /* advisory only; never requests failsafe */
    bool navFault;
} failsafeRequest_t;

typedef enum {
    FAILSAFE_STATE_OK = 0,
    FAILSAFE_STATE_LINK_LOST,
    FAILSAFE_STATE_RECOVERING,
    FAILSAFE_STATE_FAILSAFE
} failsafeState_t;

typedef struct {
    failsafeRequest_t request;
    failsafeState_t state;
} failsafeVerdict_t;

/*
 * Pure evaluation of the documented inputs. NULL inputs are unhealthy.
 * Zero or backwards time produces an age of 0, so it never trips the timeout.
 */
failsafeRequest_t failsafeEvaluate(const rcChannels_t *rc,
                                   uint32_t nowMs,
                                   bool imuValid,
                                   uint32_t imuTimestampMs);

/* Stateful service used by the 100 Hz control slot. No side effects outside
 * its own state. */
void failsafeInit(void);

failsafeVerdict_t failsafeUpdate(const rcChannels_t *rc,
                                 uint32_t nowMs,
                                 bool imuValid,
                                 uint32_t imuTimestampMs,
                                 bool navFault);

/* True when the request asks the output layer to fail safe: RC lost or a
 * navigation fault. IMU health is advisory only. */
bool failsafeRequestActive(const failsafeRequest_t *request);
