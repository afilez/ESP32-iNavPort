/*
 * O4 - failsafe service.
 *
 * Contract: docs/fc/components/o4-failsafe.md sections 3, 4 and 5.
 */
#include "failsafe.h"

#include <stddef.h>

static failsafeState_t s_state;
static uint32_t s_stateSinceMs;

/*
 * Wrap-safe age in ms. A zero, backwards or non-monotonic timestamp yields 0
 * so that a bad clock can never trip failsafe on its own.
 */
static uint32_t elapsedMs(uint32_t nowMs, uint32_t thenMs)
{
    int32_t delta = (int32_t)(nowMs - thenMs);

    if (delta <= 0) {
        return 0u;
    }
    return (uint32_t)delta;
}

failsafeRequest_t failsafeEvaluate(const rcChannels_t *rc,
                                   uint32_t nowMs,
                                   bool imuValid,
                                   uint32_t imuTimestampMs)
{
    failsafeRequest_t request = { false, false, false };

    if (rc == NULL || !rc->valid) {
        request.rcLost = true;
    } else if (elapsedMs(nowMs, rc->lastUpdateMs) > TARGET_RC_FAILSAFE_MS) {
        request.rcLost = true;
    }

    /* Advisory only: a missing or stale IMU must never disarm MANUAL. */
    if (!imuValid) {
        request.imuUnhealthy = true;
    } else if (elapsedMs(nowMs, imuTimestampMs) > FAILSAFE_IMU_TIMEOUT_MS) {
        request.imuUnhealthy = true;
    }

    return request;
}

bool failsafeRequestActive(const failsafeRequest_t *request)
{
    if (request == NULL) {
        return true;
    }
    /* IMU health is advisory: O5 uses it for the STAB/NAV fallback. Only a
     * lost RC link or a navigation fault may request failsafe. */
    return request->rcLost || request->navFault;
}

void failsafeInit(void)
{
    s_state = FAILSAFE_STATE_OK;
    s_stateSinceMs = 0u;
}

static bool frameIsFresh(const rcChannels_t *rc, uint32_t nowMs)
{
    if (rc == NULL || !rc->valid) {
        return false;
    }
    return elapsedMs(nowMs, rc->lastUpdateMs) <= TARGET_RC_FAILSAFE_MS;
}

failsafeVerdict_t failsafeUpdate(const rcChannels_t *rc,
                                 uint32_t nowMs,
                                 bool imuValid,
                                 uint32_t imuTimestampMs,
                                 bool navFault)
{
    failsafeRequest_t request = failsafeEvaluate(rc, nowMs, imuValid,
                                                 imuTimestampMs);
    failsafeVerdict_t verdict;

    request.navFault = navFault;

    if (failsafeRequestActive(&request)) {
        switch (s_state) {
        case FAILSAFE_STATE_OK:
            s_state = FAILSAFE_STATE_LINK_LOST;
            s_stateSinceMs = nowMs;
            break;
        case FAILSAFE_STATE_RECOVERING:
            s_state = FAILSAFE_STATE_LINK_LOST;
            s_stateSinceMs = nowMs;
            break;
        case FAILSAFE_STATE_LINK_LOST:
            if (elapsedMs(nowMs, s_stateSinceMs) > FAILSAFE_CONFIRM_MS) {
                s_state = FAILSAFE_STATE_FAILSAFE;
            }
            break;
        case FAILSAFE_STATE_FAILSAFE:
        default:
            break;
        }
    } else {
        switch (s_state) {
        case FAILSAFE_STATE_LINK_LOST:
        case FAILSAFE_STATE_FAILSAFE:
            /* Recovery needs one fresh valid frame, not just a cleared flag. */
            if (frameIsFresh(rc, nowMs)) {
                s_state = FAILSAFE_STATE_RECOVERING;
                s_stateSinceMs = nowMs;
            }
            break;
        case FAILSAFE_STATE_RECOVERING:
            if (!frameIsFresh(rc, nowMs)) {
                s_state = FAILSAFE_STATE_LINK_LOST;
                s_stateSinceMs = nowMs;
            } else if (elapsedMs(nowMs, s_stateSinceMs) >
                       FAILSAFE_RECOVERY_MS) {
                s_state = FAILSAFE_STATE_OK;
            }
            break;
        case FAILSAFE_STATE_OK:
        default:
            break;
        }
    }

    /* Hold safe output for as long as the output layer is not yet OK. */
    if (s_state != FAILSAFE_STATE_OK && !failsafeRequestActive(&request)) {
        request.rcLost = true;
    }

    verdict.request = request;
    verdict.state = s_state;
    return verdict;
}
