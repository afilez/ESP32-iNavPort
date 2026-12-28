#include "nav/fw_position.h"

#include "platform.h"

#include <stddef.h>

#include "config/param.h"
#include "config/pg.h"
#include "control/pid.h"
#include "math/div64.h"
#include "math/fixed.h"
#include "rx/rx.h"

extern const rcChannels_t *rxGetChannels(void) __attribute__((weak));
extern uint8_t fwAltitudeControlSmoothness(void) __attribute__((weak));

#define FW_POS_DTERM_MILLIHZ      10000L /* NAV_DTERM_CUT_HZ 10 */
#define FW_POS_ROLL_BASE_MILLIHZ  10000L /* NAV_FW_BASE_ROLL_CUTOFF_FREQUENCY_HZ 10 */
#define FW_POS_MONITOR_US         500000L /* 2 Hz */
#define FW_POS_LOITER_LEFT        1
#define FW_POS_LOITER_YAW         2

static q16_t s_integ;
static q16_t s_lastError;
static q16_t s_dFilter;
static q16_t s_rollFilter;
static bool s_haveLast;
static bool s_forceTurn;
static int32_t s_previousError;
static bool s_errorDecreasing;
static uint32_t s_monitorUs;
static q16_t s_yawInteg;
static q16_t s_yawLastError;
static q16_t s_yawDFilter;
static bool s_yawHaveLast;

typedef struct {
    uint8_t loiterDirection;
    uint8_t bankAngle;
    uint8_t controlSmoothness;
    uint8_t useFwYawControl;
    uint8_t yawDeadband;
    uint16_t posHdgPidsumLimit;
} fwPosCfg_t;

static fwPosCfg_t s_fwPosCfg = {0, 35, 0, 0, 0, 350};

static uint32_t s_bindGeneration;
static bool s_bound;

static void fwPosBindCfg(void)
{
    uint32_t generation = paramTableGeneration();

    if (s_bound && generation == s_bindGeneration) {
        return;
    }
    s_bindGeneration = generation;
    s_bound = true;
    (void)paramBind("fw_loiter_direction", &s_fwPosCfg.loiterDirection);
    (void)paramBind("nav_fw_bank_angle", &s_fwPosCfg.bankAngle);
    if (fwAltitudeControlSmoothness != NULL) {
        s_fwPosCfg.controlSmoothness = fwAltitudeControlSmoothness();
    } else {
        (void)paramBind("nav_fw_control_smoothness",
                        &s_fwPosCfg.controlSmoothness);
    }
    (void)paramBind("nav_use_fw_yaw_control", &s_fwPosCfg.useFwYawControl);
    (void)paramBind("nav_fw_yaw_deadband", &s_fwPosCfg.yawDeadband);
    (void)paramBind("nav_fw_pos_hdg_pidsum_limit",
                    &s_fwPosCfg.posHdgPidsumLimit);
}

static q16_t satQ16(int64_t value)
{
    if (value > INT32_MAX) {
        return INT32_MAX;
    }
    if (value < INT32_MIN) {
        return INT32_MIN;
    }
    return (q16_t)value;
}

static q16_t clampQ16(q16_t value, q16_t low, q16_t high)
{
    if (value < low) {
        return low;
    }
    if (value > high) {
        return high;
    }
    return value;
}

static int32_t wrap18000(int32_t angle)
{
    angle %= 36000;
    if (angle > 18000) {
        angle -= 36000;
    } else if (angle < -18000) {
        angle += 36000;
    }
    return angle;
}

static q16_t pt1Alpha(int32_t milliHz, uint32_t dtUs)
{
    /* 65536/1e6 = 1024/15625; dtUs <= 200000 keeps dtUs*1024 in int32. */
    int32_t dtQ16 = fcDivS32By15625((int32_t)dtUs * 1024);
    int64_t rcQ16;

    if (milliHz <= 0) {
        return (q16_t)Q16_ONE;
    }
    /* RAD_2PI * milliHz <= ~4.16e9 < 2^32; rcQ16 <= ~1.02e8. */
    rcQ16 = fcDivS64U32((int64_t)1000 * Q16_ONE * Q16_ONE,
                        (uint32_t)((int64_t)RAD_2PI * milliHz));
    if (rcQ16 + dtQ16 <= 0) {
        return 0;
    }
    /* dtQ16*65536 <= 8.6e8 and rcQ16+dtQ16 fit int32, so this is a 32-bit
     * divide rather than __divdi3. */
    return (q16_t)((int32_t)(dtQ16 * Q16_ONE) /
                   (int32_t)(rcQ16 + dtQ16));
}

static q16_t pt1Apply(q16_t state, q16_t input, q16_t alpha)
{
    return (q16_t)((int64_t)state + q16Mul(alpha, input - state));
}

static pidProfile_t *positionProfile(void)
{
    uint8_t index = systemConfig.current_profile_index;

    if (index >= MAX_PID_PROFILE_COUNT) {
        index = 0;
    }
    return &pidProfiles[index];
}

int8_t fwPositionLoiterDirection(void)
{
    int32_t direction;

    direction = s_fwPosCfg.loiterDirection;

    if (direction == FW_POS_LOITER_LEFT) {
        return -1;
    }
    if (direction == FW_POS_LOITER_YAW) {
        const rcChannels_t *rc = rxGetChannels != NULL ? rxGetChannels() : NULL;

        if (rc != NULL && rc->count >= 4U) {
            /* navigation_fixedwing.c:238-246: rcCommand[YAW] is the negated
             * stick, so stick right (< -250) is RIGHT (+1), stick left is -1. */
            if (rc->channel[RC_CHANNEL_YAW].data > 1750U) {
                return 1;
            }
            if (rc->channel[RC_CHANNEL_YAW].data < 1250U) {
                return -1;
            }
        }
    }
    return 1;
}

void fwPositionReset(void)
{
    fwPosBindCfg();
    s_integ = 0;
    s_lastError = 0;
    s_dFilter = 0;
    s_rollFilter = 0;
    s_haveLast = false;
    s_forceTurn = false;
    s_previousError = 0;
    s_errorDecreasing = false;
    s_monitorUs = 0;
    s_yawInteg = 0;
    s_yawLastError = 0;
    s_yawDFilter = 0;
    s_yawHaveLast = false;
}

FC_HOT_CODE void fwPositionUpdate(uint32_t dtUs, int32_t targetHeadingCdeg,
                      int32_t courseCdeg, q16_t *rollDeg,
                      q16_t *yawRateDps)
{
    pidBank_t *bank = &positionProfile()->bank_fw;
    uint8_t pWire = pidGainToWire(bank->pid[PID_POS_XY].P);
    uint8_t iWire = pidGainToWire(bank->pid[PID_POS_XY].I);
    uint8_t dWire = pidGainToWire(bank->pid[PID_POS_XY].D);
    /* Wire gains * Q16_ONE fit int32; exact constant-reciprocal division. */
    q16_t kP = (q16_t)fcDivS32By100((int32_t)pWire * Q16_ONE);
    q16_t kI = (q16_t)fcDivS32By100((int32_t)iWire * Q16_ONE);
    q16_t kD = (q16_t)fcDivS32By100((int32_t)dWire * Q16_ONE);
    q16_t kT = 0;
    q16_t maxBank;
    int32_t errorCdeg;
    q16_t error;
    q16_t pTerm;
    q16_t dTerm = 0;
    q16_t out;
    q16_t clamped;
    q16_t back = 0;
    int64_t dtQ16;
    int32_t smoothness;

    if (rollDeg == NULL || yawRateDps == NULL || dtUs == 0U) {
        return;
    }
    *rollDeg = 0;
    *yawRateDps = 0;

    errorCdeg = wrap18000(targetHeadingCdeg - courseCdeg);
    if (errorCdeg > 17000 || errorCdeg < -17000) {
        s_forceTurn = true;
    } else if ((errorCdeg < 9000 && errorCdeg > -9000) && s_forceTurn) {
        s_forceTurn = false;
    }
    if (s_forceTurn) {
        errorCdeg = fwPositionLoiterDirection() * (errorCdeg < 0 ? -errorCdeg : errorCdeg);
    }

    s_monitorUs += dtUs;
    if (s_monitorUs >= FW_POS_MONITOR_US) {
        s_errorDecreasing =
            (s_previousError < 0 ? -s_previousError : s_previousError) >
            (errorCdeg < 0 ? -errorCdeg : errorCdeg);
        s_previousError = errorCdeg;
        s_monitorUs = 0;
    }

    dtQ16 = fcDivS32By15625((int32_t)dtUs * 1024);
    if (dtQ16 <= 0) {
        return;
    }
    error = satQ16((int64_t)errorCdeg * Q16_ONE);

    if (pWire > 0 && iWire > 0) {
        int32_t ti = ((int32_t)pWire << 16) / iWire;
        int32_t td = ((int32_t)dWire << 16) / pWire;

        if (ti + td > 0) {
            kT = (q16_t)fcDivS64U32(
                (int64_t)2 * Q16_ONE * Q16_ONE, (uint32_t)(ti + td));
        }
    }

    pTerm = q16Mul(error, kP);
    if (s_haveLast) {
        q16_t rawD = (q16_t)fcDivS64U32(
            ((int64_t)error - s_lastError) * Q16_ONE, (uint32_t)dtQ16);
        q16_t alphaD = pt1Alpha(FW_POS_DTERM_MILLIHZ, dtUs);

        s_dFilter = pt1Apply(s_dFilter, rawD, alphaD);
        dTerm = q16Mul(kD, s_dFilter);
    }

    out = satQ16((int64_t)pTerm + s_integ + dTerm);
    maxBank = (q16_t)((int64_t)s_fwPosCfg.bankAngle * 100 * Q16_ONE);
    clamped = clampQ16(out, (q16_t)-maxBank, maxBank);
    back = satQ16((int64_t)clamped - out);
    if (back != 0 && ((back < 0) == (s_integ < 0))) {
        back = 0;
    }

    {
        int64_t oldInteg = s_integ;
        int64_t newInteg = (int64_t)s_integ +
                           q16Mul(q16Mul(error, kI), (q16_t)dtQ16) +
                           q16Mul(q16Mul(back, kT), (q16_t)dtQ16);

        if (s_errorDecreasing &&
            (newInteg < 0 ? -newInteg : newInteg) >=
                (oldInteg < 0 ? -oldInteg : oldInteg)) {
            newInteg = oldInteg;
        }
        s_integ = satQ16(newInteg);
    }

    smoothness = fwAltitudeControlSmoothness != NULL
                     ? (int32_t)fwAltitudeControlSmoothness()
                     : (int32_t)s_fwPosCfg.controlSmoothness;
    if (smoothness < 0) {
        smoothness = 0;
    } else if (smoothness > 9) {
        smoothness = 9;
    }
    {
        int32_t offset = 10 - smoothness;
        int32_t cube = offset * offset * offset;
        int32_t milliHz = 10 * cube + 100;
        q16_t alphaP = pt1Alpha(milliHz, dtUs);

        s_rollFilter = pt1Apply(s_rollFilter, clamped, alphaP);
        s_rollFilter = clampQ16(s_rollFilter, (q16_t)-maxBank, maxBank);
    }

    *rollDeg = (q16_t)fcDivS32By100((int32_t)s_rollFilter);

    /*
     * navigation_fixedwing.c:364-392 processHeadingYawController(), gated by
     * nav_use_fw_yaw_control (settings.yaml:3054, default OFF).  The heading
     * PID runs on the forced-turn heading error with the yaw deadband, and
     * its output is the yaw-rate command in deg/s.
     */
    *yawRateDps = 0;
    if (s_fwPosCfg.useFwYawControl != 0) {
        int32_t deadband = s_fwPosCfg.yawDeadband * 100;
        int32_t yawErrorCdeg = errorCdeg;
        q16_t yawError;
        q16_t pWireH = pidGainToWire(bank->pid[PID_POS_HEADING].P);
        q16_t iWireH = pidGainToWire(bank->pid[PID_POS_HEADING].I);
        q16_t dWireH = pidGainToWire(bank->pid[PID_POS_HEADING].D);
        q16_t kPH = (q16_t)fcDivS32By10((int32_t)pWireH * Q16_ONE);
        q16_t kIH = (q16_t)fcDivS32By10((int32_t)iWireH * Q16_ONE);
        q16_t kDH = (q16_t)fcDivS32By100((int32_t)dWireH * Q16_ONE);
        q16_t kTH = 0;
        q16_t yawLimit =
            (q16_t)((int64_t)s_fwPosCfg.posHdgPidsumLimit * Q16_ONE);
        q16_t yawOut;
        q16_t yawD = 0;
        q16_t yawBack;

        if (yawErrorCdeg > deadband) {
            yawErrorCdeg -= deadband;
        } else if (yawErrorCdeg < -deadband) {
            yawErrorCdeg += deadband;
        } else {
            yawErrorCdeg = 0;
        }
        if (pWireH > 0 && iWireH > 0) {
            int32_t ti = ((int32_t)pWireH << 16) / iWireH;
            int32_t td = ((int32_t)dWireH << 16) / pWireH;

            if (ti + td > 0) {
                kTH = (q16_t)fcDivS64U32(
                    (int64_t)2 * Q16_ONE * Q16_ONE, (uint32_t)(ti + td));
            }
        }
        /* The heading PID is kept in degrees so the 350 deg sum limit fits
         * Q16.16; the iNav centidegree ratios are preserved. */
        yawError =
            satQ16(fcDivS32By100((int32_t)(yawErrorCdeg * Q16_ONE)));
        if (s_yawHaveLast) {
            q16_t rawD = (q16_t)fcDivS64U32(
                ((int64_t)yawError - s_yawLastError) * Q16_ONE,
                (uint32_t)dtQ16);
            q16_t alphaD = pt1Alpha(2000L, dtUs);

            s_yawDFilter = pt1Apply(s_yawDFilter, rawD, alphaD);
            yawD = q16Mul(kDH, s_yawDFilter);
        }
        yawOut = satQ16((int64_t)q16Mul(yawError, kPH) + s_yawInteg + yawD);
        {
            q16_t clampedYaw = clampQ16(yawOut, -yawLimit, yawLimit);
            q16_t backYaw = satQ16((int64_t)clampedYaw - yawOut);

            if (backYaw != 0 && ((backYaw < 0) == (s_yawInteg < 0))) {
                backYaw = 0;
            }
            {
                int64_t oldInteg = s_yawInteg;
                int64_t newInteg = (int64_t)s_yawInteg +
                                   q16Mul(q16Mul(yawError, kIH), dtQ16) +
                                   q16Mul(q16Mul(backYaw, kTH), dtQ16);

                if (s_errorDecreasing &&
                    (newInteg < 0 ? -newInteg : newInteg) >=
                        (oldInteg < 0 ? -oldInteg : oldInteg)) {
                    newInteg = oldInteg;
                }
                s_yawInteg = satQ16(newInteg);
            }
            *yawRateDps = clampedYaw;
        }
        s_yawLastError = yawError;
        s_yawHaveLast = true;
    }

    s_lastError = error;
    s_haveLast = true;
}
