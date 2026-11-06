#include "nav/fw_emergency.h"

#include <stddef.h>

#define FW_LAND_SENSITIVITY_DIV 5

static int32_t absI32(int32_t value)
{
    return value < 0 ? -value : value;
}

void fwLandingDetectorReset(fwLandingDetector_t *det)
{
    if (det == NULL) {
        return;
    }
    det->fixAxisCheck = false;
    det->timerStartMs = 0U;
    det->rollDatumDdeg = 0;
    det->pitchDatumDdeg = 0;
}

bool fwLandingDetectorUpdate(fwLandingDetector_t *det,
                             const fwLandingDetectorInput_t *in)
{
    bool startCondition;
    bool velCondition;
    bool gyroCondition;
    int32_t sensitivity;

    if (det == NULL || in == NULL) {
        return false;
    }

    startCondition = in->controlLand || in->controlEmerg ||
                     in->failsafeMode || in->navFwAutoland ||
                     (!in->navigationControllingThrottle &&
                      in->throttleStickLow);
    if (!startCondition || in->reset) {
        det->fixAxisCheck = false;
        return false;
    }

    sensitivity = (int32_t)in->detectSensitivity;
    if (sensitivity <= 0) {
        sensitivity = 1;
    } else if (sensitivity > 15) {
        sensitivity = 15;
    }

    /*
     * iNav: sensitivity = land_detect_sensitivity / 5.0;
     *   |vel.z| < 50 * sensitivity, velXY < 100 * sensitivity,
     *   averageAbsGyroRates() < 2 * sensitivity.
     * Multiply through by 5 to keep the comparison in integers.
     */
    velCondition =
        (absI32(in->velDownCms) * FW_LAND_SENSITIVITY_DIV <
         50 * sensitivity) &&
        ((in->velXyCms < 0 ? 0 : in->velXyCms) * FW_LAND_SENSITIVITY_DIV <
         100 * sensitivity);
    gyroCondition =
        absI32(in->gyroRateDps) * FW_LAND_SENSITIVITY_DIV <
        2 * sensitivity;

    if (velCondition && gyroCondition) {
        if (!det->fixAxisCheck) {
            det->rollDatumDdeg = (int16_t)in->rollDdeg;
            det->pitchDatumDdeg = (int16_t)in->pitchDdeg;
            det->fixAxisCheck = true;
            det->timerStartMs = in->nowMs;
        } else {
            int32_t angleLimit = sensitivity;
            bool isRollAxisStatic =
                absI32((int32_t)det->rollDatumDdeg - in->rollDdeg) <
                angleLimit;
            bool isPitchAxisStatic =
                absI32((int32_t)det->pitchDatumDdeg - in->pitchDdeg) <
                angleLimit;

            if (isRollAxisStatic && isPitchAxisStatic) {
                uint32_t safetyTime = in->altVelInvalid ? 5000U : 1000U;
                uint32_t safetyTimeDelay =
                    safetyTime + (uint32_t)in->autoDisarmDelayMs;

                return (uint32_t)(in->nowMs - det->timerStartMs) >
                       safetyTimeDelay;
            }
            det->fixAxisCheck = false;
        }
    }
    return false;
}
