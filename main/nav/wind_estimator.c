#include "nav/wind_estimator.h"

#include <stddef.h>

static int32_t normalizeHeading(int32_t cdeg)
{
    cdeg %= 36000;
    if (cdeg < 0) {
        cdeg += 36000;
    }
    return cdeg;
}

void windEstimatorInputsFromFix(const gnssFix_t *fix,
                                const attitudeSnapshot_t *attitude,
                                windEstimatorInputs_t *out)
{
    if (out == NULL) {
        return;
    }

    out->velNE[0] = 0;
    out->velNE[1] = 0;
    out->velD = 0;
    out->validVelNE = false;
    out->validVelD = false;
    out->fuselage[0] = 0;
    out->fuselage[1] = 0;
    out->fuselage[2] = 0;

    if (fix != NULL) {
        if (fix->validVelNE) {
            out->velNE[0] = (q16_t)((int64_t)fix->velNE_cms[0] * Q16_ONE);
            out->velNE[1] = (q16_t)((int64_t)fix->velNE_cms[1] * Q16_ONE);
            out->validVelNE = true;
        } else if (fix->valid) {
            /*
             * Same projection as N3 velocityFromFix(), but in cm/s because
             * the estimator consumes gpsSol.velNED[] units.
             */
            int64_t speedCms = fix->speedCms > 0 ? (int64_t)fix->speedCms : 0;
            q15_t sinCourse;
            q15_t cosCourse;

            radSinCos(cdegToRad(normalizeHeading(fix->courseCdeg)),
                      &sinCourse, &cosCourse);
            out->velNE[0] =
                q16MulQ15((q16_t)(speedCms * Q16_ONE), cosCourse);
            out->velNE[1] =
                q16MulQ15((q16_t)(speedCms * Q16_ONE), sinCourse);
            out->validVelNE = true;
        }

        if (fix->validVelD) {
            out->velD = (q16_t)((int64_t)fix->velD_cms * Q16_ONE);
            out->validVelD = true;
        }
    }

    if (attitude != NULL && attitude->valid) {
        q15_t sinYaw;
        q15_t cosYaw;

        radSinCos(cdegToRad(normalizeHeading(attitude->yawCentideg)),
                  &sinYaw, &cosYaw);
        out->fuselage[0] = q16MulQ15(Q16_ONE, cosYaw);
        out->fuselage[1] = q16MulQ15(Q16_ONE, sinYaw);
        out->fuselage[2] = 0;
    }
}
