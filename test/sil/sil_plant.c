/*
 * T3 - minimal fixed-wing plant implementation.  Test-only; see sil_plant.h.
 */

#include "sil_plant.h"

#include <math.h>
#include <string.h>

#define SIL_PLANT_PI 3.14159265358979323846f
#define SIL_PLANT_GRAVITY_CMS2 981.0f
#define SIL_PLANT_CM_PER_E7_NUM 1111949266LL
#define SIL_PLANT_CM_PER_E7_DEN 1000000000LL
#define SIL_PLANT_STD_PRESSURE_PA 101325
#define SIL_PLANT_CM_PER_PA_NUM 1000
#define SIL_PLANT_CM_PER_PA_DEN 8324

#define BMP_UT 27898
#define BMP_AC1 408
#define BMP_AC2 (-72)
#define BMP_AC3 (-14383)
#define BMP_AC4 32741
#define BMP_AC5 32757
#define BMP_AC6 23153
#define BMP_B1 6190
#define BMP_B2 4
#define BMP_MB (-32768)
#define BMP_MC (-8711)
#define BMP_MD 2868

static int32_t clampI32(int32_t value, int32_t limit)
{
    if (value > limit) {
        return limit;
    }
    if (value < -limit) {
        return -limit;
    }
    return value;
}

static int32_t roundDiv(int64_t numerator, int64_t denominator)
{
    if (denominator <= 0) {
        return 0;
    }
    if (numerator >= 0) {
        return (int32_t)((numerator + denominator / 2) / denominator);
    }
    return (int32_t)(-((-numerator + denominator / 2) / denominator));
}

static int32_t e7ToCm(int32_t e7)
{
    return roundDiv((int64_t)e7 * SIL_PLANT_CM_PER_E7_DEN,
                    SIL_PLANT_CM_PER_E7_NUM);
}

static int32_t cmToE7(int32_t cm)
{
    return roundDiv((int64_t)cm * SIL_PLANT_CM_PER_E7_NUM,
                    SIL_PLANT_CM_PER_E7_DEN);
}

static int32_t bmpPressure(int32_t ut, int32_t up, int oss)
{
    int64_t x1;
    int64_t x2;
    int64_t x3;
    int64_t b3;
    int64_t b4;
    int64_t b5;
    int64_t b6;
    int64_t b7;
    int64_t pressure;

    x1 = ((int64_t)ut - BMP_AC6) * BMP_AC5 >> 15;
    x2 = ((int64_t)BMP_MC * 2048) / (x1 + BMP_MD);
    b5 = x1 + x2;
    b6 = b5 - 4000;
    x1 = ((int64_t)BMP_B2 * ((b6 * b6) >> 12)) >> 11;
    x2 = ((int64_t)BMP_AC2 * b6) >> 11;
    x3 = x1 + x2;
    b3 = (((((int64_t)BMP_AC1 * 4) + x3) * (1 << oss)) + 2) >> 2;
    x1 = ((int64_t)BMP_AC3 * b6) >> 13;
    x2 = ((int64_t)BMP_B1 * ((b6 * b6) >> 12)) >> 16;
    x3 = (x1 + x2 + 2) >> 2;
    b4 = ((int64_t)BMP_AC4 * (x3 + 32768)) >> 15;
    b7 = ((int64_t)up - b3) * (50000 >> oss);
    if (b7 >= 0x80000000LL) {
        pressure = (b7 / b4) * 2;
    } else if (b7 >= 0) {
        pressure = (b7 * 2) / b4;
    } else {
        pressure = -((-b7 * 2) / b4);
    }
    x1 = (pressure >> 8) * (pressure >> 8);
    x1 = (x1 * 3038) >> 16;
    x2 = (-7357 * pressure) >> 16;
    return (int32_t)(pressure + ((x1 + x2 + 3791) >> 4));
}

static int32_t solveRaw(int32_t targetPa)
{
    int64_t low = 8000000;
    int64_t high = 10000000;

    while (low < high) {
        int64_t mid = (low + high) / 2;

        if (bmpPressure(BMP_UT, (int32_t)(mid >> 6), 2) < targetPa) {
            low = mid + 1;
        } else {
            high = mid;
        }
    }
    return (int32_t)low;
}

static int32_t pressureForAltCm(int32_t altCm)
{
    int64_t delta = (int64_t)altCm * SIL_PLANT_CM_PER_PA_NUM /
                    SIL_PLANT_CM_PER_PA_DEN;

    return (int32_t)(SIL_PLANT_STD_PRESSURE_PA - delta);
}

void silPlantInit(silPlantState_t *plant, int32_t latE7, int32_t lonE7,
                  int32_t altMm)
{
    if (plant == NULL) {
        return;
    }
    memset(plant, 0, sizeof(*plant));
    plant->northF = (float)e7ToCm(latE7);
    plant->eastF = (float)e7ToCm(lonE7);
    plant->altF = (float)(altMm / 10);
    plant->airspeedF = (float)SIL_PLANT_SPEED_MIN_CMS;
    plant->northCm = (int32_t)lroundf(plant->northF);
    plant->eastCm = (int32_t)lroundf(plant->eastF);
    plant->altCm = (int32_t)lroundf(plant->altF);
    plant->airspeedCms = (int32_t)lroundf(plant->airspeedF);
    plant->speedCms = plant->airspeedCms;
}

void silPlantTrim(silPlantState_t *plant, int16_t throttlePermille)
{
    float targetAirspeed;

    if (plant == NULL) {
        return;
    }
    if (throttlePermille < 0) {
        throttlePermille = 0;
    } else if (throttlePermille > 1000) {
        throttlePermille = 1000;
    }
    targetAirspeed = (float)SIL_PLANT_SPEED_MIN_CMS +
                     (float)throttlePermille *
                         (float)(SIL_PLANT_SPEED_MAX_CMS -
                                 SIL_PLANT_SPEED_MIN_CMS) /
                         1000.0f;
    plant->airspeedF = targetAirspeed;
    plant->airspeedCms = (int32_t)lroundf(targetAirspeed);
    plant->speedCms = plant->airspeedCms;
    plant->forwardAccelCms2 = 0;
}

void silPlantStep(silPlantState_t *plant, int16_t rollSpCdeg,
                  int16_t pitchSpCdeg, int16_t throttlePermille,
                  uint32_t dtMs)
{
    float dtS;
    float rollRad;
    float pitchRad;
    float yawRad;
    float targetAirspeed;
    float previousAirspeed;
    float groundSpeed;
    float sinkCms = 0.0f;

    if (plant == NULL || dtMs == 0U) {
        return;
    }
    if (plant->onGround) {
        plant->altF = 0.0f;
        plant->altCm = 0;
        plant->airspeedF = 0.0f;
        plant->airspeedCms = 0;
        plant->speedCms = 0;
        plant->climbCms = 0;
        plant->rollRateCdegS = 0;
        plant->pitchRateCdegS = 0;
        plant->yawRateCdegS = 0;
        plant->forwardAccelCms2 = 0;
        return;
    }
    dtS = (float)dtMs / 1000.0f;
    if (throttlePermille < 0) {
        throttlePermille = 0;
    } else if (throttlePermille > 1000) {
        throttlePermille = 1000;
    }

    plant->rollF += ((float)rollSpCdeg - plant->rollF) * (float)dtMs /
                    (float)SIL_PLANT_ROLL_TAU_MS;
    if (plant->rollF > 4500.0f) {
        plant->rollF = 4500.0f;
    } else if (plant->rollF < -4500.0f) {
        plant->rollF = -4500.0f;
    }
    plant->pitchF += ((float)pitchSpCdeg - plant->pitchF) * (float)dtMs /
                     (float)SIL_PLANT_PITCH_TAU_MS;
    if (plant->pitchF > 3000.0f) {
        plant->pitchF = 3000.0f;
    } else if (plant->pitchF < -3000.0f) {
        plant->pitchF = -3000.0f;
    }

    targetAirspeed = (float)SIL_PLANT_SPEED_MIN_CMS +
                     (float)throttlePermille *
                         (float)(SIL_PLANT_SPEED_MAX_CMS -
                                 SIL_PLANT_SPEED_MIN_CMS) /
                         1000.0f;
    previousAirspeed = plant->airspeedF;
    plant->airspeedF += (targetAirspeed - plant->airspeedF) * (float)dtMs /
                        (float)SIL_PLANT_SPEED_TAU_MS;
    if (plant->airspeedF < (float)SIL_PLANT_SPEED_MIN_CMS) {
        plant->airspeedF = (float)SIL_PLANT_SPEED_MIN_CMS;
    } else if (plant->airspeedF > (float)SIL_PLANT_SPEED_MAX_CMS) {
        plant->airspeedF = (float)SIL_PLANT_SPEED_MAX_CMS;
    }
    plant->forwardAccelCms2 =
        (int32_t)((plant->airspeedF - previousAirspeed) / dtS);

    rollRad = plant->rollF * SIL_PLANT_PI / 18000.0f;
    pitchRad = plant->pitchF * SIL_PLANT_PI / 18000.0f;
    if (plant->airspeedF < 100.0f) {
        plant->airspeedF = 100.0f;
    }
    plant->yawRateCdegS = clampI32(
        (int32_t)lroundf(SIL_PLANT_GRAVITY_CMS2 * tanf(rollRad) /
                         plant->airspeedF * 18000.0f / SIL_PLANT_PI),
        SIL_PLANT_MAX_YAW_RATE_CDEG_S);
    plant->rollRateCdegS = (int32_t)lroundf(
        ((float)rollSpCdeg - plant->rollF) /
        (float)SIL_PLANT_ROLL_TAU_MS * 1000.0f);
    plant->pitchRateCdegS = (int32_t)lroundf(
        ((float)pitchSpCdeg - plant->pitchF) /
        (float)SIL_PLANT_PITCH_TAU_MS * 1000.0f);

    plant->yawF += (float)plant->yawRateCdegS * dtS;
    while (plant->yawF >= 36000.0f) {
        plant->yawF -= 36000.0f;
    }
    while (plant->yawF < 0.0f) {
        plant->yawF += 36000.0f;
    }

    if (plant->altF > 0.0f &&
        throttlePermille < SIL_PLANT_SINK_REF_PERMILLE) {
        sinkCms = (float)(SIL_PLANT_SINK_REF_PERMILLE - throttlePermille) *
                  (float)SIL_PLANT_IDLE_SINK_CMS /
                  (float)SIL_PLANT_SINK_REF_PERMILLE;
    }
    groundSpeed = plant->airspeedF * cosf(pitchRad);
    plant->climbCms = (int32_t)lroundf(plant->airspeedF * sinf(pitchRad) -
                                       sinkCms);
    yawRad = plant->yawF * SIL_PLANT_PI / 18000.0f;
    plant->northF += groundSpeed * cosf(yawRad) * dtS;
    plant->eastF += groundSpeed * sinf(yawRad) * dtS;
    plant->altF += (float)plant->climbCms * dtS;
    if (!plant->onGround && plant->altF <= 0.0f && plant->climbCms < 0) {
        plant->onGround = true;
        plant->altF = 0.0f;
        plant->airspeedF = 0.0f;
        plant->climbCms = 0;
        groundSpeed = 0.0f;
    }

    plant->rollCdeg = (int32_t)lroundf(plant->rollF);
    plant->pitchCdeg = (int32_t)lroundf(plant->pitchF);
    plant->yawCdeg = (int32_t)lroundf(plant->yawF);
    plant->northCm = (int32_t)lroundf(plant->northF);
    plant->eastCm = (int32_t)lroundf(plant->eastF);
    plant->altCm = (int32_t)lroundf(plant->altF);
    plant->airspeedCms = (int32_t)lroundf(plant->airspeedF);
    plant->speedCms = (int32_t)lroundf(groundSpeed);
}

void silPlantFillImu(const silPlantState_t *plant, uint32_t nowMs,
                     silImuRow_t *row)
{
    float roll;
    float pitch;
    float rollRateDps;
    float pitchRateDps;
    float yawRateDps;
    float gx;
    float gy;
    float gz;

    if (plant == NULL || row == NULL) {
        return;
    }
    row->timeMs = nowMs;
    row->i2cPresent = true;
    row->truthRollCdeg = plant->rollCdeg;
    row->truthPitchCdeg = plant->pitchCdeg;

    roll = (float)plant->rollCdeg * SIL_PLANT_PI / 18000.0f;
    pitch = (float)plant->pitchCdeg * SIL_PLANT_PI / 18000.0f;
    rollRateDps = (float)plant->rollRateCdegS / 100.0f;
    pitchRateDps = (float)plant->pitchRateCdegS / 100.0f;
    yawRateDps = (float)plant->yawRateCdegS / 100.0f;

    gx = rollRateDps - yawRateDps * sinf(pitch);
    gy = pitchRateDps * cosf(roll) +
         yawRateDps * sinf(roll) * cosf(pitch);
    gz = -pitchRateDps * sinf(roll) +
         yawRateDps * cosf(roll) * cosf(pitch);

    row->gx = (int16_t)lroundf(gx * (float)SIL_PLANT_GYRO_COUNTS_PER_DPS);
    row->gy = (int16_t)lroundf(gy * (float)SIL_PLANT_GYRO_COUNTS_PER_DPS);
    row->gz = (int16_t)lroundf(gz * (float)SIL_PLANT_GYRO_COUNTS_PER_DPS);

    row->ax = (int16_t)lroundf(
        -sinf(pitch) * (float)SIL_PLANT_ACCEL_COUNTS_PER_G +
        (float)plant->forwardAccelCms2 *
            (float)SIL_PLANT_ACCEL_COUNTS_PER_G / SIL_PLANT_GRAVITY_CMS2);
    row->ay = (int16_t)lroundf(sinf(roll) * cosf(pitch) *
                               (float)SIL_PLANT_ACCEL_COUNTS_PER_G);
    row->az = (int16_t)lroundf(cosf(roll) * cosf(pitch) *
                               (float)SIL_PLANT_ACCEL_COUNTS_PER_G);
}

void silPlantFillBaro(const silPlantState_t *plant, uint32_t nowMs,
                      silImuRow_t *row)
{
    if (plant == NULL || row == NULL) {
        return;
    }
    row->timeMs = nowMs;
    row->hasBaro = true;
    row->baroUt = BMP_UT;
    row->baroRaw24 = solveRaw(pressureForAltCm(plant->altCm));
    row->baroTruthAltCm = plant->altCm;
}

void silPlantFillGnss(const silPlantState_t *plant, uint32_t nowMs,
                      silGnssRow_t *row)
{
    if (plant == NULL || row == NULL) {
        return;
    }
    memset(row, 0, sizeof(*row));
    row->timeMs = nowMs;
    row->latE7 = cmToE7(plant->northCm);
    row->lonE7 = cmToE7(plant->eastCm);
    row->altMm = plant->altCm * 10;
    row->speedCms = plant->speedCms;
    row->courseCdeg = plant->yawCdeg;
}
