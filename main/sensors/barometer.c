/*
 * Barometer service.  See barometer.h for the iNav ownership and deviations.
 */
#include "barometer.h"

#include <math.h>
#include <stddef.h>

#include "config/param.h"
#include "math/div64.h"
#include "platform.h"

extern bool paramGet(const char *name, int32_t *value)
    __attribute__((weak));

typedef enum {
    BARO_CALIBRATION_IDLE = 0,
    BARO_CALIBRATION_IN_PROGRESS,
    BARO_CALIBRATION_DONE
} baroCalibrationState_t;

/* High-frequency pressure/altitude state is integer; only the low-frequency
 * calibration statistics below retain float/powf support. */
static int32_t s_pressurePa;
static bool s_healthy;
static uint32_t s_sampleTimeMs;

static baroCalibrationState_t s_calibrationState;
static uint32_t s_calibrationStartMs;
static uint32_t s_calibrationSamples;
static float s_calibrationPressureSum;
static float s_calibrationMean;
static float s_calibrationM2;
static float s_calibrationStdDevLimitPa;

/* iNav baroGroundPressure / baroGroundAltitude, sensors/barometer.c:67-69. */
static int32_t s_groundPressurePa = 101325; /* BARO_STANDARD_PRESSURE_PA */
static int32_t s_groundAltitudeCm;
static int32_t s_altitudeCm;

/*
 * pressureToAltitudeCm() table: altitude in cm at
 * pressure = 30000 + index*250 Pa, using the same
 * 4433000*(1-(p/101325)^0.190295) reference as the old powf path.
 * Linear interpolation keeps the error below 5 cm (10 Hz use).
 */
#define BARO_ALT_TABLE_MIN_PA   30000
#define BARO_ALT_TABLE_STEP_PA  250
#define BARO_ALT_TABLE_COUNT    321

static const int32_t s_baroAltTableCm[BARO_ALT_TABLE_COUNT] = {
    916515, 910958, 905437, 899953, 894505, 889092, 883714, 878371,
    873062, 867786, 862543, 857333, 852155, 847008, 841893, 836809,
    831754, 826730, 821736, 816771, 811834, 806927, 802047, 797195,
    792370, 787572, 782802, 778057, 773339, 768646, 763979, 759337,
    754719, 750127, 745558, 741013, 736493, 731995, 727521, 723069,
    718640, 714234, 709849, 705487, 701146, 696826, 692528, 688251,
    683994, 679757, 675541, 671345, 667169, 663012, 658875, 654757,
    650658, 646578, 642516, 638473, 634448, 630442, 626453, 622482,
    618528, 614592, 610672, 606770, 602885, 599017, 595165, 591329,
    587509, 583706, 579919, 576147, 572391, 568651, 564925, 561215,
    557521, 553841, 550175, 546525, 542889, 539267, 535660, 532067,
    528488, 524922, 521371, 517833, 514309, 510798, 507301, 503816,
    500345, 496887, 493442, 490009, 486589, 483182, 479787, 476405,
    473035, 469677, 466331, 462997, 459674, 456364, 453065, 449778,
    446503, 443239, 439986, 436744, 433514, 430294, 427086, 423888,
    420702, 417526, 414360, 411205, 408061, 404927, 401804, 398691,
    395588, 392495, 389412, 386339, 383276, 380223, 377179, 374145,
    371121, 368107, 365102, 362106, 359119, 356142, 353175, 350216,
    347266, 344326, 341394, 338472, 335558, 332653, 329756, 326869,
    323990, 321119, 318257, 315404, 312559, 309722, 306893, 304073,
    301261, 298457, 295661, 292873, 290093, 287321, 284557, 281801,
    279052, 276311, 273578, 270853, 268135, 265424, 262721, 260026,
    257337, 254657, 251983, 249317, 246658, 244006, 241361, 238723,
    236093, 233469, 230852, 228243, 225640, 223044, 220454, 217872,
    215296, 212727, 210165, 207609, 205059, 202516, 199980, 197450,
    194927, 192410, 189899, 187395, 184896, 182405, 179919, 177439,
    174966, 172498, 170037, 167582, 165133, 162689, 160252, 157821,
    155395, 152975, 150561, 148153, 145751, 143354, 140963, 138578,
    136198, 133824, 131456, 129092, 126735, 124383, 122036, 119695,
    117359, 115029, 112704, 110384, 108070, 105761, 103457, 101158,
    98864, 96576, 94292, 92014, 89741, 87473, 85210, 82952,
    80699, 78451, 76207, 73969, 71736, 69507, 67283, 65065,
    62850, 60641, 58436, 56236, 54041, 51851, 49665, 47484,
    45307, 43135, 40967, 38804, 36646, 34492, 32342, 30197,
    28057, 25921, 23789, 21662, 19539, 17420, 15305, 13195,
    11090, 8988, 6891, 4798, 2709, 624, -1455, -3532,
    -5604, -7672, -9736, -11796, -13852, -15904, -17952, -19996,
    -22036, -24072, -26104, -28132, -30156, -32176, -34192, -36205,
    -38214, -40218, -42219, -44217, -46210, -48200, -50186, -52168,
    -54146, -56121, -58092, -60059, -62023, -63983, -65939, -67892,
    -69842,
};

static int32_t pressureToAltitudeCm(int32_t pressurePa)
{
    int32_t p = pressurePa;

    if (p <= BARO_ALT_TABLE_MIN_PA) {
        return s_baroAltTableCm[0];
    }
    if (p >= BARO_ALT_TABLE_MIN_PA +
                 (BARO_ALT_TABLE_COUNT - 1) * BARO_ALT_TABLE_STEP_PA) {
        return s_baroAltTableCm[BARO_ALT_TABLE_COUNT - 1];
    }
    {
        int32_t offset = p - BARO_ALT_TABLE_MIN_PA;
        /* offset >= 0 and < 320*250; exact constant-reciprocal /250. */
        int32_t index = fcDivS32By250(offset);
        int32_t rem = offset - index * BARO_ALT_TABLE_STEP_PA;
        int32_t delta =
            s_baroAltTableCm[index + 1] - s_baroAltTableCm[index];

        /* delta*rem fits int32; truncation matches the previous /250. */
        return s_baroAltTableCm[index] +
               fcDivS32By250(delta * rem);
    }
}

void baroUpdate(const baroSample_t *sample)
{
    if (sample == NULL || sample->pressurePa <= 0) {
        return;
    }

    s_pressurePa = sample->pressurePa;
    s_sampleTimeMs = sample->timestampMs;
    s_healthy = true;
}

void baroStartCalibration(void)
{
    int32_t toleranceCm = 150;

    if (paramGet != NULL) {
        (void)paramGet("baro_cal_tolerance", &toleranceCm);
    }
    s_calibrationStdDevLimitPa =
        BARO_STANDARD_PRESSURE_PA -
        powf(1.0f - ((float)toleranceCm / BARO_ALTITUDE_SCALE_CM),
             5.254999f) *
            BARO_STANDARD_PRESSURE_PA;
    s_calibrationState = BARO_CALIBRATION_IN_PROGRESS;
    s_calibrationStartMs = 0U;
    s_calibrationSamples = 0U;
    s_calibrationPressureSum = 0.0f;
    s_calibrationMean = 0.0f;
    s_calibrationM2 = 0.0f;
    s_altitudeCm = 0;
}

bool baroIsCalibrationComplete(void)
{
    return s_calibrationState == BARO_CALIBRATION_DONE;
}

int32_t baroCalculateAltitude(void)
{
    if (!s_healthy) {
        return s_altitudeCm;
    }

    switch (s_calibrationState) {
    case BARO_CALIBRATION_IN_PROGRESS: {
        uint32_t nowMs = platformMillis();

        /* iNav zeroCalibrationAddValueS() starts the window on the first
         * sample so acquisition latency is not counted. */
        if (s_calibrationSamples == 0U && s_calibrationStartMs == 0U) {
            s_calibrationStartMs = nowMs;
        }
        {
            float pressurePa = (float)s_pressurePa;

            s_calibrationPressureSum += pressurePa;
            {
                float delta = pressurePa - s_calibrationMean;

                s_calibrationMean +=
                    delta / (float)(s_calibrationSamples + 1U);
                s_calibrationM2 +=
                    delta * (pressurePa - s_calibrationMean);
            }
        }
        s_calibrationSamples++;

        if ((uint32_t)(nowMs - s_calibrationStartMs) >
            BARO_CALIBRATION_WINDOW_MS) {
            float variance = s_calibrationSamples > 1U
                                 ? s_calibrationM2 /
                                       (float)(s_calibrationSamples - 1U)
                                 : 0.0f;

            if (sqrtf(variance) > s_calibrationStdDevLimitPa) {
                s_calibrationStartMs = nowMs;
                s_calibrationSamples = 0U;
                s_calibrationPressureSum = 0.0f;
                s_calibrationMean = 0.0f;
                s_calibrationM2 = 0.0f;
            } else {
                /* Low-frequency calibration completion: truncate the mean
                 * to integer Pa for the integer altitude path. */
                s_groundPressurePa = (int32_t)(
                    s_calibrationPressureSum / (float)s_calibrationSamples);
                s_groundAltitudeCm = pressureToAltitudeCm(s_groundPressurePa);
                s_calibrationState = BARO_CALIBRATION_DONE;
                s_altitudeCm = 0;
            }
        } else {
            /* iNav keeps baro.BaroAlt at zero while calibrating. */
            s_altitudeCm = 0;
        }
        break;
    }

    case BARO_CALIBRATION_DONE:
        /* iNav baroCalculateAltitude(): ground-relative, positive up. */
        s_altitudeCm = pressureToAltitudeCm(s_pressurePa) - s_groundAltitudeCm;
        break;

    case BARO_CALIBRATION_IDLE:
    default:
        s_altitudeCm = 0;
        break;
    }

    return s_altitudeCm;
}

int32_t baroGetLatestAltitude(void)
{
    return s_altitudeCm;
}

uint32_t baroGetLatestSampleTimeMs(void)
{
    return s_sampleTimeMs;
}

bool baroIsHealthy(void)
{
    return s_healthy;
}
