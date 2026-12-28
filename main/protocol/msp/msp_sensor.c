/*
 * MSP Airspeed Sensor Implementation
 *
 * Read airspeed data from MSP protocol airspeed sensor.
 * Command: MSP2_SENSOR_AIRSPEED (0x1F06)
 */

#include "msp_sensor.h"
#include "msp_protocol.h"
#include "fc/hil.h"
#include "platform.h"
#include <limits.h>
#include <stdio.h>
#include <string.h>

#include "math/div64.h"
#include "math/fixed.h"

#define PITOT_CALIBRATION_WINDOW_MS   4000      /* iNav CALIBRATING_PITOT_TIME_MS */
/*
 * iNav's calibrated pitot standard-deviation limit is
 * 101325 * 0.00001 Pa = 1.01325 Pa = 4053/4 mPa.  Calibration compares
 * squared variance scaled by 16 so the limit stays integral.
 */
#define PITOT_CALIBRATION_STDDEV_QUARTER_MPA 4053LL
#define PITOT_STREAM_TIMEOUT_MS       500       /* iNav MSP_PITOT_TIMEOUT_MS */

/* Navigation sources are weak: targets that do not link the GNSS pipeline
 * still compile msp_sensor.c and reject the GPS command explicitly. */
__attribute__((weak)) bool gpsMspProcessMessage(const uint8_t *payload,
                                                size_t len);
__attribute__((weak)) void mspRangefinderReceiveNewData(uint8_t *bufferPtr);

/*
 * iNav pitotmeter.c:73-74 defaults pitot_lpf_milli_hz to 350 and
 * pitotmeter.c:213 initialises the PT1 with pitot_lpf_milli_hz / 1000.0f Hz.
 * filter.c:45-48 turns the cutoff into RC = 1 / (2 * pi * f_cut).
 */
/* RC = 1/(2*pi*0.35 s) expressed in Q16 milliseconds (audit section 5.3). */
#define PITOT_LPF_RC_MS_Q16           29801081L

typedef struct {
    int32_t diffPressureMpa;
    int16_t temperatureCentiC;
    bool valid;
    uint32_t lastUpdateMs;
    uint32_t initMs;
    uint32_t framesAccepted;
    uint32_t framesRejected;
    bool calibrated;
    bool calibrating;
    uint32_t calibrationStartMs;
    uint32_t calibrationSamples;
    int64_t calibrationSumMpa;
    uint64_t calibrationSumSqMpa;
    int32_t pressureZeroMpa;
    int32_t lpfStateMpa;
    uint32_t lpfLastMs;
    uint32_t lpfDtMsCached;
    q16_t lpfAlphaQ16;
    bool lpfAlphaValid;
} mspSensorData_t;

static mspSensorData_t s_sensorData;

/*
 * iNav pitotmeter.c:241-242,284-285: while HITL_AIRSPEED is set the simulator
 * airspeed replaces the sensor estimate.  It is kept apart from the UART frame
 * fields so a simulator sample is never mistaken for a physical frame and a
 * UART frame accepted during HIL stays masked.
 */
typedef struct {
    bool have;
    uint32_t timestampMs;
    int32_t diffPressureMpa;
} mspHilAirspeed_t;

static mspHilAirspeed_t s_hilAirspeed;

static struct {
    uint8_t state;
    uint8_t header[5];
    uint8_t headerLen;
    uint8_t payload[MSP_PORT_INBUF_SIZE];
    uint16_t payloadLen;
    uint8_t crc;
    uint16_t cmd;
    uint16_t size;
} s_lpParser;

/*
 * IEEE-754 binary32 differential pressure (Pa) -> integer millipascal with C
 * truncation toward zero and no FP instructions.  A normal significand * 1000
 * is below 2^34, so the conversion shifts one uint64_t; zero/subnormals
 * truncate to 0, and exponent 0xFF saturates to INT32_MAX/INT32_MIN by sign.
 */
static int32_t pressurePaBitsToMpa(uint32_t bits)
{
    uint32_t exponent = (bits >> 23) & 0xFFu;
    uint32_t mantissa = bits & 0x7FFFFFu;
    bool negative = (bits >> 31) != 0u;
    uint64_t magnitude;
    int32_t shift;

    if (exponent == 0u) {
        return 0;
    }
    if (exponent == 0xFFu) {
        return negative ? INT32_MIN : INT32_MAX;
    }

    magnitude = (uint64_t)((1u << 23) | mantissa) * 1000u;
    shift = 150 - (int32_t)exponent;
    if (shift <= 0) {
        int32_t left = -shift;
        uint64_t limit = negative ? 2147483648ULL : (uint64_t)INT32_MAX;

        if (left >= 64 || magnitude > (limit >> left)) {
            return negative ? INT32_MIN : INT32_MAX;
        }
        magnitude <<= left;
    } else if (shift >= 64) {
        magnitude = 0u;
    } else {
        magnitude >>= shift;
    }

    if (negative) {
        if (magnitude >= 2147483648ULL) {
            return INT32_MIN;
        }
        return (int32_t)(0u - (uint32_t)magnitude);
    }
    if (magnitude > (uint64_t)INT32_MAX) {
        return INT32_MAX;
    }
    return (int32_t)magnitude;
}

static bool calibrationVarianceWithinLimit(uint32_t samples,
                                           int64_t sumMpa,
                                           uint64_t sumSqMpa)
{
    uint64_t n = samples;
    uint64_t nSumSq;
    uint64_t sumMagnitude;
    uint64_t sumSquared;
    uint64_t numerator;
    uint64_t denominator;
    const uint64_t thresholdSquared =
        (uint64_t)PITOT_CALIBRATION_STDDEV_QUARTER_MPA *
        (uint64_t)PITOT_CALIBRATION_STDDEV_QUARTER_MPA;

    if (samples <= 1u) {
        return true;
    }
    if (sumSqMpa > UINT64_MAX / n) {
        return false;
    }
    nSumSq = n * sumSqMpa;
    sumMagnitude = sumMpa < 0
                       ? (uint64_t)(-(sumMpa + 1)) + 1u
                       : (uint64_t)sumMpa;
    if (sumMagnitude > 0xFFFFFFFFULL) {
        return false;
    }
    sumSquared = sumMagnitude * sumMagnitude;
    numerator = nSumSq > sumSquared ? nSumSq - sumSquared : 0u;
    if (numerator > UINT64_MAX / 16u) {
        return false;
    }
    numerator *= 16u;
    denominator = n * (n - 1u);
    if (denominator > UINT64_MAX / thresholdSquared) {
        return false;
    }
    denominator *= thresholdSquared;
    return numerator <= denominator;
}

static void updateZeroCalibration(int32_t diffPressureMpa, uint32_t nowMs) {
    if (s_sensorData.calibrated) {
        return;
    }

    if (!s_sensorData.calibrating) {
        s_sensorData.calibrating = true;
        s_sensorData.calibrationStartMs = 0U;
        s_sensorData.calibrationSamples = 0;
        s_sensorData.calibrationSumMpa = 0;
        s_sensorData.calibrationSumSqMpa = 0u;
    }
    if (s_sensorData.calibrationSamples == 0U &&
        s_sensorData.calibrationStartMs == 0U) {
        s_sensorData.calibrationStartMs = nowMs;
    }

    s_sensorData.calibrationSamples++;
    s_sensorData.calibrationSumMpa += diffPressureMpa;
    {
        int64_t sample = diffPressureMpa;
        uint64_t sampleSq = (uint64_t)(sample * sample);

        if (s_sensorData.calibrationSumSqMpa > UINT64_MAX - sampleSq) {
            s_sensorData.calibrationSumSqMpa = UINT64_MAX;
        } else {
            s_sensorData.calibrationSumSqMpa += sampleSq;
        }
    }

    if ((uint32_t)(nowMs - s_sensorData.calibrationStartMs) <= PITOT_CALIBRATION_WINDOW_MS) {
        return;
    }

    if (!calibrationVarianceWithinLimit(s_sensorData.calibrationSamples,
                                        s_sensorData.calibrationSumMpa,
                                        s_sensorData.calibrationSumSqMpa)) {
        s_sensorData.calibrationStartMs = nowMs;
        s_sensorData.calibrationSamples = 0;
        s_sensorData.calibrationSumMpa = 0;
        s_sensorData.calibrationSumSqMpa = 0u;
    } else {
        /* Mean mPa with C truncation, using the bounded 64/32 helper. */
        s_sensorData.pressureZeroMpa =
            (int32_t)fcDivS64U32(s_sensorData.calibrationSumMpa,
                                 s_sensorData.calibrationSamples);
        s_sensorData.calibrated = true;
        s_sensorData.calibrating = false;
        /*
         * iNav pitotmeter.c:253-271 keeps the raw pressure during zero
         * calibration and only filters it once calibration is complete.  The
         * filter state starts at 0 (pt1FilterInit, filter.c:64-69) and this
         * timestamp keeps the first post-calibration dt from spanning the
         * whole calibration window.
         */
        s_sensorData.lpfStateMpa = 0;
        s_sensorData.lpfLastMs = nowMs;
        s_sensorData.lpfAlphaValid = false;
    }
}

bool mspSensorInit(void) {
    memset(&s_sensorData, 0, sizeof(s_sensorData));
    memset(&s_hilAirspeed, 0, sizeof(s_hilAirspeed));
    s_sensorData.initMs = platformMillis();
    s_sensorData.calibrating = true;
    return true;
}

static bool hilAirspeedFresh(void) {
    if (!hilIsActive()) {
        s_hilAirspeed.have = false;
        return false;
    }
    return s_hilAirspeed.have &&
           (uint32_t)(platformMillis() - s_hilAirspeed.timestampMs) <=
               HIL_SAMPLE_TIMEOUT_MS;
}

bool mspSensorHilAirspeedFresh(void)
{
    return hilAirspeedFresh();
}

static void acceptAirspeed(const uint8_t *payload, uint16_t size)
{
    if (size < sizeof(mspSensorAirspeedMessage_t)) {
        s_sensorData.framesRejected++;
        return;
    }

    mspSensorAirspeedMessage_t message;
    memcpy(&message, payload, sizeof(message));

    uint32_t nowMs = platformMillis();
    uint32_t pressureBits;

    /* Decode the 4 wire bytes as IEEE-754 bits; no FP arithmetic on ingest. */
    memcpy(&pressureBits, &message.diffPressurePa, sizeof(pressureBits));
    s_sensorData.diffPressureMpa = pressurePaBitsToMpa(pressureBits);
    s_sensorData.temperatureCentiC = message.temperature;
    s_sensorData.lastUpdateMs = nowMs;
    s_sensorData.valid = true;
    s_sensorData.framesAccepted++;

    updateZeroCalibration(s_sensorData.diffPressureMpa, nowMs);
}

void mspSensorFeedByte(uint8_t byte)
{
    switch (s_lpParser.state) {
    case 0:
        if (byte == '$') {
            s_lpParser.state = 1;
        }
        break;
    case 1:
        s_lpParser.state = byte == 'X' ? 2 : (byte == '$' ? 1 : 0);
        break;
    case 2:
        if (byte == '<') {
            s_lpParser.headerLen = 0;
            s_lpParser.crc = 0;
            s_lpParser.state = 3;
        } else {
            s_lpParser.state = byte == '$' ? 1 : 0;
        }
        break;
    case 3:
        s_lpParser.header[s_lpParser.headerLen++] = byte;
        s_lpParser.crc = mspCrc8DvbS2(s_lpParser.crc, &byte, 1);
        if (s_lpParser.headerLen == 5) {
            s_lpParser.cmd = (uint16_t)(s_lpParser.header[1] |
                                        ((uint16_t)s_lpParser.header[2] << 8));
            s_lpParser.size = (uint16_t)(s_lpParser.header[3] |
                                         ((uint16_t)s_lpParser.header[4] << 8));
            if (s_lpParser.size > MSP_PORT_INBUF_SIZE) {
                s_lpParser.state = 0;
            } else if (s_lpParser.size == 0) {
                s_lpParser.state = 5;
            } else {
                s_lpParser.payloadLen = 0;
                s_lpParser.state = 4;
            }
        }
        break;
    case 4:
        s_lpParser.payload[s_lpParser.payloadLen++] = byte;
        s_lpParser.crc = mspCrc8DvbS2(s_lpParser.crc, &byte, 1);
        if (s_lpParser.payloadLen == s_lpParser.size) {
            s_lpParser.state = 5;
        }
        break;
    case 5:
        if (byte == s_lpParser.crc) {
            if (s_lpParser.cmd == MSP2_SENSOR_AIRSPEED) {
                acceptAirspeed(s_lpParser.payload, s_lpParser.size);
            } else {
                s_sensorData.framesRejected++;
            }
        }
        s_lpParser.state = 0;
        break;
    default:
        s_lpParser.state = 0;
        break;
    }
}

bool mspSensorProcessPacket(const mspPacket_t *packet) {
    if (packet == NULL) {
        s_sensorData.framesRejected++;
        return false;
    }
    /* iNav only emits sensor data as MSPv2 native frames: the observed sensor
     * stream is '$X<' with CRC8-DVB-S2 (main/protocol/msp/AGENTS.md) and iNav
     * dispatches 16-bit sensor ids from the v2 command space
     * (fc_msp.c:4035-4037).  A v1 frame cannot carry 0x1F06 (8-bit command),
     * so refuse anything that is not a native v2 frame instead of aliasing a
     * misparsed v1 command onto the airspeed id. */
    if (packet->version != 2) {
        s_sensorData.framesRejected++;
        return false;
    }

    if (packet->cmd == MSP2_SENSOR_RANGEFINDER) {
        if (mspRangefinderReceiveNewData != NULL &&
            packet->dataSize == sizeof(mspSensorRangefinderDataMessage_t)) {
            mspRangefinderReceiveNewData((uint8_t *)packet->payload);
            return true;
        }
        s_sensorData.framesRejected++;
        return false;
    }

    if (packet->cmd == MSP2_SENSOR_GPS) {
        if (gpsMspProcessMessage != NULL &&
            gpsMspProcessMessage(packet->payload, packet->dataSize)) {
            return true;
        }
        s_sensorData.framesRejected++;
        return false;
    }

    if (packet->cmd == MSP2_SENSOR_AIRSPEED) {
        acceptAirspeed(packet->payload, packet->dataSize);
        return true;
    }

    s_sensorData.framesRejected++;
    return false;
}

void mspSensorProcess(void) {
    if (mspGetState() != MSP_STATE_COMMAND_RECEIVED) {
        return;
    }

    (void)mspSensorProcessPacket(mspGetPacket());
    mspPacketReset();
}

int32_t mspSensorGetDiffPressureMpa(void) {
    /*
     * iNav pitotmeter.c:241-242,253-271,284-285: the simulator airspeed
     * overrides the estimate, the raw pressure is exposed while zero
     * calibration is incomplete, and the PT1-filtered pressure is used after
     * calibration completes.
     */
    if (hilAirspeedFresh()) {
        return s_hilAirspeed.diffPressureMpa;
    }
    if (!s_sensorData.calibrated) {
        return s_sensorData.diffPressureMpa;
    }
    return s_sensorData.lpfStateMpa;
}

float mspSensorGetDiffPressure(void) {
    /* Cold float boundary for tests/OSD/CLI; the hot bridge uses the mPa
     * accessor above. */
    return (float)mspSensorGetDiffPressureMpa() * 0.001f;
}

void mspSensorUpdate(void) {
    if (!s_sensorData.calibrated) {
        return;
    }

    uint32_t nowMs = platformMillis();
    uint32_t elapsedMs = (uint32_t)(nowMs - s_sensorData.lpfLastMs);
    if (elapsedMs == 0u) {
        return;
    }
    s_sensorData.lpfLastMs = nowMs;

    if (elapsedMs > 60000U) {
        elapsedMs = 60000U;
    }
    if (!s_sensorData.lpfAlphaValid ||
        elapsedMs != s_sensorData.lpfDtMsCached) {
        int32_t dtQ16 = (int32_t)elapsedMs * (int32_t)Q16_ONE;

        /* alpha = dt/(RC+dt) in Q16; denominator <= 60000*65536+29801081
         * < 2^32 and the numerator is scaled by Q16_ONE. */
        s_sensorData.lpfAlphaQ16 = (q16_t)fcDivS64U32(
            (int64_t)dtQ16 * Q16_ONE,
            (uint32_t)(dtQ16 + PITOT_LPF_RC_MS_Q16));
        s_sensorData.lpfDtMsCached = elapsedMs;
        s_sensorData.lpfAlphaValid = true;
    }
    /* iNav common/filter.c:86-91 pt1FilterApply3, integer Q16 form. */
    s_sensorData.lpfStateMpa +=
        (int32_t)(((int64_t)s_sensorData.lpfAlphaQ16 *
                   (s_sensorData.diffPressureMpa -
                    s_sensorData.lpfStateMpa)) >> 16);
}

int16_t mspSensorGetTemperature(void) {
    return s_sensorData.temperatureCentiC;
}

bool mspSensorIsValid(void) {
    if (hilAirspeedFresh()) {
        return true;
    }
    if (!s_sensorData.valid) {
        return false;
    }
    return (uint32_t)(platformMillis() - s_sensorData.lastUpdateMs) <= PITOT_STREAM_TIMEOUT_MS;
}

bool mspSensorIsCalibrated(void) {
    if (hilAirspeedFresh()) {
        return true;
    }
    return s_sensorData.calibrated;
}

int32_t mspSensorGetPressureZeroMpa(void) {
    if (hilAirspeedFresh()) {
        return 0;
    }
    return s_sensorData.pressureZeroMpa;
}

float mspSensorGetPressureZero(void) {
    /* Cold float boundary for tests/OSD/CLI; hot consumers use mPa. */
    return (float)mspSensorGetPressureZeroMpa() * 0.001f;
}

uint32_t mspSensorGetAgeMs(void) {
    uint32_t nowMs = platformMillis();
    uint32_t referenceMs = s_sensorData.valid ? s_sensorData.lastUpdateMs
                                              : s_sensorData.initMs;
    return (uint32_t)(nowMs - referenceMs);
}

uint32_t mspSensorGetFrameCount(void) {
    return s_sensorData.framesAccepted;
}

uint32_t mspSensorGetRejectedFrameCount(void) {
    return s_sensorData.framesRejected;
}

uint32_t mspSensorGetChecksumErrorCount(void) {
    return mspGetChecksumErrorCount();
}

const char *mspSensorGetStatusString(void) {
    static char s_status[192];
    const char *state;
    uint32_t ageMs = mspSensorGetAgeMs();

    if (mspSensorIsValid()) {
        state = "valid";
    } else if (s_sensorData.valid) {
        state = "stale";
    } else {
        state = "no-frame";
    }

    (void)snprintf(s_status, sizeof(s_status),
                   "pitot msp: %s age=%lums dp=%ldmPa temp=%dcC cal=%d "
                   "frames=%lu rejected=%lu crcErr=%lu",
                   state, (unsigned long)ageMs,
                   (long)s_sensorData.diffPressureMpa,
                   (int)s_sensorData.temperatureCentiC,
                   s_sensorData.calibrated ? 1 : 0,
                   (unsigned long)s_sensorData.framesAccepted,
                   (unsigned long)s_sensorData.framesRejected,
                   (unsigned long)mspGetChecksumErrorCount());
    return s_status;
}

int32_t mspSensorAirspeedCmsFromDpMpa(int32_t dpMpa) {
    int32_t quotient;
    int32_t remainder;
    int32_t q2;
    int32_t frac;
    int64_t whole;
    int64_t scaled;
    int32_t root;

    if (dpMpa <= 0) {
        return 0;
    }
    /*
     * v_cms^2 = 2*(dpMpa/1000)/1.225*10000 = dpMpa*800/49.  Split the
     * 32-bit division into exact reciprocal /49 steps so the 64-bit
     * numerator never needs fcDivS64U32(..., 49):
     *   dpMpa = q*49 + r
     *   dpMpa*800 = q*800*49 + q2*49 + frac
     * then scale the fractional part by 2^16 and take sqrtI64 >> 8.
     */
    quotient = fcDivS32By49(dpMpa);
    remainder = dpMpa - quotient * 49;
    q2 = fcDivS32By49(remainder * 800);
    frac = remainder * 800 - q2 * 49;
    whole = (int64_t)quotient * 800 + q2;
    scaled = (whole << 16) +
             (int64_t)fcDivS32By49(frac * 65536);
    root = sqrtI64(scaled);
    return root >> 8;
}

int32_t mspSensorCalculateAirspeedCms(int32_t pressurePa, uint16_t scaleQ16) {
    /* Legacy helper: pressurePa/10000 is Pa, i.e. pressurePa/10 mPa. */
    int32_t dpMpa = fcDivS32By10(pressurePa);

    if (dpMpa <= 0) {
        return 0;
    }
    return (int32_t)(((int64_t)mspSensorAirspeedCmsFromDpMpa(dpMpa) *
                      scaleQ16) >> 16);
}

void mspSensorInjectAirspeedCms(uint16_t airspeedCms) {
    /*
     * iNav pitotmeter.c:241-242 converts the simulator airspeed to the same
     * Bernoulli pressure the sensor produces, then pitotmeter.c:284-285
     * overrides the estimate with the simulator value.
     *
     * The stored pressure is integer mPa; consumers derive airspeed through
     * mspSensorAirspeedCmsFromDpMpa() (fixed-point sqrt(2 * dp / rho)).
     * The / 10000 inside mspSensorCalculateAirspeedCms() is an unused legacy
     * quirk (main/protocol/msp/AGENTS.md) and is not the stored unit.
     */
    /* dp_mPa = v_cms^2 * 1.225 / 20 = v_cms^2 * 49 / 800. */
    s_hilAirspeed.diffPressureMpa = (int32_t)fcDivS64U32(
        (int64_t)airspeedCms * airspeedCms * 49, 800);
    s_hilAirspeed.timestampMs = platformMillis();
    s_hilAirspeed.have = true;
}
