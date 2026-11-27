#include "crsf_telem.h"

#include "config/feature_map.h"
#include "math/div64.h"
#include "nav/position.h"
#include "protocol/crsf/crsf_protocol.h"
#include "uart/serial_port.h"

#include <string.h>

/* The position estimator is optional in host test targets; a weak reference
 * lets the service run with a zero estimate when it is not linked. */
extern const position_t *positionGet(void) __attribute__((weak));

#define CRSF_ATTITUDE_PAYLOAD_SIZE 6
#define CRSF_GPS_PAYLOAD_SIZE      15
#define CRSF_RAD10000_PER_DECIDEG  1745329252LL
#define CRSF_RAD10000_SCALE        100000000LL
/* portConfigResolve() fixes the CRSF receiver rate at 420000; the runtime
 * lookup uses it to avoid emitting CRSF frames on an IBUS/SBUS receiver. */
#define CRSF_RUNTIME_BAUD          420000u

static crsfTelemWriteFn s_write;
static uint32_t s_lastMs;
static bool s_haveLast;
static bool s_initialized;
static uint8_t s_scheduleIndex;
static uint8_t s_portIdentifier;
static bool s_portPinned;

/* iNav crsf.c:410-422, 503-521: one slot per registered frame type, sent in
 * turn at CRSF_TELEMETRY_PERIOD_MS / count. */
#define CRSF_SCHEDULE_COUNT 3U

static void writeBe16(uint8_t *out, uint16_t value)
{
    out[0] = (uint8_t)(value >> 8);
    out[1] = (uint8_t)(value & 0xFF);
}

static void writeBe32(uint8_t *out, uint32_t value)
{
    out[0] = (uint8_t)(value >> 24);
    out[1] = (uint8_t)(value >> 16);
    out[2] = (uint8_t)(value >> 8);
    out[3] = (uint8_t)(value & 0xFF);
}

static int16_t crsfAngleRadians10000(int32_t centideg)
{
    int32_t decideg = centideg / 10;
    int32_t wrapped = decideg % 3600;
    int64_t scaled;

    if (wrapped > 1800) {
        wrapped -= 3600;
    } else if (wrapped < -1800) {
        wrapped += 3600;
    }

    scaled = fcDivS64U32((int64_t)wrapped * CRSF_RAD10000_PER_DECIDEG,
                         (uint32_t)CRSF_RAD10000_SCALE);
    return (int16_t)scaled;
}

static uint16_t crsfGroundSpeed(int32_t speedCms)
{
    int64_t scaled;

    if (speedCms <= 0) {
        return 0;
    }
    scaled = fcDivS64U32((int64_t)speedCms * 36 + 50, 100);
    if (scaled > 0xFFFF) {
        scaled = 0xFFFF;
    }
    return (uint16_t)scaled;
}

static uint16_t crsfCourse(int32_t courseCdeg)
{
    int32_t wrapped = courseCdeg % 36000;

    if (wrapped < 0) {
        wrapped += 36000;
    }
    return (uint16_t)wrapped;
}

static uint16_t crsfAltitude(int32_t estimatedZcm)
{
    int64_t metres = fcDivS64U32(estimatedZcm, 100) + 1000;

    if (metres < 0) {
        return 0;
    }
    if (metres > 0xFFFF) {
        return 0xFFFF;
    }
    return (uint16_t)metres;
}

int crsfBuildAttitudeFrame(const attitudeSnapshot_t *att, uint8_t *buf,
                           int bufSize)
{
    uint8_t payload[CRSF_ATTITUDE_PAYLOAD_SIZE];

    if (att == NULL || buf == NULL || !att->valid || bufSize <= 0) {
        return 0;
    }

    /* iNav telemetry/crsf.c:307 sends attitude.values.pitch unchanged; the
     * snapshot is already iNav positive-nose-down, so write it directly. */
    writeBe16(&payload[0], (uint16_t)crsfAngleRadians10000(att->pitchCentideg));
    writeBe16(&payload[2], (uint16_t)crsfAngleRadians10000(att->rollCentideg));
    writeBe16(&payload[4], (uint16_t)crsfAngleRadians10000(att->yawCentideg));

    return crsfBuildFrame(CRSF_ADDRESS_FLIGHT_CONTROLLER,
                          CRSF_FRAMETYPE_ATTITUDE, payload, sizeof(payload),
                          buf, (size_t)bufSize);
}

int crsfBuildPositionFrame(const gnssFix_t *fix, int32_t estimatedZcm,
                           uint8_t *buf, int bufSize)
{
    uint8_t payload[CRSF_GPS_PAYLOAD_SIZE];

    if (fix == NULL || buf == NULL || bufSize <= 0) {
        return 0;
    }

    writeBe32(&payload[0], (uint32_t)fix->latE7);
    writeBe32(&payload[4], (uint32_t)fix->lonE7);
    writeBe16(&payload[8], crsfGroundSpeed(fix->speedCms));
    writeBe16(&payload[10], crsfCourse(fix->courseCdeg));
    writeBe16(&payload[12], crsfAltitude(estimatedZcm));
    payload[14] = fix->satellites;

    return crsfBuildFrame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_GPS,
                          payload, sizeof(payload), buf, (size_t)bufSize);
}

static uint8_t runtimeReceiverIdentifier(void)
{
    serialPortUsage_t *usage =
        serialFindFirstByFunction(PORT_FUNCTION_SERIAL_RX);

    while (usage != NULL) {
        if (usage->baud == CRSF_RUNTIME_BAUD) {
            return usage->identifier;
        }
        usage = serialFindNextByFunction(PORT_FUNCTION_SERIAL_RX,
                                         usage->identifier);
    }
    return (uint8_t)SERIAL_PORT_NONE;
}

static uint8_t writeIdentifier(void)
{
    uint8_t port;

    if (s_portPinned) {
        return s_portIdentifier;
    }
    if (s_portIdentifier != (uint8_t)SERIAL_PORT_NONE) {
        return s_portIdentifier;
    }

    port = runtimeReceiverIdentifier();
    if (port != (uint8_t)SERIAL_PORT_NONE) {
        s_portIdentifier = port;
    }
    return port;
}

static void writeFrame(const uint8_t *frame, int len)
{
    uint8_t port = writeIdentifier();

    if (port != (uint8_t)SERIAL_PORT_NONE) {
        (void)serialWrite(port, frame, len);
        return;
    }
    if (s_write != NULL) {
        (void)s_write(frame, len);
    }
}

bool crsfTelemInit(crsfTelemWriteFn write)
{
    bool hasRuntime = runtimeReceiverIdentifier() != (uint8_t)SERIAL_PORT_NONE;

    s_write = write;
    s_lastMs = 0;
    s_haveLast = false;
    s_scheduleIndex = 0;
    s_portIdentifier = (uint8_t)SERIAL_PORT_NONE;
    s_portPinned = false;
    s_initialized = write != NULL || hasRuntime;
    return s_initialized;
}

bool crsfTelemBindPort(uint8_t identifier)
{
    if (serialFindUsage(identifier) == NULL) {
        return false;
    }
    s_portIdentifier = identifier;
    s_portPinned = true;
    return true;
}

void crsfTelemProcessX10(uint32_t nowMs, const attitudeSnapshot_t *att,
                         const gnssFix_t *fix, bool linkUp,
                         uint16_t airspeedKmhX10)
{
    uint8_t frame[CRSF_FRAME_SIZE_MAX];
    uint32_t periodMs;
    int len = 0;

    if (!s_initialized || !linkUp) {
        return;
    }

    periodMs = CRSF_TELEMETRY_PERIOD_MS / CRSF_SCHEDULE_COUNT;
    if (s_haveLast && (uint32_t)(nowMs - s_lastMs) < periodMs) {
        return;
    }

    s_lastMs = nowMs;
    s_haveLast = true;

    switch (s_scheduleIndex) {
    case 0:
        len = crsfBuildAttitudeFrame(att, frame, (int)sizeof(frame));
        break;
    case 1:
        if (feature(FEATURE_GPS)) {
            const position_t *pos = positionGet();
            int32_t estimatedZcm = pos != NULL ? pos->altMm / 10 : 0;
            const gnssFix_t *gpsFix = fix;
            gnssFix_t zeroFix;

            if (gpsFix == NULL) {
                memset(&zeroFix, 0, sizeof(zeroFix));
                gpsFix = &zeroFix;
            }
            len = crsfBuildPositionFrame(gpsFix, estimatedZcm, frame,
                                         (int)sizeof(frame));
        }
        break;
    default:
        len = crsfBuildAirspeedFrameX10(CRSF_ADDRESS_FLIGHT_CONTROLLER,
                                        airspeedKmhX10, frame,
                                        sizeof(frame));
        break;
    }
    s_scheduleIndex = (uint8_t)((s_scheduleIndex + 1U) % CRSF_SCHEDULE_COUNT);

    if (len > 0) {
        writeFrame(frame, len);
    }
}
