#include "crsf_telem.h"

#include "protocol/crsf/crsf_protocol.h"

#define CRSF_ATTITUDE_PAYLOAD_SIZE 6
#define CRSF_GPS_PAYLOAD_SIZE      15
#define CRSF_RAD10000_PER_DECIDEG  1745329252LL
#define CRSF_RAD10000_SCALE        100000000LL

static crsfTelemWriteFn s_write;
static uint32_t s_lastMs;
static bool s_haveLast;
static bool s_initialized;
static uint8_t s_scheduleIndex;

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

    scaled = (int64_t)wrapped * CRSF_RAD10000_PER_DECIDEG / CRSF_RAD10000_SCALE;
    return (int16_t)scaled;
}

static uint16_t crsfGroundSpeed(int32_t speedCms)
{
    int64_t scaled;

    if (speedCms <= 0) {
        return 0;
    }
    scaled = ((int64_t)speedCms * 36 + 50) / 100;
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

static uint16_t crsfAltitude(int32_t altMm)
{
    int64_t metres = (int64_t)altMm / 1000 + 1000;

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

    writeBe16(&payload[0], (uint16_t)crsfAngleRadians10000(att->pitchCentideg));
    writeBe16(&payload[2], (uint16_t)crsfAngleRadians10000(att->rollCentideg));
    writeBe16(&payload[4], (uint16_t)crsfAngleRadians10000(att->yawCentideg));

    return crsfBuildFrame(CRSF_ADDRESS_FLIGHT_CONTROLLER,
                          CRSF_FRAMETYPE_ATTITUDE, payload, sizeof(payload),
                          buf, (size_t)bufSize);
}

int crsfBuildPositionFrame(const gnssFix_t *fix, uint8_t *buf, int bufSize)
{
    uint8_t payload[CRSF_GPS_PAYLOAD_SIZE];

    if (fix == NULL || buf == NULL || !fix->valid || bufSize <= 0) {
        return 0;
    }
    if (fix->latE7 < -900000000 || fix->latE7 > 900000000 ||
        fix->lonE7 < -1800000000 || fix->lonE7 > 1800000000) {
        return 0;
    }

    writeBe32(&payload[0], (uint32_t)fix->latE7);
    writeBe32(&payload[4], (uint32_t)fix->lonE7);
    writeBe16(&payload[8], crsfGroundSpeed(fix->speedCms));
    writeBe16(&payload[10], crsfCourse(fix->courseCdeg));
    writeBe16(&payload[12], crsfAltitude(fix->altMm));
    payload[14] = fix->satellites;

    return crsfBuildFrame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_GPS,
                          payload, sizeof(payload), buf, (size_t)bufSize);
}

bool crsfTelemInit(crsfTelemWriteFn write)
{
    if (write == NULL) {
        return false;
    }

    s_write = write;
    s_lastMs = 0;
    s_haveLast = false;
    s_scheduleIndex = 0;
    s_initialized = true;
    return true;
}

void crsfTelemProcess(uint32_t nowMs, const attitudeSnapshot_t *att,
                      const gnssFix_t *fix, bool linkUp, float airspeedKmh)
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
        len = crsfBuildPositionFrame(fix, frame, (int)sizeof(frame));
        break;
    default:
        len = crsfBuildAirspeedFrame(CRSF_ADDRESS_FLIGHT_CONTROLLER,
                                     airspeedKmh, frame, sizeof(frame));
        break;
    }
    s_scheduleIndex = (uint8_t)((s_scheduleIndex + 1U) % CRSF_SCHEDULE_COUNT);

    if (len > 0) {
        (void)s_write(frame, (int)len);
    }
}
