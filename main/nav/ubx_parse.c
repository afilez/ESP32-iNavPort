/*
 * UBX frame parser core.
 *
 * Reference: iNav 8.0 src/main/io/gps_ublox.c:803-880.
 */

#include "nav/ubx_parse.h"

#include "nav/gnss_solution.h"

#include <stddef.h>
#include <string.h>

#define UBX_SYNC_1 0xB5U
#define UBX_SYNC_2 0x62U

#define UBX_CLASS_NAV 0x01U
#define UBX_CLASS_MON 0x0AU
#define UBX_CLASS_ACK 0x05U

#define UBX_NAV_POSLLH 0x02U
#define UBX_NAV_STATUS 0x03U
#define UBX_NAV_SOL    0x06U
#define UBX_NAV_PVT    0x07U
#define UBX_NAV_VELNED 0x12U
#define UBX_NAV_TIMEUTC 0x21U
#define UBX_MON_VER    0x04U
#define UBX_MON_GNSS   0x28U
#define UBX_ID_ACK    0x01U
#define UBX_ID_NAK    0x00U

typedef enum {
    UBX_STATE_SYNC1 = 0,
    UBX_STATE_SYNC2,
    UBX_STATE_CLASS,
    UBX_STATE_ID,
    UBX_STATE_LEN_LO,
    UBX_STATE_LEN_HI,
    UBX_STATE_PAYLOAD,
    UBX_STATE_CK_A,
    UBX_STATE_CK_B,
} ubxState_t;

static ubxState_t s_state = UBX_STATE_SYNC1;
static uint8_t s_payload[UBX_MAX_PAYLOAD_SIZE];
static uint16_t s_payloadLen;
static uint16_t s_index;
static uint8_t s_class;
static uint8_t s_id;
static uint8_t s_calcA;
static uint8_t s_calcB;
static uint8_t s_ckA;

static uint8_t s_lastClass;
static uint8_t s_lastId;
static uint16_t s_lastLen;

static bool s_ackPending;
static uint8_t s_ackClass;
static uint8_t s_ackId;
static bool s_ackIsNak;

static bool s_newPosition;
static bool s_newSpeed;

static uint16_t s_hwVersion;
static uint8_t s_capabilities;
static uint8_t s_protocolMajor;
static uint8_t s_protocolMinor;
static uint8_t s_gnssSupportedMask;
static uint8_t s_capMaxGnss;

static void checksumAccumulate(uint8_t byte)
{
    s_calcA = (uint8_t)(s_calcA + byte);
    s_calcB = (uint8_t)(s_calcB + s_calcA);
}

void ubxParseReset(void)
{
    s_state = UBX_STATE_SYNC1;
    s_payloadLen = 0U;
    s_index = 0U;
    s_calcA = 0U;
    s_calcB = 0U;
    s_ckA = 0U;
    s_newPosition = false;
    s_newSpeed = false;
    s_hwVersion = UBX_HW_VERSION_UNKNOWN;
    s_capabilities = 0U;
    s_protocolMajor = 0U;
    s_protocolMinor = 0U;
    s_gnssSupportedMask = 0U;
    s_capMaxGnss = 0U;
}

static uint16_t getU16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t getU32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int32_t getI32(const uint8_t *p)
{
    return (int32_t)getU32(p);
}

/* iNav gps_ublox.c:210-217: only a valid 2D/3D solution is mapped. */
static uint8_t mapFixType(uint8_t fixType, uint8_t flags)
{
    if ((flags & 0x01U) == 0U) {
        return 0U;
    }
    if (fixType == 2U) {
        return 1U;
    }
    if (fixType == 3U) {
        return 2U;
    }
    return 0U;
}

static uint16_t clampPrecision(uint32_t value)
{
    return value > 9999U ? 9999U : (uint16_t)value;
}

static void driverRead(gnssFix_t *fix)
{
    if (!gnssSolutionGetDriver(fix)) {
        memset(fix, 0, sizeof(*fix));
        fix->hdop = 9999U;
        fix->ephCm = 9999U;
        fix->epvCm = 9999U;
    }
}

static void driverWrite(const gnssFix_t *fix)
{
    gnssSolutionWriteDriver(fix);
}

static void publishIfComplete(void)
{
    if (s_newPosition && s_newSpeed) {
        s_newPosition = false;
        s_newSpeed = false;
        gnssSolutionPublish(false);
    }
}

static bool blockContains(const uint8_t *block, uint16_t len,
                          const char *needle)
{
    size_t needleLen = strlen(needle);

    if (needleLen > len) {
        return false;
    }
    for (uint16_t i = 0U; i + needleLen <= len; i++) {
        if (memcmp(&block[i], needle, needleLen) == 0) {
            return true;
        }
    }
    return false;
}

static void decodeMonVer(const uint8_t *p, uint16_t len)
{
    static const struct {
        const char *text;
        uint16_t version;
    } versions[] = {
        {"00040005", UBX_HW_VERSION_UBLOX5},
        {"00040007", UBX_HW_VERSION_UBLOX6},
        {"00070000", UBX_HW_VERSION_UBLOX7},
        {"00080000", UBX_HW_VERSION_UBLOX8},
        {"00190000", UBX_HW_VERSION_UBLOX9},
        {"000A0000", UBX_HW_VERSION_UBLOX10},
    };
    uint16_t offset;

    if (len < 40U) {
        return;
    }

    s_hwVersion = UBX_HW_VERSION_UNKNOWN;
    for (size_t i = 0U; i < sizeof(versions) / sizeof(versions[0]); i++) {
        if (memcmp(&p[30], versions[i].text, 8U) == 0) {
            s_hwVersion = versions[i].version;
            break;
        }
    }

    s_capabilities = 0U;
    s_protocolMajor = 0U;
    s_protocolMinor = 0U;
    for (offset = 40U; offset + 30U <= len; offset = (uint16_t)(offset + 30U)) {
        const uint8_t *ext = &p[offset];

        if (blockContains(ext, 30U, "GAL")) {
            s_capabilities |= UBX_CAP_GALILEO;
        }
        if (blockContains(ext, 30U, "BDS")) {
            s_capabilities |= UBX_CAP_BEIDOU;
        }
        if (blockContains(ext, 30U, "GLO")) {
            s_capabilities |= UBX_CAP_GLONASS;
        }
        if (blockContains(ext, 30U, "PROTVER")) {
            const uint8_t *v = ext;
            uint8_t major = 0U;
            uint8_t minor = 0U;

            while (v < ext + 30U && *v != '=' && *v != ' ') {
                v++;
            }
            if (v < ext + 30U) {
                v++;
            }
            while (v < ext + 30U && *v >= '0' && *v <= '9') {
                major = (uint8_t)(major * 10U + (uint8_t)(*v - '0'));
                v++;
            }
            if (v < ext + 30U && *v == '.') {
                v++;
                for (int i = 0; i < 2 && v < ext + 30U &&
                                *v >= '0' && *v <= '9'; i++) {
                    minor = (uint8_t)(minor * 10U + (uint8_t)(*v - '0'));
                    v++;
                }
            }
            s_protocolMajor = major;
            s_protocolMinor = minor;
        }
    }
}

static void decodeMonGnss(const uint8_t *p, uint16_t len)
{
    if (len < 5U || p[0] != 0U) {
        return;
    }
    /* MON-GNSS supported bits: 0 GPS, 1 GLONASS, 2 BeiDou, 3 Galileo. */
    s_gnssSupportedMask = 0U;
    if ((p[1] & 0x02U) != 0U) {
        s_gnssSupportedMask |= UBX_CAP_GLONASS;
    }
    if ((p[1] & 0x04U) != 0U) {
        s_gnssSupportedMask |= UBX_CAP_BEIDOU;
    }
    if ((p[1] & 0x08U) != 0U) {
        s_gnssSupportedMask |= UBX_CAP_GALILEO;
    }
    s_capMaxGnss = p[4];
}

static void decodePosllh(const uint8_t *p, uint16_t len)
{
    gnssFix_t fix;

    if (len < 28U) {
        return;
    }
    driverRead(&fix);
    fix.lonE7 = getI32(&p[4]);
    fix.latE7 = getI32(&p[8]);
    fix.altMm = (int32_t)(getI32(&p[16]) / 10) * 10;
    fix.ephCm = clampPrecision(getU32(&p[20]) / 10U);
    fix.epvCm = clampPrecision(getU32(&p[24]) / 10U);
    fix.validEPE = true;
    driverWrite(&fix);
    s_newPosition = true;
}

static void decodeStatus(const uint8_t *p, uint16_t len)
{
    gnssFix_t fix;
    uint8_t mapped;

    if (len < 6U) {
        return;
    }
    mapped = mapFixType(p[4], p[5]);
    if (mapped != 0U) {
        return; /* only NO_FIX clears in iNav gps_ublox.c:609-612 */
    }
    driverRead(&fix);
    fix.fixType = 0U;
    driverWrite(&fix);
}

static void decodeSol(const uint8_t *p, uint16_t len)
{
    gnssFix_t fix;
    uint8_t mapped;

    if (len < 48U) {
        return;
    }
    mapped = mapFixType(p[10], p[11]);
    driverRead(&fix);
    if (mapped == 0U) {
        fix.fixType = 0U;
    }
    fix.satellites = p[47];
    fix.hdop = clampPrecision(getU16(&p[44]));
    driverWrite(&fix);
}

static void decodeVelned(const uint8_t *p, uint16_t len)
{
    gnssFix_t fix;

    if (len < 36U) {
        return;
    }
    driverRead(&fix);
    fix.speedCms = (int32_t)getU32(&p[20]);
    fix.courseCdeg = (int32_t)(getI32(&p[24]) / 10000) * 10;
    fix.velNE_cms[0] = getI32(&p[4]);
    fix.velNE_cms[1] = getI32(&p[8]);
    fix.velD_cms = getI32(&p[12]);
    fix.validVelNE = true;
    fix.validVelD = true;
    driverWrite(&fix);
    s_newSpeed = true;
}

static void decodeTimeUtc(const uint8_t *p, uint16_t len)
{
    gnssFix_t fix;

    if (len < 20U) {
        return;
    }
    driverRead(&fix);
    if ((p[19] & 0x03U) == 0x03U) {
        fix.year = getU16(&p[12]);
        fix.month = p[14];
        fix.day = p[15];
        fix.hour = p[16];
        fix.minute = p[17];
        fix.second = p[18];
        fix.millis = (uint16_t)((uint32_t)getI32(&p[8]) / 1000000U);
        fix.validTime = true;
    } else {
        fix.validTime = false;
    }
    driverWrite(&fix);
}

static void decodePvt(const uint8_t *p, uint16_t len)
{
    gnssFix_t fix;

    if (len < 84U) {
        return;
    }
    driverRead(&fix);
    fix.fixType = mapFixType(p[20], p[21]);
    fix.latE7 = getI32(&p[28]);
    fix.lonE7 = getI32(&p[24]);
    fix.altMm = (int32_t)(getI32(&p[36]) / 10) * 10;
    fix.velNE_cms[0] = getI32(&p[48]) / 10;
    fix.velNE_cms[1] = getI32(&p[52]) / 10;
    fix.velD_cms = getI32(&p[56]) / 10;
    fix.speedCms = getI32(&p[60]) / 10;
    fix.courseCdeg = (int32_t)(getI32(&p[64]) / 10000) * 10;
    fix.satellites = p[23];
    fix.ephCm = clampPrecision(getU32(&p[40]) / 10U);
    fix.epvCm = clampPrecision(getU32(&p[44]) / 10U);
    fix.hdop = clampPrecision(getU16(&p[76]));
    fix.validVelNE = true;
    fix.validVelD = true;
    fix.validEPE = true;

    if ((p[11] & 0x03U) == 0x03U) {
        fix.year = getU16(&p[4]);
        fix.month = p[6];
        fix.day = p[7];
        fix.hour = p[8];
        fix.minute = p[9];
        fix.second = p[10];
        fix.millis = (uint16_t)((uint32_t)getI32(&p[16]) / 1000000U);
        fix.validTime = true;
    } else {
        fix.validTime = false;
    }
    driverWrite(&fix);
    s_newPosition = true;
    s_newSpeed = true;
}

static void decodeNav(uint8_t id, const uint8_t *p, uint16_t len)
{
    switch (id) {
    case UBX_NAV_POSLLH:
        decodePosllh(p, len);
        break;
    case UBX_NAV_STATUS:
        decodeStatus(p, len);
        break;
    case UBX_NAV_SOL:
        decodeSol(p, len);
        break;
    case UBX_NAV_PVT:
        decodePvt(p, len);
        break;
    case UBX_NAV_VELNED:
        decodeVelned(p, len);
        break;
    case UBX_NAV_TIMEUTC:
        decodeTimeUtc(p, len);
        break;
    default:
        break;
    }
    publishIfComplete();
}

static void frameStart(void)
{
    s_state = UBX_STATE_CLASS;
    s_calcA = 0U;
    s_calcB = 0U;
    s_index = 0U;
    s_payloadLen = 0U;
}

static void frameComplete(void)
{
    s_lastClass = s_class;
    s_lastId = s_id;
    s_lastLen = s_payloadLen;
    gnssStatsPacket();

    if (s_class == UBX_CLASS_NAV) {
        decodeNav(s_id, s_payload, s_payloadLen);
    } else if (s_class == UBX_CLASS_MON && s_id == UBX_MON_VER) {
        decodeMonVer(s_payload, s_payloadLen);
    } else if (s_class == UBX_CLASS_MON && s_id == UBX_MON_GNSS) {
        decodeMonGnss(s_payload, s_payloadLen);
    }

    if (s_class == UBX_CLASS_ACK &&
        (s_id == UBX_ID_ACK || s_id == UBX_ID_NAK) && s_payloadLen >= 2U) {
        s_ackClass = s_payload[0];
        s_ackId = s_payload[1];
        s_ackIsNak = s_id == UBX_ID_NAK;
        s_ackPending = true;
    }
    s_state = UBX_STATE_SYNC1;
}

static void frameError(void)
{
    gnssStatsError();
    s_state = UBX_STATE_SYNC1;
}

static void feedByte(uint8_t byte)
{
    switch (s_state) {
    case UBX_STATE_SYNC1:
        if (byte == UBX_SYNC_1) {
            s_state = UBX_STATE_SYNC2;
        }
        break;

    case UBX_STATE_SYNC2:
        if (byte == UBX_SYNC_2) {
            frameStart();
        } else if (byte != UBX_SYNC_1) {
            s_state = UBX_STATE_SYNC1;
        }
        break;

    case UBX_STATE_CLASS:
        s_class = byte;
        checksumAccumulate(byte);
        s_state = UBX_STATE_ID;
        break;

    case UBX_STATE_ID:
        s_id = byte;
        checksumAccumulate(byte);
        s_state = UBX_STATE_LEN_LO;
        break;

    case UBX_STATE_LEN_LO:
        s_payloadLen = byte;
        checksumAccumulate(byte);
        s_state = UBX_STATE_LEN_HI;
        break;

    case UBX_STATE_LEN_HI:
        s_payloadLen |= (uint16_t)((uint16_t)byte << 8);
        checksumAccumulate(byte);
        if (s_payloadLen > UBX_MAX_PAYLOAD_SIZE) {
            frameError();
        } else if (s_payloadLen == 0U) {
            s_state = UBX_STATE_CK_A;
        } else {
            s_index = 0U;
            s_state = UBX_STATE_PAYLOAD;
        }
        break;

    case UBX_STATE_PAYLOAD:
        s_payload[s_index] = byte;
        checksumAccumulate(byte);
        s_index++;
        if (s_index >= s_payloadLen) {
            s_state = UBX_STATE_CK_A;
        }
        break;

    case UBX_STATE_CK_A:
        s_ckA = byte;
        s_state = UBX_STATE_CK_B;
        break;

    case UBX_STATE_CK_B:
        if (byte == s_calcB && s_ckA == s_calcA) {
            frameComplete();
        } else {
            frameError();
        }
        break;

    default:
        s_state = UBX_STATE_SYNC1;
        break;
    }
}

int ubxParseFeed(const uint8_t *data, int len)
{
    if (data == NULL || len <= 0) {
        return 0;
    }
    for (int i = 0; i < len; i++) {
        feedByte(data[i]);
    }
    return len;
}

bool ubxParseTakeAck(uint8_t *cls, uint8_t *id, bool *isNak)
{
    if (!s_ackPending) {
        return false;
    }
    if (cls != NULL) {
        *cls = s_ackClass;
    }
    if (id != NULL) {
        *id = s_ackId;
    }
    if (isNak != NULL) {
        *isNak = s_ackIsNak;
    }
    s_ackPending = false;
    return true;
}

const uint8_t *ubxParseLastPayload(uint16_t *len)
{
    if (len != NULL) {
        *len = s_lastLen;
    }
    return s_payload;
}

uint8_t ubxParseLastClass(void)
{
    return s_lastClass;
}

uint8_t ubxParseLastId(void)
{
    return s_lastId;
}

uint16_t ubxParseHwVersion(void)
{
    return s_hwVersion;
}

uint8_t ubxParseCapabilityMask(void)
{
    return s_capabilities;
}

uint8_t ubxParseProtocolMajor(void)
{
    return s_protocolMajor;
}

uint8_t ubxParseProtocolMinor(void)
{
    return s_protocolMinor;
}

uint8_t ubxParseGnssSupportedMask(void)
{
    return s_gnssSupportedMask;
}

uint8_t ubxParseCapMaxGnss(void)
{
    return s_capMaxGnss;
}
