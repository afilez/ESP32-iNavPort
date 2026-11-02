/*
 * N2 UBX auto-configuration.
 *
 * Contract: docs/fc/components/n2-ubx-config.md sections 3, 4, 5 and 7.
 * Reference: u-blox M8 protocol, UBX-ACK, UBX-MON-VER, UBX-CFG-PRT/RATE/NAV5/MSG.
 */

#include "nav/ubx_cfg.h"

#include "config/param.h"
#include "fc_log.h"
#include "nav/gnss_uart.h"
#include "platform.h"

#include <stddef.h>
#include <string.h>

#define UBX_SYNC1 0xB5U
#define UBX_SYNC2 0x62U

#define UBX_CLASS_ACK 0x05U
#define UBX_ID_ACK 0x01U
#define UBX_ID_NAK 0x00U
#define UBX_CLASS_MON 0x0AU
#define UBX_ID_MON_VER 0x04U
#define UBX_CLASS_CFG 0x06U
#define UBX_ID_CFG_PRT 0x00U
#define UBX_ID_CFG_MSG 0x01U
#define UBX_ID_CFG_RATE 0x08U
#define UBX_ID_CFG_SBAS 0x32U
#define UBX_ID_CFG_GNSS 0x3EU
#define UBX_ID_CFG_NAV5 0x24U

#define UBX_MAX_PAYLOAD 128U
#define UBX_TX_MAX (6U + UBX_MAX_PAYLOAD + 2U)
#define UBX_VER_SW_LEN 30U
#define UBX_STEP_TIMEOUT_MS 200U
#define UBX_MAX_RETRIES 3U
#define UBX_INTER_MESSAGE_MS 20U

#define UBX_PRT_PORT_UART1 1U
#define UBX_PRT_MODE_8N1 0x000008D0UL
#define UBX_PRT_BAUD_9600 9600UL
#define UBX_PRT_PROTO_UBX_NMEA 0x0003U
#define UBX_RATE_MIN_HZ 5U
#define UBX_RATE_MAX_HZ 200U
#define UBX_RATE_NAV_CYCLES 1U
#define UBX_RATE_TIME_REF_GPS 1U
#define UBX_NAV5_DYN_AIRBORNE_2G 7U
#define UBX_MSG_NMEA_CLASS 0xF0U
#define UBX_MSG_GGA_ID 0x00U
#define UBX_MSG_RMC_ID 0x04U
#define UBX_MSG_RATE_ON 1U

#define UBX_SBAS_MODE_DISABLED 2U
#define UBX_SBAS_MODE_ENABLED 3U
#define UBX_SBAS_USAGE 3U
#define UBX_SBAS_MAX_CHANNELS 3U
#define UBX_SBAS_NONE 6U
#define UBX_SBAS_MODE_COUNT 7U
#define UBX_SBAS_PRN_BIT(prn) (1UL << ((prn) - 120))

#define UBX_GNSS_MSG_VER 0U
#define UBX_GNSS_TRK_CH_HW_UNSET 0U
#define UBX_GNSS_TRK_CH_USE_HW_MAX 0xFFU
#define UBX_GNSS_BLOCK_COUNT 7U
#define UBX_GNSS_BLOCK_LEN 8U
#define UBX_GNSS_ENABLE 0x00000001UL
#define UBX_GNSS_SIG_CFG_L1 0x00010000UL
#define UBX_GNSS_ID_GPS 0U
#define UBX_GNSS_ID_SBAS 1U
#define UBX_GNSS_ID_GALILEO 2U
#define UBX_GNSS_ID_BEIDOU 3U
#define UBX_GNSS_ID_IMES 4U
#define UBX_GNSS_ID_QZSS 5U
#define UBX_GNSS_ID_GLONASS 6U
#define UBX_GNSS_RES_TRK_CH 4U

typedef enum {
    UBX_STEP_MON_VER = 0,
    UBX_STEP_CFG_PRT,
    UBX_STEP_CFG_RATE,
    UBX_STEP_CFG_SBAS,
    UBX_STEP_CFG_GNSS,
    UBX_STEP_CFG_NAV5,
    UBX_STEP_CFG_MSG_GGA,
    UBX_STEP_CFG_MSG_RMC,
    UBX_STEP_DONE,
    UBX_STEP_ABORTED
} ubxStep_t;

typedef enum {
    UBX_RX_SYNC1 = 0,
    UBX_RX_SYNC2,
    UBX_RX_CLASS,
    UBX_RX_ID,
    UBX_RX_LEN_LO,
    UBX_RX_LEN_HI,
    UBX_RX_PAYLOAD,
    UBX_RX_CK_A,
    UBX_RX_CK_B
} ubxRxState_t;

typedef enum {
    UBX_EV_NONE = 0,
    UBX_EV_ACK,
    UBX_EV_NAK,
    UBX_EV_VER_OK,
    UBX_EV_VER_BAD
} ubxEvent_t;

static const uint8_t s_cfgPrtPayload[] = {
    UBX_PRT_PORT_UART1, 0x00U, 0x00U, 0x00U,
    (uint8_t)(UBX_PRT_MODE_8N1 & 0xFFU),
    (uint8_t)((UBX_PRT_MODE_8N1 >> 8) & 0xFFU),
    (uint8_t)((UBX_PRT_MODE_8N1 >> 16) & 0xFFU),
    (uint8_t)((UBX_PRT_MODE_8N1 >> 24) & 0xFFU),
    (uint8_t)(UBX_PRT_BAUD_9600 & 0xFFU),
    (uint8_t)((UBX_PRT_BAUD_9600 >> 8) & 0xFFU),
    (uint8_t)((UBX_PRT_BAUD_9600 >> 16) & 0xFFU),
    (uint8_t)((UBX_PRT_BAUD_9600 >> 24) & 0xFFU),
    (uint8_t)(UBX_PRT_PROTO_UBX_NMEA & 0xFFU),
    (uint8_t)((UBX_PRT_PROTO_UBX_NMEA >> 8) & 0xFFU),
    (uint8_t)(UBX_PRT_PROTO_UBX_NMEA & 0xFFU),
    (uint8_t)((UBX_PRT_PROTO_UBX_NMEA >> 8) & 0xFFU),
    0x00U, 0x00U, 0x00U, 0x00U
};

/*
 * iNav configureSBAS() scan masks (gps_ublox.c:64-72), indexed by
 * gps_sbas_mode: AUTO, EGNOS, WAAS, MSAS, GAGAN, SPAN, NONE.
 */
static const uint32_t s_sbasScanMode1[UBX_SBAS_MODE_COUNT] = {
    0x00000000UL,
    UBX_SBAS_PRN_BIT(121) | UBX_SBAS_PRN_BIT(123) | UBX_SBAS_PRN_BIT(126) |
        UBX_SBAS_PRN_BIT(136) | UBX_SBAS_PRN_BIT(150),
    UBX_SBAS_PRN_BIT(131) | UBX_SBAS_PRN_BIT(133) | UBX_SBAS_PRN_BIT(135) |
        UBX_SBAS_PRN_BIT(138),
    UBX_SBAS_PRN_BIT(129) | UBX_SBAS_PRN_BIT(137) | UBX_SBAS_PRN_BIT(139),
    UBX_SBAS_PRN_BIT(127) | UBX_SBAS_PRN_BIT(128) | UBX_SBAS_PRN_BIT(132),
    UBX_SBAS_PRN_BIT(122),
    0x00000000UL,
};

static uint8_t s_stepPayload[UBX_MAX_PAYLOAD];

static const uint8_t s_cfgNav5Payload[36] = {
    0x01U, 0x00U,
    UBX_NAV5_DYN_AIRBORNE_2G, 0x00U
};

static const uint8_t s_cfgMsgGgaPayload[] = {
    UBX_MSG_NMEA_CLASS, UBX_MSG_GGA_ID, UBX_MSG_RATE_ON
};

static const uint8_t s_cfgMsgRmcPayload[] = {
    UBX_MSG_NMEA_CLASS, UBX_MSG_RMC_ID, UBX_MSG_RATE_ON
};

static ubxStep_t s_step;
static ubxRxState_t s_rxState;
static uint8_t s_rxClass;
static uint8_t s_rxId;
static uint16_t s_rxLen;
static uint16_t s_rxCount;
static uint8_t s_rxPayload[UBX_MAX_PAYLOAD];
static uint8_t s_rxCkA;
static uint8_t s_rxCkB;
static uint8_t s_eventEchoClass;
static uint8_t s_eventEchoId;
static ubxEvent_t s_event;
static bool s_active;
static bool s_configured;
static bool s_needSend;
static uint8_t s_retries;
static uint32_t s_lastTxMs;

static void rxReset(void)
{
    s_rxState = UBX_RX_SYNC1;
    s_rxClass = 0U;
    s_rxId = 0U;
    s_rxLen = 0U;
    s_rxCount = 0U;
    s_rxCkA = 0U;
    s_rxCkB = 0U;
}

static void checksumAdd(uint8_t value)
{
    s_rxCkA = (uint8_t)(s_rxCkA + value);
    s_rxCkB = (uint8_t)(s_rxCkB + s_rxCkA);
}

static bool isHexDigit(uint8_t value)
{
    return (value >= (uint8_t)'0' && value <= (uint8_t)'9') ||
           (value >= (uint8_t)'A' && value <= (uint8_t)'F') ||
           (value >= (uint8_t)'a' && value <= (uint8_t)'f');
}

static bool versionIsUblox(void)
{
    bool terminated = false;
    bool hasHex = false;

    for (uint16_t i = 0U; i < UBX_VER_SW_LEN; i++) {
        uint8_t c = s_rxPayload[i];

        if (c == 0U) {
            terminated = true;
            break;
        }
        if (c < 0x20U || c > 0x7EU) {
            return false;
        }
        if (isHexDigit(c)) {
            hasHex = true;
        }
    }
    return terminated && hasHex;
}

static void completeFrame(void)
{
    if (s_rxClass == UBX_CLASS_ACK && s_rxId == UBX_ID_ACK &&
        s_rxLen == 2U) {
        s_eventEchoClass = s_rxPayload[0];
        s_eventEchoId = s_rxPayload[1];
        s_event = UBX_EV_ACK;
    } else if (s_rxClass == UBX_CLASS_ACK && s_rxId == UBX_ID_NAK &&
               s_rxLen == 2U) {
        s_eventEchoClass = s_rxPayload[0];
        s_eventEchoId = s_rxPayload[1];
        s_event = UBX_EV_NAK;
    } else if (s_rxClass == UBX_CLASS_MON && s_rxId == UBX_ID_MON_VER &&
               s_rxLen >= UBX_VER_SW_LEN) {
        s_event = versionIsUblox() ? UBX_EV_VER_OK : UBX_EV_VER_BAD;
    } else {
        return;
    }
}

static void rxByte(uint8_t value)
{
    switch (s_rxState) {
    case UBX_RX_SYNC1:
        if (value == UBX_SYNC1) {
            s_rxState = UBX_RX_SYNC2;
        }
        break;
    case UBX_RX_SYNC2:
        if (value == UBX_SYNC1) {
            break;
        }
        if (value == UBX_SYNC2) {
            s_rxCkA = 0U;
            s_rxCkB = 0U;
            s_rxState = UBX_RX_CLASS;
        } else {
            s_rxState = UBX_RX_SYNC1;
        }
        break;
    case UBX_RX_CLASS:
        s_rxClass = value;
        checksumAdd(value);
        s_rxState = UBX_RX_ID;
        break;
    case UBX_RX_ID:
        s_rxId = value;
        checksumAdd(value);
        s_rxState = UBX_RX_LEN_LO;
        break;
    case UBX_RX_LEN_LO:
        s_rxLen = value;
        checksumAdd(value);
        s_rxState = UBX_RX_LEN_HI;
        break;
    case UBX_RX_LEN_HI:
        s_rxLen |= (uint16_t)((uint16_t)value << 8);
        checksumAdd(value);
        s_rxCount = 0U;
        if (s_rxLen > UBX_MAX_PAYLOAD) {
            rxReset();
        } else if (s_rxLen == 0U) {
            s_rxState = UBX_RX_CK_A;
        } else {
            s_rxState = UBX_RX_PAYLOAD;
        }
        break;
    case UBX_RX_PAYLOAD:
        s_rxPayload[s_rxCount] = value;
        s_rxCount++;
        checksumAdd(value);
        if (s_rxCount >= s_rxLen) {
            s_rxState = UBX_RX_CK_A;
        }
        break;
    case UBX_RX_CK_A:
        if (value != s_rxCkA) {
            rxReset();
        } else {
            s_rxState = UBX_RX_CK_B;
        }
        break;
    case UBX_RX_CK_B:
        if (value == s_rxCkB) {
            completeFrame();
        }
        rxReset();
        break;
    default:
        rxReset();
        break;
    }
}

uint16_t ubxCfgBuildRate(uint8_t *out, uint16_t navHz)
{
    uint16_t measRate;

    if (out == NULL) {
        return 0U;
    }
    if (navHz < UBX_RATE_MIN_HZ) {
        navHz = UBX_RATE_MIN_HZ;
    } else if (navHz > UBX_RATE_MAX_HZ) {
        navHz = UBX_RATE_MAX_HZ;
    }
    measRate = (uint16_t)(1000U / navHz);

    out[0] = (uint8_t)(measRate & 0xFFU);
    out[1] = (uint8_t)((measRate >> 8) & 0xFFU);
    out[2] = UBX_RATE_NAV_CYCLES;
    out[3] = 0U;
    out[4] = UBX_RATE_TIME_REF_GPS;
    out[5] = 0U;
    return 6U;
}

/*
 * u-blox CFG-SBAS payload order: mode, usage, maxSBAS, scanmode2, scanmode1
 * (uint32 little endian, UBX-13003221).  usage, maxSBAS and scanmode2 use
 * iNav's configureSBAS() values; only the mode and scanmask follow the
 * gps_sbas_mode parameter.
 */
uint16_t ubxCfgBuildSbas(uint8_t *out, uint8_t mode)
{
    uint8_t index = mode < UBX_SBAS_MODE_COUNT ? mode : UBX_SBAS_NONE;
    uint32_t scan = s_sbasScanMode1[index];

    if (out == NULL) {
        return 0U;
    }
    out[0] = index == UBX_SBAS_NONE ? UBX_SBAS_MODE_DISABLED
                                    : UBX_SBAS_MODE_ENABLED;
    out[1] = UBX_SBAS_USAGE;
    out[2] = UBX_SBAS_MAX_CHANNELS;
    out[3] = 0U;
    out[4] = (uint8_t)(scan & 0xFFU);
    out[5] = (uint8_t)((scan >> 8) & 0xFFU);
    out[6] = (uint8_t)((scan >> 16) & 0xFFU);
    out[7] = (uint8_t)((scan >> 24) & 0xFFU);
    return 8U;
}

/*
 * CFG-GNSS config block (UBX-13003221): gnssId, resTrkCh, maxTrkCh, reserved1,
 * flags (uint32 little endian).  Bit 0 enables the constellation; the signal
 * mask at bits 16..23 selects L1.
 */
static uint16_t gnssBlock(uint8_t *out, uint8_t id, uint8_t resTrkCh,
                          uint8_t maxTrkCh, bool enable)
{
    uint32_t flags = UBX_GNSS_SIG_CFG_L1 |
                     (enable ? UBX_GNSS_ENABLE : 0U);

    out[0] = id;
    out[1] = resTrkCh;
    out[2] = maxTrkCh;
    out[3] = 0U;
    out[4] = (uint8_t)(flags & 0xFFU);
    out[5] = (uint8_t)((flags >> 8) & 0xFFU);
    out[6] = (uint8_t)((flags >> 16) & 0xFFU);
    out[7] = (uint8_t)((flags >> 24) & 0xFFU);
    return UBX_GNSS_BLOCK_LEN;
}

uint16_t ubxCfgBuildGnss(uint8_t *out, bool galileo, bool beidou,
                         bool glonass)
{
    uint16_t pos = 0U;

    if (out == NULL) {
        return 0U;
    }
    out[pos++] = UBX_GNSS_MSG_VER;
    out[pos++] = UBX_GNSS_TRK_CH_HW_UNSET;
    out[pos++] = UBX_GNSS_TRK_CH_USE_HW_MAX;
    out[pos++] = UBX_GNSS_BLOCK_COUNT;

    pos = (uint16_t)(pos + gnssBlock(&out[pos], UBX_GNSS_ID_GPS, 8U, 16U,
                                     true));
    pos = (uint16_t)(pos + gnssBlock(&out[pos], UBX_GNSS_ID_SBAS, 1U, 3U,
                                     true));
    pos = (uint16_t)(pos + gnssBlock(&out[pos], UBX_GNSS_ID_GALILEO,
                                     galileo ? UBX_GNSS_RES_TRK_CH : 0U, 8U,
                                     galileo));
    pos = (uint16_t)(pos + gnssBlock(&out[pos], UBX_GNSS_ID_BEIDOU,
                                     beidou ? UBX_GNSS_RES_TRK_CH : 0U, 8U,
                                     beidou));
    pos = (uint16_t)(pos + gnssBlock(&out[pos], UBX_GNSS_ID_IMES, 0U, 8U,
                                     false));
    pos = (uint16_t)(pos + gnssBlock(&out[pos], UBX_GNSS_ID_QZSS, 0U, 3U,
                                     true));
    pos = (uint16_t)(pos + gnssBlock(&out[pos], UBX_GNSS_ID_GLONASS,
                                     glonass ? UBX_GNSS_RES_TRK_CH : 0U, 8U,
                                     glonass));
    return pos;
}

static uint8_t stepClass(ubxStep_t step)
{
    switch (step) {
    case UBX_STEP_MON_VER:
        return UBX_CLASS_MON;
    case UBX_STEP_CFG_PRT:
    case UBX_STEP_CFG_RATE:
    case UBX_STEP_CFG_SBAS:
    case UBX_STEP_CFG_GNSS:
    case UBX_STEP_CFG_NAV5:
    case UBX_STEP_CFG_MSG_GGA:
    case UBX_STEP_CFG_MSG_RMC:
        return UBX_CLASS_CFG;
    default:
        return 0U;
    }
}

static uint8_t stepId(ubxStep_t step)
{
    switch (step) {
    case UBX_STEP_MON_VER:
        return UBX_ID_MON_VER;
    case UBX_STEP_CFG_PRT:
        return UBX_ID_CFG_PRT;
    case UBX_STEP_CFG_RATE:
        return UBX_ID_CFG_RATE;
    case UBX_STEP_CFG_SBAS:
        return UBX_ID_CFG_SBAS;
    case UBX_STEP_CFG_GNSS:
        return UBX_ID_CFG_GNSS;
    case UBX_STEP_CFG_NAV5:
        return UBX_ID_CFG_NAV5;
    case UBX_STEP_CFG_MSG_GGA:
    case UBX_STEP_CFG_MSG_RMC:
        return UBX_ID_CFG_MSG;
    default:
        return 0U;
    }
}

static const uint8_t *stepPayload(ubxStep_t step, uint16_t *len)
{
    switch (step) {
    case UBX_STEP_CFG_PRT:
        *len = (uint16_t)sizeof(s_cfgPrtPayload);
        return s_cfgPrtPayload;
    case UBX_STEP_CFG_RATE: {
        int32_t navHz = 10;

        (void)paramGet("gps_ublox_nav_hz", &navHz);
        *len = ubxCfgBuildRate(s_stepPayload, (uint16_t)navHz);
        return s_stepPayload;
    }
    case UBX_STEP_CFG_SBAS: {
        int32_t mode = (int32_t)UBX_SBAS_NONE;

        (void)paramGet("gps_sbas_mode", &mode);
        *len = ubxCfgBuildSbas(s_stepPayload, (uint8_t)mode);
        return s_stepPayload;
    }
    case UBX_STEP_CFG_GNSS: {
        int32_t galileo = 0;
        int32_t beidou = 0;
        int32_t glonass = 0;

        (void)paramGet("gps_ublox_use_galileo", &galileo);
        (void)paramGet("gps_ublox_use_beidou", &beidou);
        (void)paramGet("gps_ublox_use_glonass", &glonass);
        *len = ubxCfgBuildGnss(s_stepPayload, galileo != 0, beidou != 0,
                               glonass != 0);
        return s_stepPayload;
    }
    case UBX_STEP_CFG_NAV5:
        *len = (uint16_t)sizeof(s_cfgNav5Payload);
        return s_cfgNav5Payload;
    case UBX_STEP_CFG_MSG_GGA:
        *len = (uint16_t)sizeof(s_cfgMsgGgaPayload);
        return s_cfgMsgGgaPayload;
    case UBX_STEP_CFG_MSG_RMC:
        *len = (uint16_t)sizeof(s_cfgMsgRmcPayload);
        return s_cfgMsgRmcPayload;
    default:
        *len = 0U;
        return NULL;
    }
}

static int buildFrame(uint8_t cls, uint8_t id, const uint8_t *payload,
                      uint16_t len, uint8_t *out, int cap)
{
    uint8_t ckA = 0U;
    uint8_t ckB = 0U;
    int pos = 0;

    if (out == NULL || cap < (int)(len + 8U) || len > UBX_MAX_PAYLOAD) {
        return 0;
    }
    out[pos++] = UBX_SYNC1;
    out[pos++] = UBX_SYNC2;
    out[pos++] = cls;
    out[pos++] = id;
    out[pos++] = (uint8_t)(len & 0xFFU);
    out[pos++] = (uint8_t)((len >> 8) & 0xFFU);
    if (len > 0U && payload != NULL) {
        memcpy(&out[pos], payload, len);
    }
    pos += (int)len;

    ckA = (uint8_t)(ckA + cls);
    ckB = (uint8_t)(ckB + ckA);
    ckA = (uint8_t)(ckA + id);
    ckB = (uint8_t)(ckB + ckA);
    ckA = (uint8_t)(ckA + (uint8_t)(len & 0xFFU));
    ckB = (uint8_t)(ckB + ckA);
    ckA = (uint8_t)(ckA + (uint8_t)((len >> 8) & 0xFFU));
    ckB = (uint8_t)(ckB + ckA);
    for (uint16_t i = 0U; i < len; i++) {
        ckA = (uint8_t)(ckA + payload[i]);
        ckB = (uint8_t)(ckB + ckA);
    }
    out[pos++] = ckA;
    out[pos++] = ckB;
    return pos;
}

static void sendCurrent(void)
{
    uint8_t frame[UBX_TX_MAX];
    uint16_t payloadLen = 0U;
    const uint8_t *payload = stepPayload(s_step, &payloadLen);
    int len = buildFrame(stepClass(s_step), stepId(s_step), payload,
                         payloadLen, frame, (int)sizeof(frame));

    if (len > 0) {
        (void)uartWriteGNSS(frame, len);
    }
    s_lastTxMs = platformMillis();
    s_needSend = false;
}

static void finishSequence(void)
{
    s_step = UBX_STEP_DONE;
    s_configured = true;
    s_active = false;
    s_needSend = false;
    s_event = UBX_EV_NONE;
    rxReset();
}

static void advanceStep(void)
{
    switch (s_step) {
    case UBX_STEP_MON_VER:
        s_step = UBX_STEP_CFG_PRT;
        break;
    case UBX_STEP_CFG_PRT:
        s_step = UBX_STEP_CFG_RATE;
        break;
    case UBX_STEP_CFG_RATE:
        s_step = UBX_STEP_CFG_SBAS;
        break;
    case UBX_STEP_CFG_SBAS:
        s_step = UBX_STEP_CFG_GNSS;
        break;
    case UBX_STEP_CFG_GNSS:
        s_step = UBX_STEP_CFG_NAV5;
        break;
    case UBX_STEP_CFG_NAV5:
        s_step = UBX_STEP_CFG_MSG_GGA;
        break;
    case UBX_STEP_CFG_MSG_GGA:
        s_step = UBX_STEP_CFG_MSG_RMC;
        break;
    case UBX_STEP_CFG_MSG_RMC:
        finishSequence();
        return;
    default:
        return;
    }
    s_retries = 0U;
    s_needSend = true;
    s_lastTxMs = platformMillis();
}

static void handleEvent(void)
{
    ubxEvent_t event = s_event;

    s_event = UBX_EV_NONE;
    if (!s_active) {
        return;
    }

    if (event == UBX_EV_VER_BAD) {
        gnssUbxAbort();
        return;
    }
    if (event == UBX_EV_NAK) {
        if (s_eventEchoClass == stepClass(s_step) &&
            s_eventEchoId == stepId(s_step)) {
            gnssUbxAbort();
        }
        return;
    }
    if (event == UBX_EV_ACK) {
        if (s_step != UBX_STEP_MON_VER &&
            s_eventEchoClass == stepClass(s_step) &&
            s_eventEchoId == stepId(s_step)) {
            advanceStep();
        }
        return;
    }
    if (event == UBX_EV_VER_OK && s_step == UBX_STEP_MON_VER) {
        advanceStep();
    }
}

/* Autobaud notice latch: one log while enabled, never per call. */
static bool s_autoBaudLogged;

bool gnssUbxInitFromParams(void)
{
    int32_t autoBaud = 0;
    int32_t autoConfig = 1;

    if (paramGet("gps_auto_baud", &autoBaud)) {
        if (autoBaud == 0) {
            s_autoBaudLogged = false;
        } else if (!s_autoBaudLogged) {
            s_autoBaudLogged = true;
            FC_LOG_INFO("gps: autobaud not implemented, using the port baud\n");
        }
    }

    if (paramGet("gps_auto_config", &autoConfig) && autoConfig == 0) {
        gnssUbxAbort();
        return false;
    }
    return gnssUbxStart();
}

bool gnssUbxStart(void)
{
    rxReset();
    s_event = UBX_EV_NONE;
    s_step = UBX_STEP_MON_VER;
    s_active = true;
    s_configured = false;
    s_needSend = true;
    s_retries = 0U;
    s_lastTxMs = platformMillis() - UBX_INTER_MESSAGE_MS;
    return true;
}

void gnssUbxProcess(void)
{
    uint32_t elapsed;

    if (!s_active || s_step >= UBX_STEP_DONE) {
        return;
    }

    if (s_event != UBX_EV_NONE) {
        handleEvent();
        return;
    }

    elapsed = (uint32_t)(platformMillis() - s_lastTxMs);
    if (s_needSend) {
        if (elapsed >= UBX_INTER_MESSAGE_MS) {
            sendCurrent();
        }
        return;
    }
    if (elapsed > UBX_STEP_TIMEOUT_MS) {
        if (s_retries < UBX_MAX_RETRIES) {
            s_retries++;
            sendCurrent();
        } else {
            gnssUbxAbort();
        }
    }
}

bool gnssUbxIsConfigured(void)
{
    return s_configured;
}

void gnssUbxAbort(void)
{
    s_active = false;
    s_configured = false;
    s_needSend = false;
    s_step = UBX_STEP_ABORTED;
    s_event = UBX_EV_NONE;
    rxReset();
}

int gnssUbxFeedBytes(const uint8_t *data, int len)
{
    if (data == NULL || len <= 0) {
        return 0;
    }
    for (int i = 0; i < len; i++) {
        rxByte(data[i]);
    }
    return len;
}
