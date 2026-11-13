/*
 * UBX version-aware auto-configuration.
 *
 * Reference: iNav 8.0 src/main/io/gps_ublox.c:896-1135 (CFG sequence),
 * 1180-1240 (MON-VER/MON-GNSS polling) and gps_ublox.h:32-37.
 *
 * Two phases: detect the hardware/protocol version (MON-VER, then MON-GNSS on
 * M8+), then run the fixed CFG sequence one message per ACK.  ACK/NAK frames
 * are owned by ubx_parse.c; this file never parses UBX bytes.
 */

#include "nav/ubx_cfg.h"

#include "config/param.h"
#include "nav/gnss_uart.h"
#include "nav/ubx_parse.h"
#include "platform.h"

#include <stddef.h>
#include <string.h>

#define UBX_SYNC1 0xB5U
#define UBX_SYNC2 0x62U

#define UBX_CLASS_NAV 0x01U
#define UBX_CLASS_CFG 0x06U
#define UBX_CLASS_MON 0x0AU

#define UBX_ID_CFG_MSG   0x01U
#define UBX_ID_CFG_RATE  0x08U
#define UBX_ID_CFG_SBAS  0x16U
#define UBX_ID_CFG_GNSS  0x3EU
#define UBX_ID_CFG_NAV5  0x24U
#define UBX_ID_CFG_VALSET 0x8AU
#define UBX_ID_MON_VER   0x04U
#define UBX_ID_MON_GNSS  0x28U

#define UBX_NAV_ID_POSLLH 0x02U
#define UBX_NAV_ID_STATUS 0x03U
#define UBX_NAV_ID_SOL    0x06U
#define UBX_NAV_ID_PVT    0x07U
#define UBX_NAV_ID_VELNED 0x12U
#define UBX_NAV_ID_TIMEUTC 0x21U
#define UBX_NAV_ID_SVINFO 0x30U
#define UBX_NAV_ID_NAV_SAT 0x35U

#define UBX_MAX_PAYLOAD 128U
#define UBX_TX_MAX (6U + UBX_MAX_PAYLOAD + 2U)
#define UBX_CFG_TIMEOUT_MS 500U
#define UBX_CAPA_INTERVAL_MS 5000U
#define UBX_INTER_MESSAGE_MS 20U
#define UBX_VERSION_RETRIES 3U

#define UBX_MSG_NMEA_CLASS 0xF0U
#define UBX_MSG_NMEA_GGA 0x00U
#define UBX_MSG_NMEA_GLL 0x01U
#define UBX_MSG_NMEA_GSA 0x02U
#define UBX_MSG_NMEA_GSV 0x03U
#define UBX_MSG_NMEA_RMC 0x04U
#define UBX_MSG_NMEA_VGS 0x05U

#define UBX_NAV5_DYN_AIRBORNE_2G 7U
#define UBX_FIXMODE_AUTO 3U
#define UBX_RATE_MIN_HZ 5U
#define UBX_RATE_MAX_HZ 200U
#define UBX_RATE_NAV_CYCLES 1U
#define UBX_RATE_TIME_REF_GPS 1U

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
#define UBX_GNSS_BLOCK_LEN 8U
#define UBX_GNSS_ENABLE 0x00000001UL
#define UBX_GNSS_SIG_CFG_L1 0x00010000UL
#define UBX_GNSS_ID_SBAS 1U
#define UBX_GNSS_ID_GALILEO 2U
#define UBX_GNSS_ID_BEIDOU 3U
#define UBX_GNSS_ID_GLONASS 6U

/* UBX key IDs, iNav gps_ublox.h:73-108. */
#define KEY_DYNMODEL  0x20110021UL
#define KEY_FIXMODE   0x20110011UL
#define KEY_NMEA_GGA  0x209100BBUL
#define KEY_NMEA_GLL  0x209100CAUL
#define KEY_NMEA_GSA  0x209100C0UL
#define KEY_NMEA_RMC  0x209100ACUL
#define KEY_NMEA_VTG  0x209100B1UL
#define KEY_POSLLH    0x2091002AUL
#define KEY_STATUS    0x2091001BUL
#define KEY_VELNED    0x20910043UL
#define KEY_TIMEUTC   0x2091005CUL
#define KEY_PVT       0x20910007UL
#define KEY_NAV_SIG   0x20910346UL
#define KEY_NAV_SAT   0x20910016UL
#define KEY_RATE_MEAS 0x30210001UL
#define KEY_RATE_NAV  0x30210002UL
#define KEY_SBAS_ENA  0x10310020UL
#define KEY_SBAS_L1   0x10310005UL
#define KEY_GAL_ENA   0x10310021UL
#define KEY_GAL_E1    0x10310007UL
#define KEY_BDS_ENA   0x10310022UL
#define KEY_BDS_B1    0x1031000DUL
#define KEY_BDS_B1C   0x1031000FUL
#define KEY_QZSS_ENA  0x10310024UL
#define KEY_QZSS_L1CA 0x10310012UL
#define KEY_QZSS_L1S  0x10310014UL
#define KEY_GLO_ENA   0x10310025UL
#define KEY_GLO_L1    0x10310018UL

typedef enum {
    UBX_RUNTIME_IDLE = 0,
    UBX_RUNTIME_VERSION,
    UBX_RUNTIME_GNSS
} ubxRuntimePoll_t;

typedef enum {
    UBX_PHASE_IDLE = 0,
    UBX_PHASE_VERSION,
    UBX_PHASE_CAPABILITY,
    UBX_PHASE_CONFIG,
    UBX_PHASE_DONE,
    UBX_PHASE_ABORTED
} ubxPhase_t;

typedef enum {
    UBX_STEP_DYN = 0,
    UBX_STEP_NMEA_VALSET,
    UBX_STEP_NMEA_GGA,
    UBX_STEP_NMEA_GLL,
    UBX_STEP_NMEA_GSA,
    UBX_STEP_NMEA_GSV,
    UBX_STEP_NMEA_RMC,
    UBX_STEP_NMEA_VGS,
    UBX_STEP_UBX_VALSET,
    UBX_STEP_UBX_POSLLH,
    UBX_STEP_UBX_STATUS,
    UBX_STEP_UBX_SOL,
    UBX_STEP_UBX_VELNED,
    UBX_STEP_UBX_TIMEUTC,
    UBX_STEP_UBX_SVINFO,
    UBX_STEP_UBX_PVT,
    UBX_STEP_UBX_NAV_SAT,
    UBX_STEP_RATE,
    UBX_STEP_RATE_FALLBACK,
    UBX_STEP_SBAS,
    UBX_STEP_GNSS,
    UBX_STEP_COMPLETE
} ubxStep_t;

static const uint8_t s_cfgNav5Payload[36] = {
    0x01U, 0x00U,
    UBX_NAV5_DYN_AIRBORNE_2G, UBX_FIXMODE_AUTO
};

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

/* iNav gps.h:78-84 dynModel_e to UBX_DYNMODEL_* (gps_ublox.h:44-55). */
static const uint8_t s_dynModelMap[7] = {3U, 4U, 6U, 7U, 8U, 5U, 11U};

static uint8_t s_stepPayload[UBX_MAX_PAYLOAD];
static ubxPhase_t s_phase;
static ubxStep_t s_step;
static bool s_configured;
static bool s_needSend;
static bool s_awaitingAck;
static uint32_t s_lastTxMs;
static uint8_t s_retries;
static uint32_t s_lastCapaPollMs;
static ubxRuntimePoll_t s_runtimePoll;
static uint32_t s_runtimePollTxMs;

static bool s_valset;
static bool s_m8;
static uint16_t s_hwVersion;

static uint8_t stepClass(ubxStep_t step)
{
    switch (step) {
    case UBX_STEP_DYN:
        return s_valset ? UBX_CLASS_CFG : UBX_CLASS_CFG;
    case UBX_STEP_NMEA_VALSET:
    case UBX_STEP_UBX_VALSET:
    case UBX_STEP_RATE:
    case UBX_STEP_RATE_FALLBACK:
    case UBX_STEP_GNSS:
        return UBX_CLASS_CFG;
    case UBX_STEP_NMEA_GGA:
    case UBX_STEP_NMEA_GLL:
    case UBX_STEP_NMEA_GSA:
    case UBX_STEP_NMEA_GSV:
    case UBX_STEP_NMEA_RMC:
    case UBX_STEP_NMEA_VGS:
    case UBX_STEP_SBAS:
        return UBX_CLASS_CFG;
    case UBX_STEP_UBX_POSLLH:
    case UBX_STEP_UBX_STATUS:
    case UBX_STEP_UBX_SOL:
    case UBX_STEP_UBX_VELNED:
    case UBX_STEP_UBX_TIMEUTC:
    case UBX_STEP_UBX_SVINFO:
    case UBX_STEP_UBX_PVT:
    case UBX_STEP_UBX_NAV_SAT:
        return UBX_CLASS_CFG;
    default:
        return 0U;
    }
}

static uint8_t stepId(ubxStep_t step)
{
    switch (step) {
    case UBX_STEP_DYN:
        return s_valset ? UBX_ID_CFG_VALSET : UBX_ID_CFG_NAV5;
    case UBX_STEP_NMEA_VALSET:
    case UBX_STEP_UBX_VALSET:
        return UBX_ID_CFG_VALSET;
    case UBX_STEP_RATE:
    case UBX_STEP_RATE_FALLBACK:
        return s_valset ? UBX_ID_CFG_VALSET : UBX_ID_CFG_RATE;
    case UBX_STEP_GNSS:
        return (s_valset && s_hwVersion >= UBX_HW_VERSION_M10)
                   ? UBX_ID_CFG_VALSET
                   : UBX_ID_CFG_GNSS;
    case UBX_STEP_NMEA_GGA:
    case UBX_STEP_NMEA_GLL:
    case UBX_STEP_NMEA_GSA:
    case UBX_STEP_NMEA_GSV:
    case UBX_STEP_NMEA_RMC:
    case UBX_STEP_NMEA_VGS:
    case UBX_STEP_UBX_POSLLH:
    case UBX_STEP_UBX_STATUS:
    case UBX_STEP_UBX_SOL:
    case UBX_STEP_UBX_VELNED:
    case UBX_STEP_UBX_TIMEUTC:
    case UBX_STEP_UBX_SVINFO:
    case UBX_STEP_UBX_PVT:
    case UBX_STEP_UBX_NAV_SAT:
        return UBX_ID_CFG_MSG;
    case UBX_STEP_SBAS:
        return UBX_ID_CFG_SBAS;
    default:
        return 0U;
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

/* iNav configureGNSS(): SBAS always, then capability-gated constellations. */
uint16_t ubxCfgBuildGnss(uint8_t *out, bool galileo, bool beidou,
                         bool glonass, uint8_t supportedMask)
{
    uint16_t pos = 0U;
    bool sbas = false;
    uint8_t blocks = 1U;
    int32_t mode = (int32_t)UBX_SBAS_NONE;

    if (out == NULL) {
        return 0U;
    }
    (void)paramGet("gps_sbas_mode", &mode);
    sbas = mode != (int32_t)UBX_SBAS_NONE;

    out[pos++] = UBX_GNSS_MSG_VER;
    out[pos++] = UBX_GNSS_TRK_CH_HW_UNSET;
    out[pos++] = UBX_GNSS_TRK_CH_USE_HW_MAX;
    out[pos++] = 0U;
    pos = (uint16_t)(pos + gnssBlock(&out[pos], UBX_GNSS_ID_SBAS,
                                     sbas ? 1U : 0U, 3U, sbas));
    if ((supportedMask & UBX_CAP_GALILEO) != 0U && galileo) {
        pos = (uint16_t)(pos + gnssBlock(&out[pos], UBX_GNSS_ID_GALILEO,
                                         4U, 8U, true));
        blocks++;
    }
    if ((supportedMask & UBX_CAP_BEIDOU) != 0U && beidou) {
        pos = (uint16_t)(pos + gnssBlock(&out[pos], UBX_GNSS_ID_BEIDOU,
                                         4U, 8U, true));
        blocks++;
    }
    if ((supportedMask & UBX_CAP_GLONASS) != 0U && glonass) {
        pos = (uint16_t)(pos + gnssBlock(&out[pos], UBX_GNSS_ID_GLONASS,
                                         4U, 8U, true));
        blocks++;
    }
    out[3] = blocks;
    return pos;
}

static uint16_t valsetHeader(uint8_t *out)
{
    out[0] = 1U; /* version */
    out[1] = 1U; /* layers: RAM */
    out[2] = 0U;
    out[3] = 0U;
    return 4U;
}

static uint16_t valsetU8(uint8_t *out, const uint32_t *keys,
                         const uint8_t *values, uint8_t count)
{
    uint16_t pos = valsetHeader(out);

    for (uint8_t i = 0U; i < count; i++) {
        out[pos++] = (uint8_t)(keys[i] & 0xFFU);
        out[pos++] = (uint8_t)((keys[i] >> 8) & 0xFFU);
        out[pos++] = (uint8_t)((keys[i] >> 16) & 0xFFU);
        out[pos++] = (uint8_t)((keys[i] >> 24) & 0xFFU);
        out[pos++] = values[i];
    }
    return pos;
}

static uint16_t valsetU2(uint8_t *out, const uint32_t *keys,
                         const uint16_t *values, uint8_t count)
{
    uint16_t pos = valsetHeader(out);

    for (uint8_t i = 0U; i < count; i++) {
        out[pos++] = (uint8_t)(keys[i] & 0xFFU);
        out[pos++] = (uint8_t)((keys[i] >> 8) & 0xFFU);
        out[pos++] = (uint8_t)((keys[i] >> 16) & 0xFFU);
        out[pos++] = (uint8_t)((keys[i] >> 24) & 0xFFU);
        out[pos++] = (uint8_t)(values[i] & 0xFFU);
        out[pos++] = (uint8_t)((values[i] >> 8) & 0xFFU);
    }
    return pos;
}

static uint16_t buildCfgMsg(uint8_t *out, uint8_t cls, uint8_t id,
                            uint8_t rate)
{
    out[0] = cls;
    out[1] = id;
    out[2] = rate;
    return 3U;
}

static uint16_t dynModelValue(void)
{
    int32_t model = 3;

    (void)paramGet("gps_dyn_model", &model);
    if (model < 0 || model > 6) {
        model = 3;
    }
    return s_dynModelMap[model];
}

static uint16_t buildDyn(uint8_t *out)
{
    if (s_valset) {
        const uint32_t keys[2] = {KEY_DYNMODEL, KEY_FIXMODE};
        const uint8_t values[2] = {(uint8_t)dynModelValue(), UBX_FIXMODE_AUTO};

        return valsetU8(out, keys, values, 2U);
    }
    memcpy(out, s_cfgNav5Payload, sizeof(s_cfgNav5Payload));
    out[2] = (uint8_t)dynModelValue();
    return (uint16_t)sizeof(s_cfgNav5Payload);
}

static uint16_t buildNmeaValset(uint8_t *out)
{
    const uint32_t keys[5] = {KEY_NMEA_GGA, KEY_NMEA_GLL, KEY_NMEA_GSA,
                              KEY_NMEA_RMC, KEY_NMEA_VTG};
    const uint8_t values[5] = {0U, 0U, 0U, 0U, 0U};

    return valsetU8(out, keys, values, 5U);
}

static uint16_t buildUbxValset(uint8_t *out)
{
    const uint32_t keys[7] = {KEY_POSLLH, KEY_STATUS, KEY_VELNED,
                              KEY_TIMEUTC, KEY_PVT, KEY_NAV_SIG, KEY_NAV_SAT};
    const uint8_t values[7] = {0U, 0U, 0U, 0U, 1U, 1U, 0U};

    return valsetU8(out, keys, values, 7U);
}

static uint16_t buildRate(uint8_t *out, uint16_t navHz)
{
    uint16_t measRate;

    if (navHz < UBX_RATE_MIN_HZ) {
        navHz = UBX_RATE_MIN_HZ;
    } else if (navHz > UBX_RATE_MAX_HZ) {
        navHz = UBX_RATE_MAX_HZ;
    }
    measRate = (uint16_t)(1000U / navHz);

    if (s_valset) {
        const uint32_t keys[2] = {KEY_RATE_MEAS, KEY_RATE_NAV};
        const uint16_t values[2] = {measRate, 1U};

        return valsetU2(out, keys, values, 2U);
    }
    return ubxCfgBuildRate(out, navHz);
}

static uint16_t buildSbas(uint8_t *out)
{
    int32_t mode = (int32_t)UBX_SBAS_NONE;

    (void)paramGet("gps_sbas_mode", &mode);
    return ubxCfgBuildSbas(out, (uint8_t)mode);
}

static bool paramBool(const char *name)
{
    int32_t value = 0;

    (void)paramGet(name, &value);
    return value != 0;
}

/* iNav configureGNSS10(): 12 keys, SBAS from gps_sbas_mode, no capability gating. */
uint16_t ubxCfgBuildGnss10(uint8_t *out, bool galileo, bool beidou,
                           bool glonass)
{
    bool sbas = false;
    int32_t mode = (int32_t)UBX_SBAS_NONE;
    const uint32_t keys[12] = {
        KEY_SBAS_ENA, KEY_SBAS_L1, KEY_GAL_ENA, KEY_GAL_E1,
        KEY_BDS_ENA, KEY_BDS_B1, KEY_BDS_B1C, KEY_QZSS_ENA,
        KEY_QZSS_L1CA, KEY_QZSS_L1S, KEY_GLO_ENA, KEY_GLO_L1};
    uint8_t values[12];

    if (out == NULL) {
        return 0U;
    }
    (void)paramGet("gps_sbas_mode", &mode);
    sbas = mode != (int32_t)UBX_SBAS_NONE;

    values[0] = sbas ? 1U : 0U;
    values[1] = sbas ? 1U : 0U;
    values[2] = galileo ? 1U : 0U;
    values[3] = galileo ? 1U : 0U;
    values[4] = beidou ? 1U : 0U;
    values[5] = (beidou && !glonass) ? 1U : 0U;
    values[6] = (beidou && glonass) ? 1U : 0U;
    values[7] = 1U;
    values[8] = 1U;
    values[9] = 1U;
    values[10] = glonass ? 1U : 0U;
    values[11] = glonass ? 1U : 0U;
    return valsetU8(out, keys, values, 12U);
}

static uint16_t buildGnss(uint8_t *out)
{
    bool galileo = paramBool("gps_ublox_use_galileo");
    bool beidou = paramBool("gps_ublox_use_beidou");
    bool glonass = paramBool("gps_ublox_use_glonass");

    if (s_valset && s_hwVersion >= UBX_HW_VERSION_M10) {
        return ubxCfgBuildGnss10(out, galileo, beidou, glonass);
    }
    return ubxCfgBuildGnss(out, galileo, beidou, glonass,
                           ubxParseGnssSupportedMask());
}

static uint16_t buildStepPayload(ubxStep_t step)
{
    int32_t navHz = 10;

    switch (step) {
    case UBX_STEP_DYN:
        return buildDyn(s_stepPayload);
    case UBX_STEP_NMEA_VALSET:
        return buildNmeaValset(s_stepPayload);
    case UBX_STEP_NMEA_GGA:
        return buildCfgMsg(s_stepPayload, UBX_MSG_NMEA_CLASS,
                           UBX_MSG_NMEA_GGA, 0U);
    case UBX_STEP_NMEA_GLL:
        return buildCfgMsg(s_stepPayload, UBX_MSG_NMEA_CLASS,
                           UBX_MSG_NMEA_GLL, 0U);
    case UBX_STEP_NMEA_GSA:
        return buildCfgMsg(s_stepPayload, UBX_MSG_NMEA_CLASS,
                           UBX_MSG_NMEA_GSA, 0U);
    case UBX_STEP_NMEA_GSV:
        return buildCfgMsg(s_stepPayload, UBX_MSG_NMEA_CLASS,
                           UBX_MSG_NMEA_GSV, 0U);
    case UBX_STEP_NMEA_RMC:
        return buildCfgMsg(s_stepPayload, UBX_MSG_NMEA_CLASS,
                           UBX_MSG_NMEA_RMC, 0U);
    case UBX_STEP_NMEA_VGS:
        return buildCfgMsg(s_stepPayload, UBX_MSG_NMEA_CLASS,
                           UBX_MSG_NMEA_VGS, 0U);
    case UBX_STEP_UBX_VALSET:
        return buildUbxValset(s_stepPayload);
    case UBX_STEP_UBX_POSLLH:
    case UBX_STEP_UBX_STATUS:
    case UBX_STEP_UBX_SOL:
    case UBX_STEP_UBX_VELNED:
    case UBX_STEP_UBX_TIMEUTC:
    case UBX_STEP_UBX_SVINFO:
    case UBX_STEP_UBX_PVT:
    case UBX_STEP_UBX_NAV_SAT: {
        uint8_t id = UBX_NAV_ID_POSLLH;
        uint8_t rate = 0U;

        if (step == UBX_STEP_UBX_STATUS) {
            id = UBX_NAV_ID_STATUS;
        } else if (step == UBX_STEP_UBX_SOL) {
            id = UBX_NAV_ID_SOL;
        } else if (step == UBX_STEP_UBX_VELNED) {
            id = UBX_NAV_ID_VELNED;
        } else if (step == UBX_STEP_UBX_TIMEUTC) {
            id = UBX_NAV_ID_TIMEUTC;
        } else if (step == UBX_STEP_UBX_SVINFO) {
            id = UBX_NAV_ID_SVINFO;
        } else if (step == UBX_STEP_UBX_PVT) {
            id = UBX_NAV_ID_PVT;
        } else if (step == UBX_STEP_UBX_NAV_SAT) {
            id = UBX_NAV_ID_NAV_SAT;
        }
        if (!s_m8 && step == UBX_STEP_UBX_POSLLH) {
            rate = 1U;
        } else if (!s_m8 && step == UBX_STEP_UBX_STATUS) {
            rate = 1U;
        } else if (!s_m8 && step == UBX_STEP_UBX_SOL) {
            rate = 1U;
        } else if (!s_m8 && step == UBX_STEP_UBX_VELNED) {
            rate = 1U;
        } else if (!s_m8 && step == UBX_STEP_UBX_TIMEUTC) {
            rate = 10U;
        } else if (step == UBX_STEP_UBX_PVT) {
            rate = 1U;
        } else if (step == UBX_STEP_UBX_NAV_SAT) {
            rate = 1U;
        }
        return buildCfgMsg(s_stepPayload, UBX_CLASS_NAV, id, rate);
    }
    case UBX_STEP_RATE:
    case UBX_STEP_RATE_FALLBACK:
        (void)paramGet("gps_ublox_nav_hz", &navHz);
        if (step == UBX_STEP_RATE_FALLBACK ||
            s_hwVersion < UBX_HW_VERSION_M7) {
            navHz = 5;
        }
        return buildRate(s_stepPayload, (uint16_t)navHz);
    case UBX_STEP_SBAS:
        return buildSbas(s_stepPayload);
    case UBX_STEP_GNSS:
        return buildGnss(s_stepPayload);
    default:
        return 0U;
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

    for (int i = 2; i < pos; i++) {
        ckA = (uint8_t)(ckA + out[i]);
        ckB = (uint8_t)(ckB + ckA);
    }
    out[pos++] = ckA;
    out[pos++] = ckB;
    return pos;
}

static void sendFrame(uint8_t cls, uint8_t id, const uint8_t *payload,
                      uint16_t len)
{
    uint8_t frame[UBX_TX_MAX];
    int frameLen = buildFrame(cls, id, payload, len, frame, (int)sizeof(frame));

    if (frameLen > 0) {
        (void)uartWriteGNSS(frame, frameLen);
    }
    s_lastTxMs = platformMillis();
}

static void sendPoll(uint8_t id)
{
    sendFrame(UBX_CLASS_MON, id, NULL, 0U);
}

static void sendCurrentStep(void)
{
    uint16_t len = buildStepPayload(s_step);

    sendFrame(stepClass(s_step), stepId(s_step), s_stepPayload, len);
    s_needSend = false;
    s_awaitingAck = true;
    s_retries = 0U;
}

static ubxStep_t nextStep(ubxStep_t step)
{
    switch (step) {
    case UBX_STEP_DYN:
        return s_valset ? UBX_STEP_NMEA_VALSET : UBX_STEP_NMEA_GGA;
    case UBX_STEP_NMEA_VALSET:
        return s_valset ? UBX_STEP_UBX_VALSET : UBX_STEP_UBX_POSLLH;
    case UBX_STEP_NMEA_GGA:
        return UBX_STEP_NMEA_GLL;
    case UBX_STEP_NMEA_GLL:
        return UBX_STEP_NMEA_GSA;
    case UBX_STEP_NMEA_GSA:
        return UBX_STEP_NMEA_GSV;
    case UBX_STEP_NMEA_GSV:
        return UBX_STEP_NMEA_RMC;
    case UBX_STEP_NMEA_RMC:
        return UBX_STEP_NMEA_VGS;
    case UBX_STEP_NMEA_VGS:
        return s_valset ? UBX_STEP_UBX_VALSET : UBX_STEP_UBX_POSLLH;
    case UBX_STEP_UBX_VALSET:
        return UBX_STEP_RATE;
    case UBX_STEP_UBX_POSLLH:
        return UBX_STEP_UBX_STATUS;
    case UBX_STEP_UBX_STATUS:
        return UBX_STEP_UBX_SOL;
    case UBX_STEP_UBX_SOL:
        return UBX_STEP_UBX_VELNED;
    case UBX_STEP_UBX_VELNED:
        return UBX_STEP_UBX_TIMEUTC;
    case UBX_STEP_UBX_TIMEUTC:
        return UBX_STEP_UBX_SVINFO;
    case UBX_STEP_UBX_SVINFO:
        return s_m8 ? UBX_STEP_UBX_PVT : UBX_STEP_RATE;
    case UBX_STEP_UBX_PVT:
        return UBX_STEP_UBX_NAV_SAT;
    case UBX_STEP_UBX_NAV_SAT:
        return UBX_STEP_RATE;
    case UBX_STEP_RATE:
        return UBX_STEP_SBAS;
    case UBX_STEP_RATE_FALLBACK:
        return UBX_STEP_SBAS;
    case UBX_STEP_SBAS:
        return s_hwVersion >= UBX_HW_VERSION_M8 ? UBX_STEP_GNSS
                                                   : UBX_STEP_COMPLETE;
    case UBX_STEP_GNSS:
        return UBX_STEP_COMPLETE;
    default:
        return UBX_STEP_COMPLETE;
    }
}

static void enterConfig(void)
{
    s_hwVersion = ubxParseHwVersion();
    s_valset = ubxParseProtocolMajor() > 23 ||
               (ubxParseProtocolMajor() == 23 &&
                ubxParseProtocolMinor() > 1);
    s_m8 = ubxParseProtocolMajor() >= 15;
    s_phase = UBX_PHASE_CONFIG;
    s_step = UBX_STEP_DYN;
    s_needSend = true;
    s_awaitingAck = false;
    s_retries = 0U;
}

static void finishSequence(void)
{
    s_phase = UBX_PHASE_DONE;
    s_configured = true;
    s_needSend = false;
    s_awaitingAck = false;
    s_lastCapaPollMs = platformMillis();
}

static void resetGnssParams(void)
{
    int32_t applied = 0;

    (void)paramSet("gps_ublox_use_galileo", 0, &applied);
    (void)paramSet("gps_ublox_use_beidou", 0, &applied);
    (void)paramSet("gps_ublox_use_glonass", 0, &applied);
}

static void handleAck(void)
{
    uint8_t cls = 0U;
    uint8_t id = 0U;
    bool nak = false;

    while (ubxParseTakeAck(&cls, &id, &nak)) {
        if (s_phase != UBX_PHASE_CONFIG || !s_awaitingAck) {
            continue;
        }
        if (cls != stepClass(s_step) || id != stepId(s_step)) {
            continue;
        }
        s_awaitingAck = false;
        if (nak) {
            if (s_step == UBX_STEP_RATE) {
                s_step = UBX_STEP_RATE_FALLBACK;
                s_needSend = true;
                continue;
            }
            if (s_step == UBX_STEP_GNSS) {
                resetGnssParams();
                s_step = UBX_STEP_COMPLETE;
                finishSequence();
                return;
            }
            if (s_step == UBX_STEP_SBAS) {
                s_step = nextStep(s_step);
                s_needSend = true;
                continue;
            }
            finishSequence();
            return;
        }
        if (s_step == UBX_STEP_RATE && s_hwVersion < UBX_HW_VERSION_M7) {
            int32_t applied = 0;

            (void)paramSet("gps_ublox_nav_hz", 10, &applied);
        }
        s_step = nextStep(s_step);
        s_needSend = true;
    }
}

bool gnssUbxInitFromParams(void)
{
    int32_t autoConfig = 1;

    if (paramGet("gps_auto_config", &autoConfig) && autoConfig == 0) {
        gnssUbxAbort();
        return false;
    }
    return gnssUbxStart();
}

bool gnssUbxStart(void)
{
    uint8_t cls;
    uint8_t id;
    bool nak;

    ubxParseReset();
    while (ubxParseTakeAck(&cls, &id, &nak)) {
    }

    s_phase = UBX_PHASE_VERSION;
    s_step = UBX_STEP_COMPLETE;
    s_configured = false;
    s_needSend = true;
    s_awaitingAck = false;
    s_retries = 0U;
    s_valset = false;
    s_m8 = false;
    s_hwVersion = UBX_HW_VERSION_UNKNOWN;
    s_lastTxMs = platformMillis() - UBX_INTER_MESSAGE_MS;
    s_lastCapaPollMs = platformMillis();
    s_runtimePoll = UBX_RUNTIME_IDLE;
    s_runtimePollTxMs = 0U;
    return true;
}

static void processVersionPhase(void)
{
    uint32_t elapsed = (uint32_t)(platformMillis() - s_lastTxMs);

    if (s_needSend) {
        if (elapsed >= UBX_INTER_MESSAGE_MS) {
            sendPoll(UBX_ID_MON_VER);
            s_needSend = false;
            s_awaitingAck = true;
        }
        return;
    }
    if (ubxParseHwVersion() != UBX_HW_VERSION_UNKNOWN) {
        s_awaitingAck = false;
        if (ubxParseHwVersion() > UBX_HW_VERSION_M7) {
            s_phase = UBX_PHASE_CAPABILITY;
            s_needSend = true;
            s_lastTxMs = platformMillis() - UBX_INTER_MESSAGE_MS;
            s_retries = 0U;
        } else {
            enterConfig();
        }
        return;
    }
    if (elapsed > UBX_CFG_TIMEOUT_MS) {
        if (s_retries < UBX_VERSION_RETRIES) {
            s_retries++;
            s_lastTxMs = platformMillis() - UBX_INTER_MESSAGE_MS;
            s_needSend = true;
        } else {
            gnssUbxAbort();
        }
    }
}

static void processCapabilityPhase(void)
{
    uint32_t elapsed = (uint32_t)(platformMillis() - s_lastTxMs);

    if (s_needSend) {
        if (elapsed >= UBX_INTER_MESSAGE_MS) {
            sendPoll(UBX_ID_MON_GNSS);
            s_needSend = false;
            s_awaitingAck = true;
        }
        return;
    }
    if (ubxParseCapMaxGnss() != 0U) {
        s_awaitingAck = false;
        enterConfig();
        return;
    }
    if (elapsed > UBX_CFG_TIMEOUT_MS) {
        if (s_retries < UBX_VERSION_RETRIES) {
            s_retries++;
            s_lastTxMs = platformMillis() - UBX_INTER_MESSAGE_MS;
            s_needSend = true;
        } else {
            gnssUbxAbort();
        }
    }
}

static void processConfigPhase(void)
{
    uint32_t elapsed;

    if (s_needSend) {
        elapsed = (uint32_t)(platformMillis() - s_lastTxMs);
        if (elapsed >= UBX_INTER_MESSAGE_MS) {
            if (s_step == UBX_STEP_COMPLETE) {
                finishSequence();
                return;
            }
            sendCurrentStep();
        }
        return;
    }
    if (!s_awaitingAck) {
        return;
    }
    elapsed = (uint32_t)(platformMillis() - s_lastTxMs);
    if (elapsed > UBX_CFG_TIMEOUT_MS) {
        gnssUbxAbort();
    }
}

static void runtimeCapabilityPoll(void)
{
    uint32_t now = platformMillis();
    uint32_t elapsed;

    if (!s_configured) {
        return;
    }

    switch (s_runtimePoll) {
    case UBX_RUNTIME_VERSION:
        elapsed = (uint32_t)(now - s_runtimePollTxMs);
        if (ubxParseHwVersion() != UBX_HW_VERSION_UNKNOWN ||
            elapsed >= UBX_CFG_TIMEOUT_MS) {
            sendPoll(UBX_ID_MON_GNSS);
            s_runtimePollTxMs = now;
            s_runtimePoll = UBX_RUNTIME_GNSS;
        }
        return;
    case UBX_RUNTIME_GNSS:
        elapsed = (uint32_t)(now - s_runtimePollTxMs);
        if (ubxParseCapMaxGnss() != 0U || elapsed >= UBX_CFG_TIMEOUT_MS) {
            s_runtimePoll = UBX_RUNTIME_IDLE;
        }
        return;
    default:
        break;
    }

    if ((uint32_t)(now - s_lastCapaPollMs) < UBX_CAPA_INTERVAL_MS) {
        return;
    }
    s_lastCapaPollMs = now;
    s_runtimePollTxMs = now;
    if (ubxParseHwVersion() == UBX_HW_VERSION_UNKNOWN) {
        sendPoll(UBX_ID_MON_VER);
        s_runtimePoll = UBX_RUNTIME_VERSION;
    } else {
        sendPoll(UBX_ID_MON_GNSS);
        s_runtimePoll = UBX_RUNTIME_GNSS;
    }
}

void gnssUbxProcess(void)
{
    handleAck();

    switch (s_phase) {
    case UBX_PHASE_VERSION:
        processVersionPhase();
        break;
    case UBX_PHASE_CAPABILITY:
        processCapabilityPhase();
        break;
    case UBX_PHASE_CONFIG:
        processConfigPhase();
        break;
    case UBX_PHASE_DONE:
        runtimeCapabilityPoll();
        break;
    default:
        break;
    }
}

bool gnssUbxIsConfigured(void)
{
    return s_configured;
}

void gnssUbxAbort(void)
{
    s_configured = false;
    s_needSend = false;
    s_awaitingAck = false;
    s_phase = UBX_PHASE_ABORTED;
    s_step = UBX_STEP_COMPLETE;
}
