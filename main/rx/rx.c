/*
 * Receiver provider dispatch and two-instance hot standby.
 *
 * serialRxInit() and rxRuntimeConfig follow iNav 7.1.0-RC1
 * (inav-6.0/src/main/rx/rx.c:183-265): the provider is selected by a switch
 * and its init installs rcReadRawFn / rcFrameStatusFn / rcProcessFrameFn on
 * the runtime.  rxUpdateCheck() and the selection loop follow the local fork
 * (/home/felix/Downloads/inav src/main/rx/rx.c:522-660, 720-780): one
 * rxRuntimeConfig_t per instance, a failsafe-channel window and a 200 ms
 * anti-flap guard before a lower-priority instance may take over.
 *
 * The fork looks up a free serial port inside each protocol init.  Here the
 * instance-to-UART binding is explicit: rxApplyConfig() collects every
 * PORT_FUNCTION_SERIAL_RX port from the resolved portConfig_t and assigns
 * instance 0 to the lowest identifier, instance 1 to the next one.
 */

#include "rx/rx.h"

#include "config/param_defaults.h"
#include "config/pg.h"
#include "config/port_config_defaults.h"
#include "fc/hil.h"
#include "fc_log.h"
#include "platform.h"
#include "rc/failsafe.h"
#include "rx/rx_jetiexbus.h"
#include "uart/serial_port.h"
#include "uart/uart_config.h"

#include <string.h>

bool crsfRxInit(const rxConfig_t *cfg, rxRuntimeConfig_t *runtime);
bool ibusRxInit(const rxConfig_t *cfg, rxRuntimeConfig_t *runtime);
bool sbusRxInit(const rxConfig_t *cfg, rxRuntimeConfig_t *runtime);

extern bool paramGet(const char *name, int32_t *value) __attribute__((weak));
/* Host fixtures that link rx.c without config/pg.c keep the raw channels. */
extern const rxInputConfig_t *rxInputConfigGet(void) __attribute__((weak));
/*
 * IBUS measurement refresh is owned by the RX service that parses the slave,
 * not by the accessory IBUS_MASTER.  iNav responds to iBUS telemetry from
 * TASK_TELEMETRY rescheduled to 500 us while it is enabled
 * (telemetry/ibus.c:296); this scheduler caps at 1000 Hz, so the 1 kHz
 * rx-ibus service is the closest supported rate.  Weak so RX-only host
 * binaries can omit the bridge.
 */
extern void ibusTelemetryProcess(void) __attribute__((weak));
extern uint32_t ibusSlaveRequestCountGet(void) __attribute__((weak));

static int32_t readRxParam(const char *name, int32_t fallback)
{
    int32_t value = fallback;

    if (paramGet != NULL) {
        (void)paramGet(name, &value);
    }
    return value;
}

/* iNav selects rxConfig()->receiverType before touching a provider. */
static rxReceiverType_e readReceiverType(void)
{
    int32_t value = readRxParam("receiver_type", PORT_CFG_DEFAULT_RX_TYPE);

    if (value < RX_TYPE_NONE || value > RX_TYPE_SIM) {
        return RX_TYPE_NONE;
    }
    return (rxReceiverType_e)value;
}

#if RX_INSTANCE_MAX > 1
static int32_t readRx2Param(const char *name, int32_t fallback)
{
    return readRxParam(name, fallback);
}
#endif

#define RX_SIGNAL_TIMEOUT_MS      100u
#define RX_ANTI_FLAP_MS           200u
/* settings.yaml:786-806,930-947 defaults: channel 0 with a 0/0 window. */
#define RX_FAILSAFE_WINDOW_DEFAULT 0
/* iNav settings.yaml:675-687 min_check/max_check and :757-766
 * rx_min_usec/rx_max_usec defaults. */
#define RX_MIN_CHECK_DEFAULT PARAM_MIN_CHECK_DEFAULT_US
#define RX_MAX_CHECK_DEFAULT PARAM_MAX_CHECK_DEFAULT_US
#define RX_MIN_USEC_DEFAULT PARAM_RX_MIN_USEC_DEFAULT_US
#define RX_MAX_USEC_DEFAULT PARAM_RX_MAX_USEC_DEFAULT_US
/* iNav MAX_INVALID_RX_PULSE_TIME (src/main/rx/rx.h:139). */
#define RX_INVALID_PULSE_HOLD_MS 300u
/* iNav PWM_PULSE_MIN/MAX (src/main/rx/rx.h:189-190): the widest pulse the
 * receiver layer publishes.  Kept outside rx_min_usec/rx_max_usec so an
 * out-of-range pulse stays detectable after rxrange calibration. */
#define RX_PWM_PULSE_MIN_US 750u
#define RX_PWM_PULSE_MAX_US 2250u

typedef struct {
    bool     rxDataProcessingRequired;
    bool     auxiliaryProcessingRequired;
    bool     rxSignalReceived;
    bool     rxFlightChannelsValid;
    uint32_t rxNextUpdateAtMs;
    uint32_t needRxSignalBefore;
    uint32_t lastUpdateMs;
} multi_rx_data_t;

rxRuntimeConfig_t rxRuntimeConfig;
#if RX_INSTANCE_MAX > 1
rxRuntimeConfig_t rxRuntimeConfig_2;
#endif

static rcChannels_t s_channels;
static rxRuntimeState_t s_state;
static rxConfig_t s_config[RX_INSTANCE_MAX];
static uint8_t s_configCount;
static bool s_configured;

static bool s_opened[RX_INSTANCE_MAX];
static uint8_t s_openPort[RX_INSTANCE_MAX];
static rxProvider_e s_openProvider[RX_INSTANCE_MAX];
static uint32_t s_openBaud[RX_INSTANCE_MAX];
static bool s_openInvert[RX_INSTANCE_MAX];

static multi_rx_data_t s_rcData[RX_INSTANCE_MAX];
static rcChannel_t s_rxChannels[RX_INSTANCE_MAX][RC_CHANNEL_COUNT];
static int8_t s_activeInstance = -1;
static uint8_t s_lastActivateRx = 0xFFu;
static uint32_t s_lastActivateMs;

static rxRuntimeConfig_t *runtimeAt(uint8_t instance)
{
#if RX_INSTANCE_MAX > 1
    if (instance == 1u) {
        return &rxRuntimeConfig_2;
    }
#endif
    (void)instance;
    return &rxRuntimeConfig;
}

static uint16_t nullReadRawRC(const rxRuntimeConfig_t *runtime, uint8_t chan)
{
    (void)runtime;
    (void)chan;
    return 0u;
}

static uint8_t nullFrameStatus(rxRuntimeConfig_t *runtime)
{
    (void)runtime;
    return RX_FRAME_PENDING;
}

static uint8_t nullGetLinkQuality(const rxRuntimeConfig_t *runtime)
{
    (void)runtime;
    return 0u;
}

static bool providerFromPort(portProvider_t provider, rxProvider_e *out)
{
    switch (provider) {
    case PORT_PROVIDER_CRSF:
        *out = RX_PROVIDER_CRSF;
        return true;
    case PORT_PROVIDER_IBUS:
        *out = RX_PROVIDER_IBUS;
        return true;
    case PORT_PROVIDER_SBUS:
        *out = RX_PROVIDER_SBUS;
        return true;
    case PORT_PROVIDER_JETIEXBUS:
        *out = RX_PROVIDER_JETIEXBUS;
        return true;
    default:
        return false;
    }
}

static portProvider_t portFromProvider(rxProvider_e provider)
{
    switch (provider) {
    case RX_PROVIDER_IBUS:
        return PORT_PROVIDER_IBUS;
    case RX_PROVIDER_SBUS:
        return PORT_PROVIDER_SBUS;
    case RX_PROVIDER_JETIEXBUS:
        return PORT_PROVIDER_JETIEXBUS;
    case RX_PROVIDER_CRSF:
    default:
        return PORT_PROVIDER_CRSF;
    }
}

static uint32_t providerBaud(rxProvider_e provider)
{
    switch (provider) {
    case RX_PROVIDER_CRSF:
        return 420000u;
    case RX_PROVIDER_SBUS:
        return 100000u;
    case RX_PROVIDER_JETIEXBUS:
        return 125000u;
    case RX_PROVIDER_IBUS:
    default:
        return 115200u;
    }
}

static bool validateConfig(const rxConfig_t *cfg, const char **reason)
{
    if (cfg->provider != RX_PROVIDER_CRSF && cfg->provider != RX_PROVIDER_IBUS &&
        cfg->provider != RX_PROVIDER_SBUS &&
        cfg->provider != RX_PROVIDER_JETIEXBUS) {
        *reason = "unknown receiver provider";
        return false;
    }
    if (cfg->uartPort >= PORT_CONFIG_PORT_COUNT) {
        *reason = "receiver UART port is out of range";
        return false;
    }
    if (cfg->provider == RX_PROVIDER_SBUS && cfg->invertRx &&
        !cfg->invertSupported) {
        *reason = "SBUS inversion is not supported by this platform";
        return false;
    }
    return true;
}

static uint8_t collectRxPorts(const portConfig_t *cfg, uint8_t *ports)
{
    uint8_t count = 0;

    for (uint8_t port = 0; port < PORT_CONFIG_PORT_COUNT; ++port) {
        if (cfg->ports[port].function != PORT_FUNCTION_SERIAL_RX) {
            continue;
        }
        if (count < RX_INSTANCE_MAX) {
            ports[count++] = port;
        }
    }
    if (count == 0u && cfg->serialRxUart < PORT_CONFIG_PORT_COUNT) {
        ports[count++] = cfg->serialRxUart;
    }
    return count;
}

static uint8_t rxFailsafeChannel(const char *name)
{
    int32_t channel = readRxParam(name, RX_FAILSAFE_WINDOW_DEFAULT);

    /* The parameter max is RC_CHANNEL_COUNT; windowMatches() treats that
     * boundary as inert instead of silently wrapping it to channel 0. */
    if (channel < 0 || channel > (int32_t)UINT8_MAX) {
        return 0u;
    }
    return (uint8_t)channel;
}

static uint16_t rxFailsafeBound(const char *name)
{
    int32_t value = readRxParam(name, RX_FAILSAFE_WINDOW_DEFAULT);

    if (value < 0) {
        return 0u;
    }
    if (value > (int32_t)RX_PWM_PULSE_MAX_US) {
        return (uint16_t)RX_PWM_PULSE_MAX_US;
    }
    return (uint16_t)value;
}

static void fillInstanceConfig(rxConfig_t *out, const portConfig_t *cfg,
                               uint8_t port, portProvider_t provider,
                               bool backup)
{
    memset(out, 0, sizeof(*out));
    (void)providerFromPort(provider, &out->provider);
    out->uartPort = port;
    out->invertSupported = cfg->ports[port].invertSupported;
    out->invertRx = out->provider == RX_PROVIDER_SBUS;
    out->baud = providerBaud(out->provider);
    out->ibusTelemetry =
        (cfg->ports[port].functionMask & SERIAL_FUNCTION_TELEMETRY_IBUS) != 0u;
    if (backup) {
        out->failsafeChannel = rxFailsafeChannel("failsafe_channel_rx2");
        out->failsafeMinUs = rxFailsafeBound("failsafe_min_rx2");
        out->failsafeMaxUs = rxFailsafeBound("failsafe_max_rx2");
    } else {
        out->failsafeChannel = rxFailsafeChannel("failsafe_channel");
        out->failsafeMinUs = rxFailsafeBound("failsafe_min");
        out->failsafeMaxUs = rxFailsafeBound("failsafe_max");
    }
    out->mincheck = (uint16_t)readRxParam("min_check",
                                          (int32_t)RX_MIN_CHECK_DEFAULT);
    out->maxcheck = (uint16_t)readRxParam("max_check",
                                          (int32_t)RX_MAX_CHECK_DEFAULT);
    out->rxMinUs = (uint16_t)readRxParam("rx_min_usec",
                                         (int32_t)RX_MIN_USEC_DEFAULT);
    out->rxMaxUs = (uint16_t)readRxParam("rx_max_usec",
                                         (int32_t)RX_MAX_USEC_DEFAULT);
}

static bool configFromPort(const portConfig_t *cfg, rxConfig_t *out,
                           uint8_t *outCount, const char **reason)
{
    uint8_t ports[RX_INSTANCE_MAX];
    uint8_t portCount = collectRxPorts(cfg, ports);
    uint8_t count = 1u;

    memset(out, 0, sizeof(rxConfig_t) * RX_INSTANCE_MAX);
    if (readReceiverType() != RX_TYPE_SERIAL) {
        *outCount = 0u;
        return true;
    }
    if (portCount == 0u) {
        *reason = "no FUNCTION_RX_SERIAL port";
        return false;
    }

    fillInstanceConfig(&out[0], cfg, ports[0], cfg->serialRxProvider, false);
    if (!validateConfig(&out[0], reason)) {
        return false;
    }

#if RX_INSTANCE_MAX > 1
    if (readRx2Param("receiver2_type", 0) != 0 && portCount > 1u) {
        rxConfig_t backup;
        portProvider_t backupProvider = (portProvider_t)readRx2Param(
            "serialrx_provider_rx2", PORT_PROVIDER_CRSF);

        fillInstanceConfig(&backup, cfg, ports[1], backupProvider, true);
        if (backupProvider != PORT_PROVIDER_JETIEXBUS &&
            validateConfig(&backup, reason)) {
            out[1] = backup;
            count = 2u;
        } else {
            if (backupProvider == PORT_PROVIDER_JETIEXBUS) {
                *reason = "JETIEXBUS is not supported as RX2";
            }
            FC_LOG_ERROR("RX2 config rejected: %s; running single RX\n",
                         *reason);
            *reason = NULL;
        }
    }
#endif

    *outCount = count;
    return true;
}

static void compiledDefaults(rxConfig_t *out, uint8_t *outCount)
{
    memset(out, 0, sizeof(rxConfig_t) * RX_INSTANCE_MAX);
    if (readReceiverType() != RX_TYPE_SERIAL) {
        *outCount = 0u;
        return;
    }
    (void)providerFromPort(PORT_CFG_SERIALRX_PROVIDER, &out[0].provider);
    out[0].uartPort = (uint8_t)PORT_CFG_SERIALRX_UART;
    out[0].invertRx = out[0].provider == RX_PROVIDER_SBUS;
    out[0].invertSupported = PORT_CFG_INVERT_SUPPORTED != 0;
    out[0].baud = providerBaud(out[0].provider);
    out[0].failsafeChannel = rxFailsafeChannel("failsafe_channel");
    out[0].failsafeMinUs = rxFailsafeBound("failsafe_min");
    out[0].failsafeMaxUs = rxFailsafeBound("failsafe_max");
    out[0].mincheck = (uint16_t)readRxParam("min_check",
                                            (int32_t)RX_MIN_CHECK_DEFAULT);
    out[0].maxcheck = (uint16_t)readRxParam("max_check",
                                            (int32_t)RX_MAX_CHECK_DEFAULT);
    out[0].rxMinUs = (uint16_t)readRxParam("rx_min_usec",
                                           (int32_t)RX_MIN_USEC_DEFAULT);
    out[0].rxMaxUs = (uint16_t)readRxParam("rx_max_usec",
                                           (int32_t)RX_MAX_USEC_DEFAULT);
    *outCount = 1u;
}

bool serialRxInit(const rxConfig_t *cfg, rxRuntimeConfig_t *runtime)
{
    bool enabled;

    if (cfg == NULL || runtime == NULL) {
        return false;
    }

    runtime->channelCount = 0u;
    runtime->rcReadRawFn = nullReadRawRC;
    runtime->rcFrameStatusFn = nullFrameStatus;
    runtime->rcProcessFrameFn = NULL;
    runtime->rcGetLinkQualityFn = nullGetLinkQuality;
    runtime->provider = cfg->provider;
    runtime->uartPort = cfg->uartPort;
    runtime->baud = cfg->baud;

    switch (cfg->provider) {
    case RX_PROVIDER_CRSF:
        enabled = crsfRxInit(cfg, runtime);
        break;
    case RX_PROVIDER_IBUS:
        enabled = ibusRxInit(cfg, runtime);
        break;
    case RX_PROVIDER_SBUS:
        enabled = sbusRxInit(cfg, runtime);
        break;
    case RX_PROVIDER_JETIEXBUS:
        enabled = jetiExbusRxInit(cfg, runtime);
        break;
    case RX_PROVIDER_NONE:
    default:
        enabled = false;
        break;
    }

    if (!enabled) {
        runtime->channelCount = 0u;
        runtime->rcReadRawFn = nullReadRawRC;
        runtime->rcFrameStatusFn = nullFrameStatus;
        runtime->rcProcessFrameFn = NULL;
        runtime->rcGetLinkQualityFn = nullGetLinkQuality;
    }
    return enabled;
}

static uint8_t instanceLinkQuality(uint8_t instance)
{
    rxRuntimeConfig_t *runtime = runtimeAt(instance);

    if (runtime->rcGetLinkQualityFn == NULL) {
        return 0u;
    }
    return runtime->rcGetLinkQualityFn(runtime);
}

static uint16_t applyRxRange(uint16_t us, uint16_t minUs, uint16_t maxUs)
{
    int32_t scaled;

    if (us == 0u || maxUs <= minUs) {
        return us;
    }
    scaled = ((int32_t)us - (int32_t)minUs) *
                 (RC_CHANNEL_MAX_US - RC_CHANNEL_MIN_US) /
                 ((int32_t)maxUs - (int32_t)minUs) +
             RC_CHANNEL_MIN_US;
    if (scaled < (int32_t)RX_PWM_PULSE_MIN_US) {
        return RX_PWM_PULSE_MIN_US;
    }
    if (scaled > (int32_t)RX_PWM_PULSE_MAX_US) {
        return RX_PWM_PULSE_MAX_US;
    }
    return (uint16_t)scaled;
}

/*
 * The single boundary where raw receiver slots become app-visible channels.
 * rcInputConfig.channelMap is indexed in the canonical AERT order (iNav
 * rcChannelLetters[] = "AERT") and stores the 1-based raw slot feeding each
 * position; the range then calibrates the first sixteen positions.  Every
 * consumer reads the result through rxGetChannels() / rxGetChannelValue().
 */
static void mapAndCalibrate(const uint16_t *raw, uint8_t count,
                            uint16_t *mapped)
{
    const rxInputConfig_t *cfg =
        rxInputConfigGet != NULL ? rxInputConfigGet() : NULL;
    uint8_t i;

    memset(mapped, 0, sizeof(uint16_t) * RC_CHANNEL_COUNT);
    for (i = 0; i < count; ++i) {
        mapped[i] = raw[i];
    }

    if (cfg != NULL) {
        for (i = 0; i < RX_MAP_COUNT && i < count; ++i) {
            uint8_t source = cfg->channelMap[i];

            if (source >= 1u && source <= count) {
                mapped[i] = raw[source - 1u];
            }
        }
        for (i = 0; i < RX_RANGE_CHANNEL_COUNT && i < count; ++i) {
            mapped[i] = applyRxRange(mapped[i], cfg->rxrangeMin[i],
                                     cfg->rxrangeMax[i]);
        }
    }
}

/*
 * iNav 8.0 publishes rcChannel[i].data = 1500 and the throttle at
 * rx_min_usec until a frame commits a value (src/main/rx/rx.c).  A zero slot
 * here means "no history", never a real pulse, so it must resolve to the same
 * neutral value instead of commanding a full-scale stick deflection.
 */
static uint16_t channelDefaultUs(uint8_t channel)
{
    return channel == RC_CHANNEL_THROTTLE ? RC_CHANNEL_MIN_US
                                          : RC_CHANNEL_CENTER_US;
}

static void writePublished(const uint16_t *mapped, uint8_t count, bool valid,
                           uint32_t lastUpdateMs, uint8_t linkQuality)
{
    memset(&s_channels, 0, sizeof(s_channels));
    for (uint8_t i = 0; i < RC_CHANNEL_COUNT; ++i) {
        uint16_t value = i < count ? mapped[i] : 0u;
        uint16_t resolved = value != 0u ? value : channelDefaultUs(i);

        s_channels.channel[i].raw = resolved;
        s_channels.channel[i].data = resolved;
        s_channels.channel[i].expiresAt =
            (valid && value != 0u) ? lastUpdateMs + RX_INVALID_PULSE_HOLD_MS
                                   : 0u;
    }
    s_channels.count = count;
    s_channels.valid = valid;
    s_channels.lastUpdateMs = lastUpdateMs;
    s_channels.linkQuality = linkQuality;
}

static void publishAppChannels(const uint16_t *raw, uint8_t count, bool valid,
                               uint32_t lastUpdateMs, uint8_t linkQuality)
{
    uint16_t mapped[RC_CHANNEL_COUNT];

    mapAndCalibrate(raw, count, mapped);
    writePublished(mapped, count, valid, lastUpdateMs, linkQuality);
}

static bool applyPulseValidity(uint8_t instance, uint16_t *channels,
                               uint8_t count, uint32_t nowMs)
{
    rcChannel_t *state = s_rxChannels[instance];
    const rxConfig_t *cfg = &s_config[instance];
    bool flightValid = true;

    for (uint8_t channel = 0; channel < count; ++channel) {
        uint16_t sample = channels[channel];

        state[channel].raw = sample;
        if (sample >= cfg->rxMinUs && sample <= cfg->rxMaxUs) {
            state[channel].data = sample;
            state[channel].expiresAt = nowMs + RX_INVALID_PULSE_HOLD_MS;
            continue;
        }

        if (state[channel].expiresAt != 0u &&
            nowMs <= state[channel].expiresAt) {
            channels[channel] = state[channel].data;
        } else {
            state[channel].data = channelDefaultUs(channel);
            channels[channel] = state[channel].data;
        }
        if (channel < NON_AUX_CHANNEL_COUNT &&
            (state[channel].expiresAt == 0u ||
             nowMs > state[channel].expiresAt)) {
            flightValid = false;
        }
    }
    return flightValid;
}

static void publishInitial(uint8_t instance)
{
    rxRuntimeConfig_t *runtime = runtimeAt(instance);
    uint8_t count = runtime->channelCount;

    if (count > RC_CHANNEL_COUNT) {
        count = RC_CHANNEL_COUNT;
    }
    {
        uint16_t raw[RC_CHANNEL_COUNT];

        /*
         * iNav 8.0 rxInit() seeds rcChannels[] with the neutral defaults and
         * does not sample the provider before the first complete frame; a
         * provider's zero/uninitialised raw slot is not a valid pulse.
         */
        memset(raw, 0, sizeof(raw));
        publishAppChannels(raw, count, false, 0u,
                           instanceLinkQuality(instance));
    }
}

static void publishMapped(const uint16_t *mapped, uint8_t count, bool valid,
                          uint32_t lastUpdateMs, uint8_t instance)
{
    if (count > RC_CHANNEL_COUNT) {
        count = RC_CHANNEL_COUNT;
    }
    writePublished(mapped, count, valid, lastUpdateMs,
                   instanceLinkQuality(instance));
}

static void syncState(void)
{
    bool haveActive = s_activeInstance >= 0;
    uint8_t selected = haveActive ? (uint8_t)s_activeInstance : 0u;

    s_state.provider = haveActive ? s_config[selected].provider
                                  : RX_PROVIDER_NONE;
    s_state.uartPort = haveActive ? s_config[selected].uartPort : 0u;
    s_state.baud = haveActive ? s_config[selected].baud : 0u;
    s_state.channelCount = s_channels.count;
    s_state.valid = s_channels.valid;
    s_state.lastUpdateMs = s_channels.lastUpdateMs;
    s_state.linkQuality = s_channels.linkQuality;
    s_state.activeInstance =
        s_activeInstance >= 0 ? (uint8_t)s_activeInstance : 0u;
}

/*
 * The fork indexes rcStaging[] with the configured channel directly, so the
 * channel is zero-based.  A channel outside the published range cannot be
 * evaluated and leaves the window inert; a 0/0 min/max pair never matches and
 * therefore keeps the instance eligible.
 */
static bool windowMatches(const rxConfig_t *cfg, const uint16_t *channels)
{
    uint8_t channel = cfg->failsafeChannel;

    if (channel >= RC_CHANNEL_COUNT) {
        return false;
    }
    return channels[channel] > cfg->failsafeMinUs &&
           channels[channel] < cfg->failsafeMaxUs;
}

bool rxUpdateCheck(uint32_t nowMs)
{
    bool anyComplete = false;

    for (uint8_t instance = 0; instance < RX_INSTANCE_MAX; ++instance) {
        if (instance >= s_configCount) {
            break;
        }
        rxRuntimeConfig_t *runtime = runtimeAt(instance);
        multi_rx_data_t *data = &s_rcData[instance];
        uint8_t status;

        if (!s_opened[instance] || runtime->rcFrameStatusFn == NULL) {
            continue;
        }

        if (data->rxSignalReceived && nowMs > data->needRxSignalBefore) {
            data->rxSignalReceived = false;
        }

        status = runtime->rcFrameStatusFn(runtime);
        if ((status & RX_FRAME_COMPLETE) != 0u) {
            data->rxSignalReceived = (status & RX_FRAME_FAILSAFE) == 0u;
            data->needRxSignalBefore = nowMs + runtime->rxSignalTimeoutMs;
            data->rxDataProcessingRequired = true;
            data->lastUpdateMs = nowMs;
            anyComplete = true;
        } else if ((status & RX_FRAME_FAILSAFE) != 0u &&
                   data->rxSignalReceived) {
            data->rxSignalReceived = false;
        }
        if ((status & RX_FRAME_PROCESSING_REQUIRED) != 0u) {
            data->auxiliaryProcessingRequired = true;
        }
    }
    return anyComplete;
}

static void calculateChannels(uint32_t nowMs)
{
    uint16_t staging[RC_CHANNEL_COUNT];
    uint16_t mapped[RC_CHANNEL_COUNT];
    uint8_t hilCount;
    bool anyValid = false;
    bool systemValid = false;
    bool published = false;

    if (hilIsActive() && hilGetRc(staging, &hilCount)) {
        publishAppChannels(staging, hilCount, true, nowMs, 100);
        failsafeOnValidDataReceived();
        return;
    }

    for (uint8_t instance = 0; instance < RX_INSTANCE_MAX; ++instance) {
        if (instance >= s_configCount) {
            break;
        }
        multi_rx_data_t *data = &s_rcData[instance];
        rxRuntimeConfig_t *runtime = runtimeAt(instance);
        uint8_t count;

        if (!data->rxDataProcessingRequired) {
            continue;
        }
        data->rxDataProcessingRequired = false;
        data->rxNextUpdateAtMs = nowMs + runtime->rxSignalTimeoutMs;
        data->rxFlightChannelsValid = true;

        if (!data->rxSignalReceived || !s_opened[instance]) {
            data->rxFlightChannelsValid = false;
            continue;
        }

        count = runtime->channelCount;
        if (count > RC_CHANNEL_COUNT) {
            count = RC_CHANNEL_COUNT;
        }
        for (uint8_t channel = 0; channel < count; ++channel) {
            staging[channel] = runtime->rcReadRawFn(runtime, channel);
        }
        mapAndCalibrate(staging, count, mapped);

        if (!applyPulseValidity(instance, mapped, count, nowMs)) {
            data->rxFlightChannelsValid = false;
            continue;
        }

        if (windowMatches(&s_config[instance], mapped)) {
            data->rxFlightChannelsValid = false;
            continue;
        }
        if (instance > s_lastActivateRx &&
            (uint32_t)(nowMs - s_lastActivateMs) < RX_ANTI_FLAP_MS) {
            data->rxFlightChannelsValid = false;
            continue;
        }

        systemValid = true;
        if (!published) {
            s_lastActivateRx = instance;
            s_lastActivateMs = nowMs;
            s_activeInstance = (int8_t)instance;
            publishMapped(mapped, count, true, data->lastUpdateMs, instance);
            anyValid = true;
            published = true;
        }
    }

    /*
     * iNav rx/rx.c:770-781: the aggregation, not any single driver, decides the
     * link.  An invalid instance must not overwrite the retained last-good
     * published frame; the RX service only reports validity.
     */
    if (!anyValid) {
        for (uint8_t instance = 0; instance < RX_INSTANCE_MAX; ++instance) {
            if (instance >= s_configCount) {
                break;
            }
            if (s_rcData[instance].rxSignalReceived &&
                s_rcData[instance].rxFlightChannelsValid &&
                s_opened[instance]) {
                systemValid = true;
            }
        }
    }
    s_channels.valid = systemValid;

    if (s_activeInstance >= 0) {
        s_channels.linkQuality = instanceLinkQuality((uint8_t)s_activeInstance);
    }

    if (systemValid) {
        failsafeOnValidDataReceived();
    } else {
        failsafeOnValidDataFailed();
    }
}

bool rxApplyConfig(const portConfig_t *cfg)
{
    rxConfig_t next[RX_INSTANCE_MAX];
    uint8_t count = 0u;
    const char *reason = NULL;

    if (cfg == NULL) {
        compiledDefaults(next, &count);
    } else if (!configFromPort(cfg, next, &count, &reason)) {
        FC_LOG_ERROR("RX config rejected: %s; keeping previous view\n",
                     reason);
        return false;
    }

    memcpy(s_config, next, sizeof(s_config));
    s_configCount = count;
    s_configured = true;
    return true;
}

uint16_t rxConfigMincheck(void)
{
    if (s_configured && s_configCount > 0u) {
        return s_config[0].mincheck;
    }
    return (uint16_t)readRxParam("min_check",
                                 (int32_t)RX_MIN_CHECK_DEFAULT);
}

void rxConfigSetMincheck(uint16_t mincheck)
{
    for (uint8_t instance = 0; instance < s_configCount; ++instance) {
        s_config[instance].mincheck = mincheck;
    }
}

uint16_t rxConfigMaxcheck(void)
{
    if (s_configured && s_configCount > 0u) {
        return s_config[0].maxcheck;
    }
    return (uint16_t)readRxParam("max_check",
                                 (int32_t)RX_MAX_CHECK_DEFAULT);
}

void rxConfigSetMaxcheck(uint16_t maxcheck)
{
    for (uint8_t instance = 0; instance < s_configCount; ++instance) {
        s_config[instance].maxcheck = maxcheck;
    }
}

uint16_t rxConfigMinUs(void)
{
    if (s_configured && s_configCount > 0u) {
        return s_config[0].rxMinUs;
    }
    return (uint16_t)readRxParam("rx_min_usec", (int32_t)RX_MIN_USEC_DEFAULT);
}

void rxConfigSetMinUs(uint16_t rxMinUs)
{
    for (uint8_t instance = 0; instance < s_configCount; ++instance) {
        s_config[instance].rxMinUs = rxMinUs;
    }
}

uint16_t rxConfigMaxUs(void)
{
    if (s_configured && s_configCount > 0u) {
        return s_config[0].rxMaxUs;
    }
    return (uint16_t)readRxParam("rx_max_usec", (int32_t)RX_MAX_USEC_DEFAULT);
}

void rxConfigSetMaxUs(uint16_t maxUs)
{
    for (uint8_t instance = 0; instance < s_configCount; ++instance) {
        s_config[instance].rxMaxUs = maxUs;
    }
}

static serialCommMode_t commModeForProvider(rxProvider_e provider,
                                            bool ibusTelemetry)
{
    if (provider == RX_PROVIDER_IBUS) {
        return ibusTelemetry ? SERIAL_COMM_HALF_DUPLEX
                             : SERIAL_COMM_SIMPLEX_RX;
    }
    if (provider == RX_PROVIDER_SBUS) {
        return SERIAL_COMM_SIMPLEX_RX;
    }
    if (provider == RX_PROVIDER_JETIEXBUS) {
        return SERIAL_COMM_HALF_DUPLEX;
    }
    return SERIAL_COMM_FULL_DUPLEX;
}

extern bool portConfigPortHasSbusOutput(uint8_t port)
    __attribute__((weak));

static bool portHasSbusOutput(uint8_t port)
{
    return portConfigPortHasSbusOutput != NULL &&
           portConfigPortHasSbusOutput(port);
}

static bool openInstance(uint8_t instance)
{
    rxRuntimeConfig_t *runtime = runtimeAt(instance);
    const rxConfig_t *cfg = &s_config[instance];
    uartFrameFormat_t frame;
    serialCommMode_t commMode =
        commModeForProvider(cfg->provider, cfg->ibusTelemetry);
    bool txInvert = false;

    if (portHasSbusOutput(cfg->uartPort)) {
        commMode = SERIAL_COMM_FULL_DUPLEX;
        txInvert = true;
    }

    for (uint8_t other = 0; other < RX_INSTANCE_MAX; ++other) {
        if (other != instance && s_opened[other] &&
            s_openPort[other] == cfg->uartPort) {
            serialClose(s_openPort[other]);
            s_opened[other] = false;
        }
    }

    frame = uartFrameFormatForProvider(portFromProvider(cfg->provider));
    if (!serialOpen(cfg->uartPort, PORT_FUNCTION_SERIAL_RX, cfg->baud, frame,
                    cfg->invertRx, txInvert, commMode, NULL)) {
        return false;
    }

    memset(runtime, 0, sizeof(*runtime));
    runtime->instanceIndex = instance;
    runtime->rxSignalTimeoutMs = RX_SIGNAL_TIMEOUT_MS;
    if (!serialRxInit(cfg, runtime)) {
        serialClose(cfg->uartPort);
        return false;
    }

    s_opened[instance] = true;
    s_openPort[instance] = cfg->uartPort;
    s_openProvider[instance] = cfg->provider;
    s_openBaud[instance] = cfg->baud;
    s_openInvert[instance] = cfg->invertRx;
    return true;
}

static void closeStaleInstances(void)
{
    for (uint8_t instance = 0; instance < RX_INSTANCE_MAX; ++instance) {
        bool changed;

        if (!s_opened[instance]) {
            continue;
        }
        changed = instance >= s_configCount ||
                  s_openPort[instance] != s_config[instance].uartPort ||
                  s_openProvider[instance] != s_config[instance].provider ||
                  s_openBaud[instance] != s_config[instance].baud ||
                  s_openInvert[instance] != s_config[instance].invertRx;
        if (changed) {
            serialPortUsage_t *usage = serialFindUsage(s_openPort[instance]);

            /* serialApplyConfig() may already have rebound this identifier to
             * another function; close only a slot that is still RX or free. */
            if (usage == NULL ||
                usage->function == PORT_FUNCTION_SERIAL_RX) {
                serialClose(s_openPort[instance]);
            }
            s_opened[instance] = false;
        }
    }
}

bool rxInit(void)
{
    bool anyOpened = false;

    if (!s_configured) {
        compiledDefaults(s_config, &s_configCount);
        s_configured = true;
    }

    closeStaleInstances();

    for (uint8_t instance = 0; instance < RX_INSTANCE_MAX; ++instance) {
        if (instance >= s_configCount) {
            break;
        }
        if (!openInstance(instance)) {
            FC_LOG_ERROR("RX port %u open failed\n",
                         (unsigned)s_config[instance].uartPort);
            continue;
        }
        anyOpened = true;
    }

    memset(s_rcData, 0, sizeof(s_rcData));
    memset(s_rxChannels, 0, sizeof(s_rxChannels));
    s_lastActivateRx = 0xFFu;
    s_lastActivateMs = 0u;
    s_activeInstance = -1;
    for (uint8_t instance = 0; instance < RX_INSTANCE_MAX; ++instance) {
        if (instance >= s_configCount) {
            break;
        }
        if (s_opened[instance]) {
            s_activeInstance = (int8_t)instance;
            break;
        }
    }

    if (s_activeInstance >= 0) {
        publishInitial((uint8_t)s_activeInstance);
    } else {
        memset(&s_channels, 0, sizeof(s_channels));
        for (uint8_t channel = 0; channel < RC_CHANNEL_COUNT; ++channel) {
            uint16_t value = channelDefaultUs(channel);

            s_channels.channel[channel].raw = value;
            s_channels.channel[channel].data = value;
        }
    }
    syncState();
    /* RX_TYPE_NONE is a valid configuration, not a failed driver open. */
    return anyOpened || s_configCount == 0u;
}

void rxProcess(void)
{
    uint32_t nowMs = platformMillis();

    if (s_configCount == 0u) {
        return;
    }

    for (uint8_t instance = 0; instance < RX_INSTANCE_MAX; ++instance) {
        if (instance >= s_configCount) {
            break;
        }
        rxRuntimeConfig_t *runtime = runtimeAt(instance);

        if (s_opened[instance] && runtime->rcProcessFrameFn != NULL) {
            (void)runtime->rcProcessFrameFn(runtime);
        }
    }

    (void)rxUpdateCheck(nowMs);
    calculateChannels(nowMs);
    syncState();
}

void rxServiceIbus(void)
{
    bool serviced = false;
    uint32_t requestsBefore = ibusSlaveRequestCountGet != NULL
                                  ? ibusSlaveRequestCountGet() : 0U;

    for (uint8_t instance = 0; instance < RX_INSTANCE_MAX; ++instance) {
        rxRuntimeConfig_t *runtime;

        if (instance >= s_configCount) {
            break;
        }
        runtime = runtimeAt(instance);
        if (s_opened[instance] && runtime->provider == RX_PROVIDER_IBUS &&
            runtime->rcProcessFrameFn != NULL) {
            (void)runtime->rcProcessFrameFn(runtime);
            serviced = true;
        }
    }
    if (serviced && ibusTelemetryProcess != NULL) {
        /* The 1 kHz service outruns the ~7-8 ms request cadence.  Refreshing
         * the 16-address measurement table on every idle tick recomputes the
         * same values; only a newly parsed request can change them. */
        if (ibusSlaveRequestCountGet == NULL ||
            ibusSlaveRequestCountGet() != requestsBefore) {
            ibusTelemetryProcess();
        }
    }
}

void rxServiceJeti(void)
{
    for (uint8_t instance = 0; instance < RX_INSTANCE_MAX; ++instance) {
        rxRuntimeConfig_t *runtime;

        if (instance >= s_configCount) {
            break;
        }
        runtime = runtimeAt(instance);
        if (s_opened[instance] &&
            runtime->provider == RX_PROVIDER_JETIEXBUS &&
            runtime->rcProcessFrameFn != NULL) {
            (void)runtime->rcProcessFrameFn(runtime);
        }
    }
}

const rcChannels_t *rxGetChannels(void)
{
    return &s_channels;
}

uint16_t rxGetChannelValue(uint8_t channel)
{
    uint16_t value;

    if (channel >= s_channels.count) {
        return channelDefaultUs(channel);
    }
    value = s_channels.channel[channel].data;
    if (value == 0u) {
        return channelDefaultUs(channel);
    }
    if (value < RC_CHANNEL_MIN_US) {
        return RC_CHANNEL_MIN_US;
    }
    if (value > RC_CHANNEL_MAX_US) {
        return RC_CHANNEL_MAX_US;
    }
    return value;
}

const rxRuntimeState_t *rxGetRuntimeState(void)
{
    return &s_state;
}
                                                                                                                                                                                                                                                                                                                                                                                                                                                                           