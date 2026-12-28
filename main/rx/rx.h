/*
 * Receiver abstraction.
 *
 * The dispatch shape follows iNav 7.1.0-RC1 src/main/rx/rx.h:153-169 and
 * src/main/rx/rx.c:183-265: one rxRuntimeConfig_t per receiver instance,
 * provider init installs rcReadRawFn / rcFrameStatusFn / rcProcessFrameFn,
 * and serialRxInit() selects the provider with a switch.
 *
 * The local iNav fork (tools/reference/inav, src/main/rx/rx.c:88-124,
 * 522-660, 720-780) supplies the two-instance hot-standby policy:
 * rc_data[MAX_RC_COUNT], per-instance runtime state, rxUpdateCheck(), the
 * failsafe-channel window and a 200 ms anti-flap guard.
 *
 * Deliberate differences, all documented in
 * docs/fc/components/rx-abstraction.md:
 *   - the instance-to-UART binding is explicit: the FUNCTION_RX_SERIAL ports
 *     come from the resolved portConfig_t and are assigned in ascending
 *     identifier order, never by first-free-port order;
 *   - the project clock is milliseconds (platformMillis), not microseconds;
 *   - only the project's provider set is linked, and all of it is always
 *     linked (selection is a runtime decision).
 *
 * AERT channels occupy indices 0..3 (iNav rcChannelLetters[] = "AERT").
 * Auxiliary channel N (0-based) is
 * channel (NON_AUX_CHANNEL_COUNT + N), i.e. aux 0 is channel 4.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "config/port_config.h"
#include "rc/rc_channels.h"
#include "target_config.h"

#ifndef TARGET_MAX_RC_COUNT
#ifdef TEST_MODE
#define TARGET_MAX_RC_COUNT 2
#else
#define TARGET_MAX_RC_COUNT 1
#endif
#endif

#if TARGET_MAX_RC_COUNT > 2
#error "TARGET_MAX_RC_COUNT above 2 has no implementation"
#endif

#define RX_INSTANCE_MAX TARGET_MAX_RC_COUNT

/* AERT occupy channels 0..3; aux index 0 is channel 4. */
#define NON_AUX_CHANNEL_COUNT 4

/* iNav rc_frame_status_t bits (rx.h:190-196), used by rcFrameStatusFn. */
#define RX_FRAME_PENDING             0u
#define RX_FRAME_COMPLETE            (1u << 0)
#define RX_FRAME_FAILSAFE            (1u << 1)
#define RX_FRAME_PROCESSING_REQUIRED (1u << 2)
#define RX_FRAME_DROPPED             (1u << 3)

typedef enum {
    RX_PROVIDER_NONE = 0,
    RX_PROVIDER_CRSF,
    RX_PROVIDER_IBUS,
    RX_PROVIDER_SBUS,
    RX_PROVIDER_JETIEXBUS
} rxProvider_e;

/* iNav 7.1.0-RC1 rxReceiverType_e (src/main/rx/rx.h:62-67).  Only SERIAL has a
 * backend here; NONE idles, and MSP/SIM are persisted for Configurator
 * parity without pretending to be a serial receiver. */
typedef enum {
    RX_TYPE_NONE = 0,
    RX_TYPE_SERIAL,
    RX_TYPE_MSP,
    RX_TYPE_SIM
} rxReceiverType_e;

/*
 * Per-instance resolved configuration, the project subset of iNav rxConfig_t
 * (tools/reference/inav-7.1.0-rc1/src/main/rx/rx.h:111-147) plus the fork failsafe-channel fields
 * (local fork rx.h:142-144).  failsafeChannel is zero-based, matching the
 * fork's rcStaging[select_config->failsafe_channel] lookup.  The primary
 * instance reads failsafe_channel/failsafe_min/failsafe_max and the back-up
 * reads failsafe_channel_rx2/failsafe_min_rx2/failsafe_max_rx2; the iNav
 * defaults (channel 0, min = max = 0) leave the window inert.
 */
typedef struct {
    rxProvider_e provider;
    uint8_t      uartPort;
    uint32_t     baud;
    bool         invertRx;
    bool         invertSupported;
    bool         ibusTelemetry;
    uint8_t      failsafeChannel;
    uint16_t     failsafeMinUs;
    uint16_t     failsafeMaxUs;
    /* iNav rxConfig_t (rx/rx.h:122-125): mincheck/maxcheck are the RC command
     * thresholds from settings min_check/max_check; rxMinUs/rxMaxUs are the
     * pulse-validity window from rx_min_usec/rx_max_usec. */
    uint16_t     mincheck;
    uint16_t     maxcheck;
    uint16_t     rxMinUs;
    uint16_t     rxMaxUs;
} rxConfig_t;

typedef struct rxRuntimeConfig_s rxRuntimeConfig_t;

/*
 * Returns the receiver pulse in microseconds without saturating to the
 * app-visible 1000..2000 range.  A provider may translate wire units, but an
 * out-of-range wire value must stay outside [rx_min_usec, rx_max_usec] so the
 * generic validity layer in rx.c can hold it and expire it; clamping here
 * would turn a receiver failsafe pulse into a valid 1000/2000 us sample.
 */
typedef uint16_t (*rcReadRawDataFnPtr)(const rxRuntimeConfig_t *rxRuntimeConfig,
                                       uint8_t chan);
typedef uint8_t (*rcFrameStatusFnPtr)(rxRuntimeConfig_t *rxRuntimeConfig);
typedef bool (*rcProcessFrameFnPtr)(const rxRuntimeConfig_t *rxRuntimeConfig);
typedef uint8_t (*rcGetLinkQualityFnPtr)(const rxRuntimeConfig_t *rxRuntimeConfig);

/*
 * Runtime state of one receiver instance.  The first five members mirror
 * iNav rxRuntimeConfig_t; instanceIndex mirrors the fork's
 * protocolInstanceIndex.  The binding fields are the explicit replacement for
 * the reference's first-free-port lookup, and frameData points at the
 * protocol's static per-instance decoder state.
 */
struct rxRuntimeConfig_s {
    uint8_t              channelCount;
    uint32_t             rxSignalTimeoutMs;
    rcReadRawDataFnPtr   rcReadRawFn;
    rcFrameStatusFnPtr   rcFrameStatusFn;
    rcProcessFrameFnPtr  rcProcessFrameFn;
    rcGetLinkQualityFnPtr rcGetLinkQualityFn;
    uint8_t              instanceIndex;
    rxProvider_e         provider;
    uint8_t              uartPort;
    uint32_t             baud;
    void                *frameData;
};

typedef struct {
    rxProvider_e provider;
    uint8_t      uartPort;
    uint32_t     baud;
    uint8_t      channelCount;
    bool         valid;
    uint32_t     lastUpdateMs;
    uint8_t      linkQuality;
    uint8_t      activeInstance;
} rxRuntimeState_t;

extern rxRuntimeConfig_t rxRuntimeConfig;
#if RX_INSTANCE_MAX > 1
extern rxRuntimeConfig_t rxRuntimeConfig_2;
#endif

/*
 * Install the runtime port view.  A NULL view restores the compiled TARGET
 * binding.  No hardware is touched: rxInit() opens the runtime serial ports.
 * The primary instance uses the lowest FUNCTION_RX_SERIAL port and
 * serialrx_provider.  The back-up instance exists only when receiver2Type is
 * non-zero, a second FUNCTION_RX_SERIAL port exists and
 * serialRxProviderRx2 is a known provider.  An invalid primary view keeps the
 * previous view and returns false; an invalid back-up leaves the primary
 * running.
 */
bool rxApplyConfig(const portConfig_t *cfg);

/*
 * iNav reads throttle-low from rxConfig()->mincheck, which is the min_check
 * setting (fc/settings.yaml:675-680).  maxcheck is the companion max_check
 * setting (settings.yaml:681-687).
 * The getters report the primary instance and fall back to the parameter
 * before the first rxApplyConfig(); the setters keep a runtime
 * MSP_SET_RX_CONFIG write in step with every resolved instance.
 */
uint16_t rxConfigMincheck(void);
void rxConfigSetMincheck(uint16_t mincheck);
uint16_t rxConfigMaxcheck(void);
void rxConfigSetMaxcheck(uint16_t maxcheck);

/* iNav rx_min_usec/rx_max_usec: the pulse-validity window (settings.yaml:
 * 757-766, defaults 885/2115 us).  These setters update that window only. */
uint16_t rxConfigMinUs(void);
void rxConfigSetMinUs(uint16_t rxMinUs);
uint16_t rxConfigMaxUs(void);
void rxConfigSetMaxUs(uint16_t rxMaxUs);

/* (Re)initialise the configured instances; false when no receiver is usable. */
bool rxInit(void);

/* Poll every open instance, then select and publish the active one. */
void rxProcess(void);

/* Service the IBUS slave parser at the high-rate telemetry cadence without
 * republishing channels.  This is also the owner of the IBUS measurement-table
 * refresh whenever an IBUS RX instance is open; it no longer depends on the
 * accessory IBUS_MASTER.  iNav reschedules TASK_TELEMETRY to 500 us while IBUS
 * telemetry is enabled (telemetry/ibus.c:296); the project scheduler caps at
 * 1000 Hz, so this is the closest supported rate, not an equivalent one. */
void rxServiceIbus(void);

/* Service the JETI EX Bus parser at the high-rate JETI slot cadence without
 * republishing channels.  rxServiceJeti() is the sole parser driver for
 * RX_PROVIDER_JETIEXBUS (D28); rxProcess() keeps channel publication. */
void rxServiceJeti(void);

/* iNav serialRxInit(): provider switch that installs the runtime callbacks. */
bool serialRxInit(const rxConfig_t *cfg, rxRuntimeConfig_t *runtime);

/* iNav-style frame-status poll for every open instance (millisecond clock). */
bool rxUpdateCheck(uint32_t nowMs);

/* Canonical snapshot; never NULL. */
const rcChannels_t *rxGetChannels(void);

/*
 * Clamped channel access.  Values below 1000 us read as 1000, values above
 * 2000 us read as 2000, and an index beyond the published channel count reads
 * as 0.  `channel` is 0-based (AERT = 0..3).
 */
uint16_t rxGetChannelValue(uint8_t channel);

/* Runtime summary of the published snapshot; never NULL. */
const rxRuntimeState_t *rxGetRuntimeState(void);
