/*
 * Receiver abstraction.
 *
 * One runtime-selected provider feeds a protocol-neutral channel snapshot.
 * The shape follows iNav 6.0 src/main/rx/rx.h (rxConfig_t, runtime state,
 * provider selected from configuration) but the driver table is local: every
 * provider is linked unconditionally and selected at runtime, so there is no
 * compile-time capability gate.  Wire formats are converted to microseconds
 * by the driver before publication; consumers only see rcChannels_t.
 *
 * AETR channels occupy indices 0..3.  Auxiliary channel N (0-based) is
 * channel (NON_AUX_CHANNEL_COUNT + N), i.e. aux 0 is channel 4.
 *
 * Provenance: the protocol parsers are reused from main/protocol; this layer
 * only adds the selection/vtable plumbing, mirroring the roles of iNav's
 * rx.c and rx/<provider>.c without copying their implementations.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "config/port_config.h"
#include "rc/rc_channels.h"

/* AETR occupy channels 0..3; aux index 0 is channel 4. */
#define NON_AUX_CHANNEL_COUNT 4

typedef enum {
    RX_PROVIDER_NONE = 0,
    RX_PROVIDER_CRSF,
    RX_PROVIDER_IBUS,
    RX_PROVIDER_SBUS
} rxProvider_e;

typedef struct {
    rxProvider_e provider;
    uint8_t      uartPort;  /* business UART index: 0 or 1 */
    uint32_t     baud;      /* effective baud from the resolved port view */
    bool         invertRx;  /* invert request; rejected for SBUS today */
} rxConfig_t;

typedef struct {
    rxProvider_e provider;  /* selected provider, NONE when idle */
    uint8_t      uartPort;  /* business UART index: 0 or 1 */
    uint32_t     baud;      /* effective baud of uartPort */
    uint8_t      channelCount;
    bool         valid;
    uint32_t     lastUpdateMs;
    uint8_t      linkQuality;
} rxRuntimeState_t;

/*
 * Provider driver.  process() drains the provider's UART and updates its
 * parser state; read() converts that state into the canonical snapshot.
 * Both run from rxProcess(); read() alone is called after selection so a
 * freshly selected driver publishes a valid (if not yet receiving) snapshot.
 */
typedef struct {
    const char *name;
    bool (*init)(const rxConfig_t *cfg);
    void (*process)(void);
    void (*read)(rcChannels_t *out);
} rxDriver_t;

/*
 * Install the runtime port view and select a provider.  A NULL view restores
 * the compiled TARGET binding.  A view with an unknown provider, a UART above
 * 1 (port 2 is the receive-only LP UART) or an SBUS request with invertRx set
 * is rejected: the compiled binding is restored and false is returned.  The
 * reason is logged through the shared logging facility.
 */
bool rxApplyConfig(const portConfig_t *cfg);

/* (Re)initialise the selected provider; false when the receiver stays idle. */
bool rxInit(void);

/* Poll the selected provider and refresh the published snapshot. */
void rxProcess(void);

/* Canonical snapshot; never NULL. */
const rcChannels_t *rxGetChannels(void);

/*
 * Clamped channel access.  Values below 1000 us read as 1000, values above
 * 2000 us read as 2000, and an index beyond the published channel count reads
 * as 0.  `channel` is 0-based (AETR = 0..3).
 */
uint16_t rxGetChannelValue(uint8_t channel);

/* Runtime summary of the published snapshot; never NULL. */
const rxRuntimeState_t *rxGetRuntimeState(void);
