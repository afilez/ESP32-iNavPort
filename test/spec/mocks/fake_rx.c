/*
 * Receiver stub for host targets that link the RX-dependent control path but
 * do not exercise the receiver itself.  Every channel reads back as the
 * 1500 us centre unless a test installs per-channel values.
 */
#include "fake_rx.h"

#include "rc/rc_channels.h"
#include "rx/rx.h"

#include <string.h>

static uint16_t s_channels[RC_CHANNEL_COUNT];
static bool s_override;
static uint8_t s_lastChannel;

void fakeRxReset(void)
{
    memset(s_channels, 0, sizeof(s_channels));
    s_override = false;
    s_lastChannel = 0;
}

void fakeRxSetChannel(uint8_t channel, uint16_t valueUs)
{
    if (channel >= RC_CHANNEL_COUNT) {
        return;
    }
    s_channels[channel] = valueUs;
    s_override = true;
}

uint8_t fakeRxLastChannel(void)
{
    return s_lastChannel;
}

uint16_t rxGetChannelValue(uint8_t channel)
{
    s_lastChannel = channel;
    if (channel >= RC_CHANNEL_COUNT) {
        return 0;
    }
    if (s_override) {
        return s_channels[channel];
    }
    return RC_CHANNEL_CENTER_US;
}
