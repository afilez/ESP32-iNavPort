/*
 * Receiver stub for host targets that link the RX-dependent control path but
 * do not exercise the receiver itself.  Every channel reads back as the
 * 1500 us centre, which is the "no frame" value rxGetChannelValue() returns for
 * an absent channel.
 */
#include "rx/rx.h"

uint16_t rxGetChannelValue(uint8_t channel)
{
    (void)channel;
    return RC_CHANNEL_CENTER_US;
}
