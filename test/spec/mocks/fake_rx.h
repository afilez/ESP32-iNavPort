/*
 * Receiver stub for host targets that link the RX-dependent control path but
 * do not exercise the receiver itself.  Every channel reads back as the
 * 1500 us centre unless a test installs per-channel values.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

void fakeRxReset(void);

/* Install per-channel values; channels left untouched read 1500 us. */
void fakeRxSetChannel(uint8_t channel, uint16_t valueUs);

/* Last 0-based channel index rxGetChannelValue() was asked for. */
uint8_t fakeRxLastChannel(void);
