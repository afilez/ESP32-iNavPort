/*
 * PG_ADJUSTMENT_RANGE_CONFIG payload.
 *
 * Provenance: iNav 6.0 src/main/fc/rc_adjustments.h:116-141
 * (adjustmentRange_t, MAX_ADJUSTMENT_RANGE_COUNT).  iNav nests a channelRange_t
 * and orders the fields range/auxChannelIndex/adjustmentFunction/
 * auxSwitchChannelIndex/adjustmentIndex; this project keeps the v16
 * mspLegacyAdjustmentRange_t order so the migration is a field rename with no
 * reordering.  Six uint8_t fields make the block exactly 6 bytes.
 */
#pragma once

#include <stdint.h>

#define MAX_ADJUSTMENT_RANGE_COUNT 20

typedef struct {
    uint8_t adjustmentConfigIndex;
    uint8_t auxChannelIndex;
    uint8_t range_startStep;
    uint8_t range_endStep;
    uint8_t adjustmentFunction;
    uint8_t auxSwitchChannelIndex;
} adjustmentRange_t;

_Static_assert(sizeof(adjustmentRange_t) == 6,
               "adjustmentRange_t must match the PG block width table");

extern adjustmentRange_t adjustmentRanges[MAX_ADJUSTMENT_RANGE_COUNT];
