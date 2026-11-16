/*
 * PG_ADJUSTMENT_RANGE_CONFIG payload.
 *
 * Provenance: iNav 7.1.0-RC1 src/main/fc/rc_adjustments.h:116-141
 * (adjustmentRange_t, MAX_ADJUSTMENT_RANGE_COUNT).  iNav nests a channelRange_t
 * and orders the fields range/auxChannelIndex/adjustmentFunction/
 * auxSwitchChannelIndex/adjustmentIndex; this project keeps the v16
 * mspLegacyAdjustmentRange_t order so the migration is a field rename with no
 * reordering.  Six uint8_t fields make the block exactly 6 bytes.
 */
#pragma once

#include <stdint.h>

#include "rc/rc_channels.h"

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

/*
 * In-flight adjustment executor.
 *
 * Provenance: iNav 7.1.0-RC1 src/main/fc/rc_adjustments.h:28-141
 * (adjustmentFunction_e, adjustmentMode_e, adjustmentConfig_t,
 * MAX_SIMULTANEOUS_ADJUSTMENT_COUNT) and src/main/fc/rc_adjustments.c:68-160
 * (defaultAdjustmentConfigs[]; every STEP entry has step 1) plus :645-698
 * (processRcAdjustments, STEP branch :674-691).
 *
 * Scope of this round: ADJUSTMENT_MODE_STEP only, and only the six targets
 * named in the enum below.  The ids are iNav's and travel over
 * MSP_ADJUSTMENT_RANGES, so they must not be renumbered; a function id that is
 * not implemented here is ignored by the executor.
 */
typedef enum {
    ADJUSTMENT_NONE         = 0,
    ADJUSTMENT_RC_EXPO      = 2,
    ADJUSTMENT_PITCH_ROLL_P = 6,
    ADJUSTMENT_PITCH_ROLL_I = 7,
    ADJUSTMENT_PITCH_ROLL_D = 8,
    ADJUSTMENT_YAW_P        = 18,
    ADJUSTMENT_YAW_I        = 19
} adjustmentFunction_e;

typedef enum {
    ADJUSTMENT_MODE_STEP = 0,
    ADJUSTMENT_MODE_SELECT = 1
} adjustmentMode_e;

typedef struct {
    uint8_t adjustmentFunction; /* adjustmentFunction_e */
    uint8_t mode;               /* adjustmentMode_e */
    uint8_t step;               /* increment in the target's own unit */
} adjustmentConfig_t;

#define MAX_SIMULTANEOUS_ADJUSTMENT_COUNT 4

/*
 * iNav holds at most four simultaneous adjustments, one per
 * adjustmentRange_t.adjustmentIndex slot.  This executor keeps the same four
 * slots: adjustmentConfigIndex selects the slot, adjustmentRanges[] entries at
 * slot >= MAX_SIMULTANEOUS_ADJUSTMENT_COUNT are ignored, and each slot owns its
 * own 2 Hz repeat gate so two active ranges never step each other's timer.
 *
 * rc is the RC frame of the caller's 100 Hz slot; nowUs is that slot's
 * microsecond clock.  A NULL or invalid frame is a no-op.  STEP semantics are
 * iNav's: aux channel in the configured window, switch > 1700 us steps up,
 * < 1300 us steps down, anything between re-arms the slot and changes nothing.
 */
void processRcAdjustments(const rcChannels_t *rc, uint32_t nowUs);

/*
 * iNav resetAdjustmentStates(): clear every slot's repeat gate.  The executor
 * keeps the per-slot timers in static storage, so a caller that starts from a
 * different clock epoch (boot, or a host test) must drop the stale timeouts.
 */
void resetAdjustmentStates(void);
