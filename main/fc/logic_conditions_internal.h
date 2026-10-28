/*
 * Shared state between the logic-condition store and its evaluation engine.
 *
 * iNav logic_condition.h:217-222 state carrier; the four fields are fixed.
 * Only the store owns the array, the engine borrows one slot at a time.
 */
#pragma once

#include "fc/logic_conditions.h"

#include <stdint.h>

typedef struct {
    int      value;
    int32_t  lastValue;
    uint8_t  flags;
    uint32_t timeout;
} logicConditionState_t;

/* NULL for an out-of-range index. */
logicConditionState_t *logicConditionStateAt(uint8_t index);
