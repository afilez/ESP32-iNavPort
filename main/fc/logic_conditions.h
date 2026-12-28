/*
 * iNav programming-framework logic conditions.
 *
 * The record model, the 64-entry array and the 14-byte wire layout are taken
 * from iNav master (tools/reference/inav/src/main/programming/logic_condition.h:29,218-229).
 * The array is a PG-backed store; MSP2_INAV_LOGIC_CONDITIONS_SINGLE/SET expose
 * it and MSP2_INAV_LOGIC_CONDITIONS_STATUS reports the value produced by the
 * last per-frame evaluation pass (logic_condition_engine.c).
 *
 * Contract: docs/fc/components/p1-msp-fc.md, docs/fc/components/c2-storage.md.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* iNav logic_condition.h:29. */
#define MAX_LOGIC_CONDITIONS 64

/* iNav logicOperand_t (logic_condition.h:218-221). */
typedef struct {
    int32_t value;
    uint8_t type;
} logicOperand_t;

/* iNav logicCondition_t (logic_condition.h:222-229). */
typedef struct {
    logicOperand_t operandA;
    logicOperand_t operandB;
    uint8_t enabled;
    int8_t activatorId;
    uint8_t operation;
    uint8_t flags;
} logicCondition_t;

/* iNav 0x203B payload: enabled, activatorId, operation, A.type, A.value,
 * B.type, B.value, flags (fc_msp.c mspFcLogicConditionCommand). */
#define LOGIC_CONDITION_WIRE_SIZE 14u
#define LOGIC_CONDITION_BLOB_SIZE \
    ((size_t)MAX_LOGIC_CONDITIONS * LOGIC_CONDITION_WIRE_SIZE)

/*
 * Reset every record to the iNav defaults: disabled, no activator (-1), TRUE
 * operation (0), value operands 0 and no flags
 * (logic_condition.c pgResetFn_logicConditions). Safe to call at any time.
 */
void logicConditionsInit(void);

/* Read or replace one record.  False for an out-of-range index or NULL. */
bool logicConditionsGet(uint8_t index, logicCondition_t *out);
bool logicConditionsSet(uint8_t index, const logicCondition_t *in);

/* Number of records in the PG, i.e. MAX_LOGIC_CONDITIONS. */
uint8_t logicConditionsCount(void);

/*
 * Per-frame evaluation cache (iNav logic_condition.h:217-222 state carrier).
 * logicConditionUpdateTask() is called once per control frame; it advances the
 * stateful operations (STICKY/EDGE/DELAY/TIMER/DELTA/GVAR_*) and stores the
 * result.  logicConditionGetValue() only reads the cached value, so calling it
 * several times inside one frame never advances state.
 */
void logicConditionUpdateTask(uint32_t nowMs);

/*
 * Read the value produced by the last logicConditionUpdateTask() pass.
 * Out-of-range indices read 0.  This is the value the MSP status reply and the
 * mixer condition gate consume.
 */
int32_t logicConditionGetValue(uint8_t index);

/*
 * True when `operation` belongs to the implemented (T1) layer.
 * The remaining iNav opcodes stay queryable but unsupported: they evaluate 0
 * and are never replaced by a placeholder implementation.
 */
bool logicConditionOperationSupported(uint8_t operation);

/*
 * Serialise one record into the 14-byte iNav wire layout (little endian
 * u32 value fields).  Returns the byte count written, or 0 when the buffers
 * are too small or NULL.  Deserialise accepts exactly 14 bytes.
 */
size_t logicConditionSerialize(const logicCondition_t *condition, uint8_t *out,
                               size_t outSize);
bool logicConditionDeserialize(logicCondition_t *out, const uint8_t *in,
                               size_t inSize);
