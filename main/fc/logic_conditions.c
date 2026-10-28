/*
 * Logic-condition PG storage and the 14-byte iNav wire layout.
 *
 * See main/fc/logic_conditions.h for the iNav provenance.  The array is static
 * and never allocated; every accessor is bounds-checked so MSP and storage both
 * fail closed.  The evaluation engine lives in logic_condition_engine.c and
 * borrows one state slot per condition through logicConditionStateAt().
 */

#include "fc/logic_conditions.h"

#include "fc/logic_conditions_internal.h"

#include <string.h>

static logicCondition_t s_conditions[MAX_LOGIC_CONDITIONS];
static logicConditionState_t s_states[MAX_LOGIC_CONDITIONS];

void logicConditionsInit(void)
{
    for (uint8_t i = 0; i < MAX_LOGIC_CONDITIONS; i++) {
        memset(&s_conditions[i], 0, sizeof(s_conditions[i]));
        s_conditions[i].activatorId = -1;
    }
    memset(s_states, 0, sizeof(s_states));
}

bool logicConditionsGet(uint8_t index, logicCondition_t *out)
{
    if (index >= MAX_LOGIC_CONDITIONS || out == NULL) {
        return false;
    }
    *out = s_conditions[index];
    return true;
}

bool logicConditionsSet(uint8_t index, const logicCondition_t *in)
{
    if (index >= MAX_LOGIC_CONDITIONS || in == NULL) {
        return false;
    }
    s_conditions[index] = *in;
    return true;
}

uint8_t logicConditionsCount(void)
{
    return MAX_LOGIC_CONDITIONS;
}

logicConditionState_t *logicConditionStateAt(uint8_t index)
{
    if (index >= MAX_LOGIC_CONDITIONS) {
        return NULL;
    }
    return &s_states[index];
}

static void writeU32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static uint32_t readU32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

size_t logicConditionSerialize(const logicCondition_t *condition, uint8_t *out,
                               size_t outSize)
{
    if (condition == NULL || out == NULL ||
        outSize < LOGIC_CONDITION_WIRE_SIZE) {
        return 0;
    }

    out[0] = condition->enabled;
    out[1] = (uint8_t)condition->activatorId;
    out[2] = condition->operation;
    out[3] = condition->operandA.type;
    writeU32(&out[4], (uint32_t)condition->operandA.value);
    out[8] = condition->operandB.type;
    writeU32(&out[9], (uint32_t)condition->operandB.value);
    out[13] = condition->flags;
    return LOGIC_CONDITION_WIRE_SIZE;
}

bool logicConditionDeserialize(logicCondition_t *out, const uint8_t *in,
                               size_t inSize)
{
    if (out == NULL || in == NULL || inSize != LOGIC_CONDITION_WIRE_SIZE) {
        return false;
    }

    out->enabled = in[0];
    out->activatorId = (int8_t)in[1];
    out->operation = in[2];
    out->operandA.type = in[3];
    out->operandA.value = (int32_t)readU32(&in[4]);
    out->operandB.type = in[8];
    out->operandB.value = (int32_t)readU32(&in[9]);
    out->flags = in[13];
    return true;
}

bool logicConditionOperationSupported(uint8_t operation)
{
    if (operation <= 20) {
        return true;
    }
    if (operation >= 33 && operation <= 37) {
        return true;
    }
    if (operation == 40 || operation == 43 || operation == 44) {
        return true;
    }
    if (operation >= 47 && operation <= 51) {
        return true;
    }
    return false;
}

int32_t logicConditionGetValue(uint8_t index)
{
    if (index >= MAX_LOGIC_CONDITIONS) {
        return 0;
    }
    return s_states[index].value;
}
