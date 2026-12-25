#include "pwm/output_candidate.h"

#include <stdio.h>
#include <string.h>

#define OUTPUT_CANDIDATE_LEDC_CHANNELS    6u
#define OUTPUT_CANDIDATE_LEDC_TIMERS      4u
#define OUTPUT_CANDIDATE_MCPWM_OPERATORS  3u
#define OUTPUT_CANDIDATE_PERIOD_SCALE     1000000UL

_Static_assert(OUTPUT_CANDIDATE_MAX_ACTIVE == 12u,
               "candidate active cap must match the ESP32-C6 PWM HAL");
_Static_assert(OUTPUT_CANDIDATE_BASELINE_CANDIDATES <= OUTPUT_CANDIDATE_CAPACITY,
               "baseline candidate count must fit the candidate capacity");

static void writeError(char *error, size_t errorLen, const char *text)
{
    if (error == NULL || errorLen == 0u) {
        return;
    }
    (void)snprintf(error, errorLen, "%s", text);
}

uint8_t outputCandidateTableCount(const outputCandidateTable_t *table)
{
    if (table == NULL || table->descriptors == NULL ||
        table->count > OUTPUT_CANDIDATE_CAPACITY) {
        return 0u;
    }
    return table->count;
}

const outputCandidateDescriptor_t *outputCandidateTableAt(
    const outputCandidateTable_t *table, uint8_t sourceS)
{
    uint8_t count = outputCandidateTableCount(table);

    if (sourceS >= count) {
        return NULL;
    }
    return &table->descriptors[sourceS];
}

bool outputCandidateValidateFrequency(const outputCandidateOutput_t *outputs,
                                     uint8_t count,
                                     char *error, size_t errorLen)
{
    uint32_t ledcPeriodUs[OUTPUT_CANDIDATE_LEDC_TIMERS] = { 0 };
    uint8_t ledcTimers = 0u;
    uint32_t mcpwmPeriodUs[OUTPUT_CANDIDATE_MCPWM_OPERATORS] = { 0 };
    bool mcpwmUsed[OUTPUT_CANDIDATE_MCPWM_OPERATORS] = { false };

    if (error != NULL && errorLen > 0u) {
        error[0] = '\0';
    }
    if (count > OUTPUT_CANDIDATE_MAX_ACTIVE) {
        writeError(error, errorLen, "active output count exceeds hardware limit");
        return false;
    }
    if (count > 0u && outputs == NULL) {
        writeError(error, errorLen, "invalid input");
        return false;
    }

    for (uint8_t slot = 0u; slot < count; ++slot) {
        uint32_t periodUs;

        if (outputs[slot].frequencyHz == 0u) {
            writeError(error, errorLen, "frequency is zero");
            return false;
        }
        periodUs = OUTPUT_CANDIDATE_PERIOD_SCALE / outputs[slot].frequencyHz;
        if (periodUs == 0u) {
            writeError(error, errorLen, "frequency has no period");
            return false;
        }

        if (slot < OUTPUT_CANDIDATE_LEDC_CHANNELS) {
            uint8_t timer = 0u;

            while (timer < ledcTimers && ledcPeriodUs[timer] != periodUs) {
                ++timer;
            }
            if (timer == ledcTimers) {
                if (ledcTimers >= OUTPUT_CANDIDATE_LEDC_TIMERS) {
                    writeError(error, errorLen,
                               "too many LEDC frequency groups");
                    return false;
                }
                ledcPeriodUs[ledcTimers] = periodUs;
                ++ledcTimers;
            }
        } else {
            uint8_t index = (uint8_t)(slot - OUTPUT_CANDIDATE_LEDC_CHANNELS);
            uint8_t operatorIndex =
                (uint8_t)(index % OUTPUT_CANDIDATE_MCPWM_OPERATORS);

            if (!mcpwmUsed[operatorIndex]) {
                mcpwmUsed[operatorIndex] = true;
                mcpwmPeriodUs[operatorIndex] = periodUs;
            } else if (mcpwmPeriodUs[operatorIndex] != periodUs) {
                writeError(error, errorLen,
                           "frequency differs on shared MCPWM operator");
                return false;
            }
        }
    }
    return true;
}

static int8_t nextFreeSourceS(const outputCandidateInput_t *input,
                              uint8_t *cursor)
{
    while (*cursor < input->table->count) {
        uint8_t sourceS = *cursor;

        (*cursor)++;
        if (input->claims[sourceS] == OUTPUT_CANDIDATE_CLAIM_FREE) {
            return (int8_t)sourceS;
        }
    }
    return OUTPUT_CANDIDATE_SOURCE_NONE;
}

static void appendActiveOutput(const outputCandidateInput_t *input,
                               outputCandidatePlan_t *plan,
                               uint8_t *activeIndex,
                               uint8_t sourceS, uint8_t domain,
                               uint8_t targetChannel, uint32_t frequencyHz)
{
    outputCandidateOutput_t *output = &plan->outputs[*activeIndex];

    output->pin = input->table->descriptors[sourceS].pin;
    output->sourceS = sourceS;
    output->hardwareChannel = *activeIndex;
    output->domain = domain;
    output->targetChannel = targetChannel;
    output->frequencyHz = frequencyHz;
    (*activeIndex)++;
    plan->activeCount = *activeIndex;
}

static uint8_t countUniqueBits(uint16_t mask)
{
    uint8_t count = 0u;

    while (mask != 0u) {
        count = (uint8_t)(count + (mask & 1u));
        mask = (uint16_t)(mask >> 1);
    }
    return count;
}

bool outputCandidateResolve(const outputCandidateInput_t *input,
                            outputCandidatePlan_t *plan)
{
    uint8_t cursor = 0u;
    uint8_t activeIndex = 0u;
    uint16_t servoMask = 0u;

    if (plan == NULL) {
        return false;
    }
    memset(plan, 0, sizeof(*plan));
    for (uint8_t i = 0u; i < OUTPUT_CANDIDATE_MAX_SERVO_TARGETS; ++i) {
        plan->servoSourceS[i] = OUTPUT_CANDIDATE_SOURCE_NONE;
    }
    if (input == NULL || input->table == NULL) {
        writeError(plan->error, sizeof(plan->error), "invalid input");
        return false;
    }
    if (input->table->descriptors == NULL ||
        input->table->count > OUTPUT_CANDIDATE_CAPACITY) {
        writeError(plan->error, sizeof(plan->error),
                   "candidate table exceeds capacity");
        return false;
    }
    if (input->servoRuleCount > OUTPUT_CANDIDATE_MAX_SERVO_RULES) {
        writeError(plan->error, sizeof(plan->error),
                   "servo rule count exceeds capacity");
        return false;
    }

    plan->motorRequested = input->motorRequested;
    for (uint8_t i = 0u; i < input->servoRuleCount; ++i) {
        uint8_t target = input->servoRuleTargets[i];

        if (target >= OUTPUT_CANDIDATE_MAX_SERVO_TARGETS) {
            writeError(plan->error, sizeof(plan->error),
                       "servo targetChannel out of range");
            return false;
        }
        servoMask = (uint16_t)(servoMask | (uint16_t)(1u << target));
    }
    plan->servoRequested = countUniqueBits(servoMask);

    for (uint8_t motor = 0u;
         motor < input->motorRequested &&
         activeIndex < OUTPUT_CANDIDATE_MAX_ACTIVE;
         ++motor) {
        int8_t sourceS = nextFreeSourceS(input, &cursor);

        if (sourceS == OUTPUT_CANDIDATE_SOURCE_NONE) {
            break;
        }
        appendActiveOutput(input, plan, &activeIndex, (uint8_t)sourceS,
                           OUTPUT_CANDIDATE_DOMAIN_MOTOR,
                           OUTPUT_CANDIDATE_NO_TARGET_CHANNEL,
                           input->motorFrequencyHz);
        plan->motorAssigned++;
    }
    plan->motorMissing = plan->motorAssigned < plan->motorRequested;

    for (uint8_t target = 0u; target < OUTPUT_CANDIDATE_MAX_SERVO_TARGETS;
         ++target) {
        int8_t sourceS;

        if ((servoMask & (uint16_t)(1u << target)) == 0u) {
            continue;
        }
        if (activeIndex >= OUTPUT_CANDIDATE_MAX_ACTIVE) {
            continue;
        }
        sourceS = nextFreeSourceS(input, &cursor);
        if (sourceS == OUTPUT_CANDIDATE_SOURCE_NONE) {
            continue;
        }
        appendActiveOutput(input, plan, &activeIndex, (uint8_t)sourceS,
                           OUTPUT_CANDIDATE_DOMAIN_SERVO, target,
                           input->servoFrequencyHz);
        plan->servoSourceS[target] = sourceS;
        plan->servoAssigned++;
    }
    plan->unassignedServoCount =
        (uint8_t)(plan->servoRequested - plan->servoAssigned);

    plan->frequencyValid = outputCandidateValidateFrequency(
        plan->outputs, plan->activeCount, plan->error, sizeof(plan->error));
    if (!plan->frequencyValid) {
        return false;
    }
    if (plan->motorMissing) {
        writeError(plan->error, sizeof(plan->error),
                   "required motor output missing");
        return false;
    }
    return true;
}
