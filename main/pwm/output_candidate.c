#include "pwm/output_candidate.h"

#include <stdio.h>
#include <string.h>

#include "pwm/servo_protocol.h"

#define OUTPUT_CANDIDATE_LEDC_CHANNELS    6u
#define OUTPUT_CANDIDATE_LEDC_TIMERS      4u
#define OUTPUT_CANDIDATE_MCPWM_OPERATORS  3u
#define OUTPUT_CANDIDATE_PERIOD_SCALE     1000000UL

_Static_assert(OUTPUT_CANDIDATE_MAX_ACTIVE == 12u,
               "candidate active cap must match the ESP32-C6 PWM HAL");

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

static uint16_t descriptorEffectiveUsage(
    const outputCandidateInput_t *input,
    const outputCandidateDescriptor_t *descriptor)
{
    uint16_t allowed;
    uint8_t mode = TIMER_OUTPUT_MODE_AUTO;

    if (descriptor == NULL) {
        return 0u;
    }
    allowed = descriptor->allowedUsage;
    if (input != NULL && descriptor->virtualTimer < OUTPUT_CANDIDATE_MAX_TIMERS) {
        mode = input->timerModes[descriptor->virtualTimer];
    }
    switch (mode) {
    case TIMER_OUTPUT_MODE_MOTORS:
        allowed &= OUTPUT_CANDIDATE_USE_MOTOR;
        break;
    case TIMER_OUTPUT_MODE_SERVOS:
        allowed &= OUTPUT_CANDIDATE_USE_SERVO;
        break;
    case TIMER_OUTPUT_MODE_LED:
        allowed = 0u;
        break;
    case TIMER_OUTPUT_MODE_AUTO:
    default:
        break;
    }
    return allowed;
}

uint16_t outputCandidateEffectiveUsage(const outputCandidateInput_t *input,
                                       uint8_t sourceS)
{
    if (input == NULL || input->table == NULL ||
        input->table->descriptors == NULL ||
        sourceS >= input->table->count ||
        sourceS >= OUTPUT_CANDIDATE_CAPACITY) {
        return 0u;
    }
    return descriptorEffectiveUsage(input,
                                    &input->table->descriptors[sourceS]);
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

static void initializePlan(outputCandidatePlan_t *plan)
{
    memset(plan, 0, sizeof(*plan));
    for (uint8_t i = 0u; i < OUTPUT_CANDIDATE_MAX_SERVO_TARGETS; ++i) {
        plan->servoSourceS[i] = OUTPUT_CANDIDATE_SOURCE_NONE;
    }
}

static void appendActiveOutput(const outputCandidateInput_t *input,
                               outputCandidatePlan_t *plan,
                               uint8_t *activeIndex,
                               uint8_t sourceS, uint8_t domain,
                               uint8_t targetChannel, bool hasRule,
                               uint32_t frequencyHz)
{
    outputCandidateOutput_t *output = &plan->outputs[*activeIndex];

    output->pin = input->table->descriptors[sourceS].pin;
    output->sourceS = sourceS;
    output->hardwareChannel = *activeIndex;
    output->domain = domain;
    output->targetChannel = targetChannel;
    output->hasRule = hasRule;
    output->frequencyHz = frequencyHz;
    (*activeIndex)++;
    plan->activeCount = *activeIndex;
}

static void writeShortageError(outputCandidatePlan_t *plan)
{
    const char *suffix = "";

    if (plan->activeCount >= OUTPUT_CANDIDATE_MAX_ACTIVE) {
        suffix = " (active cap)";
    }
    if (plan->motorMissing && plan->unassignedServoCount > 0u) {
        (void)snprintf(plan->error, sizeof(plan->error),
                       "required motor and servo outputs missing%s", suffix);
    } else if (plan->motorMissing) {
        (void)snprintf(plan->error, sizeof(plan->error),
                       "required motor output missing%s", suffix);
    } else {
        (void)snprintf(plan->error, sizeof(plan->error),
                       "required servo output missing%s", suffix);
    }
}

bool outputCandidateResolve(const outputCandidateInput_t *input,
                            outputCandidatePlan_t *plan)
{
    uint8_t activeIndex = 0u;
    uint8_t servoOrdinal = 0u;
    uint8_t minTarget = 0u;
    uint8_t maxTarget = 0u;
    uint8_t span = 0u;
    uint16_t servoMask = 0u;
    bool servoPhase;
    bool sbusOnly;

    if (plan == NULL) {
        return false;
    }
    initializePlan(plan);
    if (input == NULL || input->table == NULL) {
        writeError(plan->error, sizeof(plan->error), "invalid input");
        return false;
    }
    if (!servoProtocolIsValid((int32_t)input->servoProtocol)) {
        writeError(plan->error, sizeof(plan->error),
                   "servo protocol out of range");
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
    for (uint8_t i = 0u; i < input->servoRuleCount; ++i) {
        if (input->servoRuleTargets[i] >=
            OUTPUT_CANDIDATE_MAX_SERVO_TARGETS) {
            writeError(plan->error, sizeof(plan->error),
                       "servo targetChannel out of range");
            return false;
        }
    }

    plan->motorRequested = input->motorRequested;
    if (input->servoRuleCount > 0u) {
        minTarget = OUTPUT_CANDIDATE_MAX_SERVO_TARGETS;
        for (uint8_t i = 0u; i < input->servoRuleCount; ++i) {
            uint8_t target = input->servoRuleTargets[i];

            servoMask = (uint16_t)(servoMask | (uint16_t)(1u << target));
            if (target < minTarget) {
                minTarget = target;
            }
            if (target > maxTarget) {
                maxTarget = target;
            }
        }
        span = (uint8_t)(1u + (uint8_t)(maxTarget - minTarget));
    }
    plan->servoRequested = span;
    plan->servoProtocol = input->servoProtocol;
    plan->servoMinTarget = span != 0u ? minTarget : 0u;
    sbusOnly = input->servoProtocol == (uint8_t)SERVO_PROTOCOL_SBUS;
    servoPhase = input->motorRequested == 0u;

    for (uint8_t sourceS = 0u;
         sourceS < input->table->count &&
         activeIndex < OUTPUT_CANDIDATE_MAX_ACTIVE;
         ++sourceS) {
        const outputCandidateDescriptor_t *descriptor =
            &input->table->descriptors[sourceS];

        if (input->claims[sourceS] != OUTPUT_CANDIDATE_CLAIM_FREE) {
            continue;
        }
        if (!servoPhase) {
            if ((descriptorEffectiveUsage(input, descriptor) &
                 OUTPUT_CANDIDATE_USE_MOTOR) == 0u) {
                continue;
            }
            appendActiveOutput(input, plan, &activeIndex, sourceS,
                               OUTPUT_CANDIDATE_DOMAIN_MOTOR,
                               OUTPUT_CANDIDATE_NO_TARGET_CHANNEL, false,
                               input->motorFrequencyHz);
            plan->motorAssigned++;
            if (plan->motorAssigned >= input->motorRequested) {
                servoPhase = true;
                if (sbusOnly) {
                    break;
                }
            }
        } else if (sbusOnly) {
            break;
        } else {
            uint8_t target;
            bool hasRule;

            if (servoOrdinal >= span) {
                break;
            }
            if ((descriptorEffectiveUsage(input, descriptor) &
                 OUTPUT_CANDIDATE_USE_SERVO) == 0u) {
                continue;
            }
            target = (uint8_t)(minTarget + servoOrdinal);
            hasRule =
                (servoMask & (uint16_t)(1u << target)) != 0u;
            appendActiveOutput(input, plan, &activeIndex, sourceS,
                               OUTPUT_CANDIDATE_DOMAIN_SERVO, target,
                               hasRule, input->servoFrequencyHz);
            plan->servoSourceS[target] = (int8_t)sourceS;
            plan->servoAssigned++;
            servoOrdinal++;
        }
    }
    plan->motorMissing = plan->motorAssigned < plan->motorRequested;
    if (sbusOnly) {
        /*
         * Pure SBUS has no hardware timer allocation: the complete servo span
         * is satisfied by the serial SBUS transmitter, not by PWM candidates.
         */
        plan->servoAssigned = span;
        plan->unassignedServoCount = 0u;
    } else {
        plan->unassignedServoCount =
            (uint8_t)(plan->servoRequested - plan->servoAssigned);
    }

    plan->frequencyValid = outputCandidateValidateFrequency(
        plan->outputs, plan->activeCount, plan->error, sizeof(plan->error));
    if (!plan->frequencyValid) {
        return false;
    }
    if (plan->motorMissing || plan->unassignedServoCount > 0u) {
        writeShortageError(plan);
        return false;
    }
    return true;
}
