#include "pwm/output_model.h"

#if TARGET_OUTPUT_MODEL_CANDIDATE_S

#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "config/param.h"
#include "config/port_config.h"
#include "control/mixer.h"
#include "pwm/output_candidate.h"

#ifndef TARGET_FEATURE_LED_STRIP_DEFAULT
#define TARGET_FEATURE_LED_STRIP_DEFAULT 1
#endif
#ifndef TARGET_FEATURE_STATUS_LED_DEFAULT
#define TARGET_FEATURE_STATUS_LED_DEFAULT 1
#endif
#ifndef TARGET_VBAT_ADC_CHANNEL_DEFAULT
#define TARGET_VBAT_ADC_CHANNEL_DEFAULT 0
#endif
#ifndef TARGET_CURRENT_ADC_CHANNEL_DEFAULT
#define TARGET_CURRENT_ADC_CHANNEL_DEFAULT 0
#endif
#ifndef TARGET_MOTOR_PWM_HZ
#define TARGET_MOTOR_PWM_HZ 400u
#endif
#define OUTPUT_MODEL_SERVO_FALLBACK_HZ 50u

extern bool paramGet(const char *name, int32_t *out) __attribute__((weak));
extern bool halI2cIsReady(void) __attribute__((weak));

static const outputCandidateDescriptor_t s_candidates[] = TARGET_OUTPUT_CANDIDATES;
_Static_assert(sizeof(s_candidates) / sizeof(s_candidates[0]) ==
                   TARGET_OUTPUT_CANDIDATE_COUNT,
               "candidate descriptor count must match TARGET_OUTPUT_CANDIDATE_COUNT");
_Static_assert(TARGET_OUTPUT_CANDIDATE_COUNT <= OUTPUT_CANDIDATE_CAPACITY,
               "candidate pool must fit the candidate capacity");

static const outputCandidateTable_t s_candidateTable = {
    s_candidates,
    TARGET_OUTPUT_CANDIDATE_COUNT,
};

#define OUTPUT_MODEL_PIN_UNKNOWN 0xFFu

static outputCandidatePlan_t s_plan;
static uint8_t s_claims[OUTPUT_CANDIDATE_CAPACITY];
static uint8_t s_claimConflicts[OUTPUT_CANDIDATE_CAPACITY];

static bool fail(char *error, size_t errorLen, const char *text)
{
    if (error != NULL && errorLen > 0u) {
        (void)snprintf(error, errorLen, "%s", text);
    }
    return false;
}

static int32_t paramIntOr(const char *name, int32_t fallback)
{
    int32_t value = fallback;

    if (paramGet != NULL && paramGet(name, &value)) {
        return value;
    }
    return fallback;
}

static bool paramBoolOr(const char *name, bool fallback)
{
    return paramIntOr(name, fallback ? 1 : 0) != 0;
}

static int8_t candidateIndexForPin(int pin)
{
    for (uint8_t i = 0u; i < TARGET_OUTPUT_CANDIDATE_COUNT; ++i) {
        if (s_candidates[i].pin == pin) {
            return (int8_t)i;
        }
    }
    return (int8_t)-1;
}

static void claimPin(outputCandidateInput_t *input, int pin, uint8_t claim)
{
    int8_t index = candidateIndexForPin(pin);
    uint8_t idx;

    if (index < 0 || (uint8_t)index >= TARGET_OUTPUT_CANDIDATE_COUNT ||
        (uint8_t)index >= OUTPUT_CANDIDATE_CAPACITY) {
        return;
    }
    idx = (uint8_t)index;
    if (input->claims[idx] == OUTPUT_CANDIDATE_CLAIM_FREE) {
        input->claims[idx] = claim;
        s_claims[idx] = claim;
    } else if (input->claims[idx] != claim) {
        s_claimConflicts[idx] = 1u;
    }
}

static bool addAdcClaim(outputCandidateInput_t *input, const char *name,
                        int32_t fallbackChannel, int pin1, int pin2,
                        bool hasPins, char *error, size_t errorLen)
{
    int32_t channel = paramIntOr(name, fallbackChannel);
    int pin;

    if (channel <= 0) {
        return true;
    }
    if (channel > 2) {
        return fail(error, errorLen, "ADC channel out of range");
    }
    if (!hasPins) {
        return fail(error, errorLen, "ADC channel has no pin");
    }
    pin = channel == 1 ? pin1 : pin2;
    claimPin(input, pin, OUTPUT_CANDIDATE_CLAIM_ADC);
    return true;
}

static void addPortClaims(outputCandidateInput_t *input, uint32_t functionMask,
                          portProvider_t rxProvider, int rxPin, int txPin)
{
    portFunction_t fn;
    portProvider_t provider;
    serialCommMode_t mode;
    bool rxWanted;
    bool txWanted;

    if (!portFunctionFromMask(functionMask, &fn) ||
        fn == PORT_FUNCTION_NONE) {
        return;
    }
    provider = portConfigMaskProvider(functionMask, rxProvider);
    if (!portConfigCommMode(functionMask, provider, &mode, NULL, 0)) {
        return;
    }
    rxWanted = mode != SERIAL_COMM_SIMPLEX_TX;
    txWanted = mode != SERIAL_COMM_SIMPLEX_RX;
    if (rxWanted && rxPin >= 0) {
        claimPin(input, rxPin, OUTPUT_CANDIDATE_CLAIM_UART_RX);
    }
    if (txWanted && txPin >= 0) {
        claimPin(input, txPin, OUTPUT_CANDIDATE_CLAIM_UART_TX);
    }
}

static void addSerialClaims(outputCandidateInput_t *input)
{
    for (uint8_t port = 0u; port < PORT_CONFIG_PORT_COUNT; ++port) {
        int row = serialPortToRow(port);
        int rxPin = -1;
        int txPin = -1;

        if (row < 0) {
            continue;
        }
        switch (port) {
        case 0u:
#if defined(TARGET_PORT0_RX)
            rxPin = TARGET_PORT0_RX;
#endif
#if defined(TARGET_PORT0_TX)
            txPin = TARGET_PORT0_TX;
#endif
            break;
        case 1u:
#if defined(TARGET_PORT1_RX)
            rxPin = TARGET_PORT1_RX;
#endif
#if defined(TARGET_PORT1_TX)
            txPin = TARGET_PORT1_TX;
#endif
            break;
        case 2u:
#if defined(TARGET_LP_UART) && TARGET_LP_UART
#if defined(TARGET_LP_UART_RX)
            rxPin = TARGET_LP_UART_RX;
#endif
#if defined(TARGET_LP_UART_TX) && defined(TARGET_LP_UART_TX_ENABLE) && \
    TARGET_LP_UART_TX_ENABLE
            txPin = TARGET_LP_UART_TX;
#endif
#elif defined(TARGET_PORT2_ENABLE) && TARGET_PORT2_ENABLE
#if defined(TARGET_PORT2_RX)
            rxPin = TARGET_PORT2_RX;
#endif
#if defined(TARGET_PORT2_TX)
            txPin = TARGET_PORT2_TX;
#endif
#endif
            break;
        default:
            break;
        }
        addPortClaims(input, serialConfig.portConfigs[row].functionMask,
                      serialConfig.serialRxProvider, rxPin, txPin);
    }
}

static void addFeatureClaims(outputCandidateInput_t *input)
{
#if defined(TARGET_LED_STRIP_GPIO)
    if (paramBoolOr("feature_led_strip",
                    TARGET_FEATURE_LED_STRIP_DEFAULT != 0)) {
        claimPin(input, TARGET_LED_STRIP_GPIO, OUTPUT_CANDIDATE_CLAIM_LED_STRIP);
    }
#endif
#if defined(TARGET_STATUS_LED_GPIO)
    if (paramBoolOr("feature_status_led",
                    TARGET_FEATURE_STATUS_LED_DEFAULT != 0)) {
        claimPin(input, TARGET_STATUS_LED_GPIO,
                 OUTPUT_CANDIDATE_CLAIM_STATUS_LED);
    }
#endif
}

static bool addAdcClaims(outputCandidateInput_t *input, char *error,
                         size_t errorLen)
{
#if defined(ADC_CHANNEL_1_PIN) && defined(ADC_CHANNEL_2_PIN)
    if (!addAdcClaim(input, "vbat_adc_channel",
                     TARGET_VBAT_ADC_CHANNEL_DEFAULT,
                     ADC_CHANNEL_1_PIN, ADC_CHANNEL_2_PIN, true, error,
                     errorLen)) {
        return false;
    }
    return addAdcClaim(input, "current_adc_channel",
                       TARGET_CURRENT_ADC_CHANNEL_DEFAULT,
                       ADC_CHANNEL_1_PIN, ADC_CHANNEL_2_PIN, true, error,
                       errorLen);
#else
    return addAdcClaim(input, "vbat_adc_channel",
                       TARGET_VBAT_ADC_CHANNEL_DEFAULT, -1, -1, false, error,
                       errorLen) &&
           addAdcClaim(input, "current_adc_channel",
                       TARGET_CURRENT_ADC_CHANNEL_DEFAULT, -1, -1, false,
                       error, errorLen);
#endif
}

static void addI2cClaims(outputCandidateInput_t *input)
{
#if TARGET_I2C_SUPPORT && defined(TARGET_I2C_SDA) && defined(TARGET_I2C_SCL)
    if (halI2cIsReady != NULL && halI2cIsReady()) {
        claimPin(input, TARGET_I2C_SDA, OUTPUT_CANDIDATE_CLAIM_I2C);
        claimPin(input, TARGET_I2C_SCL, OUTPUT_CANDIDATE_CLAIM_I2C);
    }
#else
    (void)input;
#endif
}

static bool addServoRuleTargets(outputCandidateInput_t *input, char *error,
                                size_t errorLen)
{
    uint8_t ruleCount = mixerLoadTable();
    uint16_t targetMask = 0u;

    for (uint8_t i = 0u; i < ruleCount; ++i) {
        servoMixer_t rule;

        if (!servoMixerGet(i, &rule)) {
            break;
        }
        if (rule.targetChannel >= OUTPUT_CANDIDATE_MAX_SERVO_TARGETS) {
            return fail(error, errorLen, "servo targetChannel out of range");
        }
        targetMask = (uint16_t)(targetMask | (1u << rule.targetChannel));
    }
    input->servoRuleCount = 0u;
    for (uint8_t target = 0u; target < OUTPUT_CANDIDATE_MAX_SERVO_TARGETS;
         ++target) {
        if ((targetMask & (uint16_t)(1u << target)) != 0u) {
            input->servoRuleTargets[input->servoRuleCount++] = target;
        }
    }
    return true;
}

static bool buildInput(outputCandidateInput_t *input, char *error,
                       size_t errorLen)
{
    int32_t servoHz;

    memset(input, 0, sizeof(*input));
    input->table = &s_candidateTable;
    input->motorRequested = motorMixerRuleCount();
    input->motorFrequencyHz = TARGET_MOTOR_PWM_HZ;
    servoHz = paramIntOr("servo_pwm_rate",
                         (int32_t)OUTPUT_MODEL_SERVO_FALLBACK_HZ);
    if (servoHz <= 0) {
        servoHz = (int32_t)OUTPUT_MODEL_SERVO_FALLBACK_HZ;
    }
    input->servoFrequencyHz = (uint32_t)servoHz;

    addSerialClaims(input);
    addFeatureClaims(input);
    if (!addAdcClaims(input, error, errorLen)) {
        return false;
    }
    addI2cClaims(input);
    return addServoRuleTargets(input, error, errorLen);
}

static void clearPlan(outputCandidatePlan_t *plan, const char *error)
{
    memset(plan, 0, sizeof(*plan));
    for (uint8_t i = 0u; i < OUTPUT_CANDIDATE_MAX_SERVO_TARGETS; ++i) {
        plan->servoSourceS[i] = OUTPUT_CANDIDATE_SOURCE_NONE;
    }
    if (error != NULL && error[0] != '\0') {
        (void)snprintf(plan->error, sizeof(plan->error), "%s", error);
    }
}

const outputCandidateTable_t *outputModelCandidateTable(void)
{
    return &s_candidateTable;
}

bool outputModelResolve(outputCandidatePlan_t *out)
{
    outputCandidateInput_t input;
    char error[OUTPUT_CANDIDATE_ERROR_LEN] = "";

    if (out == NULL) {
        return false;
    }
    memset(s_claims, 0, sizeof(s_claims));
    memset(s_claimConflicts, 0, sizeof(s_claimConflicts));
    if (!buildInput(&input, error, sizeof(error))) {
        clearPlan(out, error);
        return false;
    }
    return outputCandidateResolve(&input, out);
}

bool outputModelRefresh(void)
{
    return outputModelResolve(&s_plan);
}

const outputCandidatePlan_t *outputModelPlan(void)
{
    return &s_plan;
}

#if defined(OUTPUT_MODEL_TEST_HOOKS)
void outputModelTestSetPlan(const outputCandidatePlan_t *plan)
{
    if (plan != NULL) {
        s_plan = *plan;
    }
}
#endif

const char *outputModelLastError(void)
{
    return s_plan.error;
}

uint8_t outputModelActiveCount(void)
{
    if (s_plan.activeCount > TARGET_PWM_CHANNELS) {
        return TARGET_PWM_CHANNELS;
    }
    return s_plan.activeCount;
}

int8_t outputModelActivePin(uint8_t hardwareChannel)
{
    if (hardwareChannel >= s_plan.activeCount) {
        return -1;
    }
    return s_plan.outputs[hardwareChannel].pin;
}

uint8_t outputModelActiveDomain(uint8_t hardwareChannel)
{
    if (hardwareChannel >= s_plan.activeCount) {
        return OUTPUT_DOMAIN_SERVO;
    }
    return s_plan.outputs[hardwareChannel].domain;
}

uint8_t outputModelCandidatePinClaim(int8_t pin)
{
    int8_t index = candidateIndexForPin(pin);
    uint8_t idx;

    if (index < 0 || (uint8_t)index >= TARGET_OUTPUT_CANDIDATE_COUNT) {
        return OUTPUT_MODEL_PIN_UNKNOWN;
    }
    idx = (uint8_t)index;
    if (s_claimConflicts[idx] != 0u) {
        return OUTPUT_MODEL_PIN_UNKNOWN;
    }
    return s_claims[idx];
}

bool outputModelCandidatePinClaimedBy(int8_t pin, uint8_t claim)
{
    int8_t index = candidateIndexForPin(pin);
    uint16_t capability = 0u;
    uint8_t idx;

    if (index < 0 || (uint8_t)index >= TARGET_OUTPUT_CANDIDATE_COUNT) {
        return false;
    }
    idx = (uint8_t)index;
    if (claim == OUTPUT_CANDIDATE_CLAIM_LED_STRIP) {
        capability = OUTPUT_CANDIDATE_CAP_LED_STRIP;
    } else if (claim == OUTPUT_CANDIDATE_CLAIM_STATUS_LED) {
        capability = OUTPUT_CANDIDATE_CAP_STATUS_LED;
    }
    if (capability != 0u &&
        (s_candidates[idx].capabilities & capability) == 0u) {
        return false;
    }
    return outputModelCandidatePinClaim(pin) == claim;
}

bool outputModelCandidatePinFree(int8_t pin)
{
    return outputModelCandidatePinClaim(pin) == OUTPUT_CANDIDATE_CLAIM_FREE;
}

bool outputModelCandidatePinActive(int8_t pin)
{
    uint8_t count = s_plan.activeCount;

    if (count > OUTPUT_CANDIDATE_MAX_ACTIVE) {
        count = OUTPUT_CANDIDATE_MAX_ACTIVE;
    }
    for (uint8_t i = 0u; i < count; ++i) {
        if (s_plan.outputs[i].pin == pin) {
            return true;
        }
    }
    return false;
}

#else

bool outputModelRefresh(void)
{
    return true;
}

uint8_t outputModelActiveCount(void)
{
    return outputSlotCount();
}

int8_t outputModelActivePin(uint8_t hardwareChannel)
{
    return outputSlotPin(hardwareChannel);
}

uint8_t outputModelActiveDomain(uint8_t hardwareChannel)
{
    return outputSlotDomain(hardwareChannel);
}

#endif
