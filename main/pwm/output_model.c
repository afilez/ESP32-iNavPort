#include "pwm/output_model.h"

#if TARGET_OUTPUT_MODEL_CANDIDATE_S
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "config/feature_map.h"
#include "config/output_config_guard.h"
#include "config/param.h"
#include "config/pg.h"
#include "config/port_config.h"
#include "control/mixer.h"
#include "pwm/output_candidate.h"
#include "pwm/timer_override.h"
#include "sensors/adc.h"
#include "sensors/battery.h"
#include "pwm/servo_protocol.h"

#ifndef TARGET_FEATURE_LED_STRIP_DEFAULT
#define TARGET_FEATURE_LED_STRIP_DEFAULT 1
#endif
#ifndef TARGET_VBAT_ADC_CHANNEL_DEFAULT
#define TARGET_VBAT_ADC_CHANNEL_DEFAULT 0
#endif
#ifndef TARGET_CURRENT_ADC_CHANNEL_DEFAULT
#define TARGET_CURRENT_ADC_CHANNEL_DEFAULT 0
#endif
#ifndef TARGET_VBAT_METER_TYPE_DEFAULT
#define TARGET_VBAT_METER_TYPE_DEFAULT 0
#endif
#ifndef TARGET_CURRENT_METER_TYPE_DEFAULT
#define TARGET_CURRENT_METER_TYPE_DEFAULT 0
#endif
#ifndef TARGET_FEATURE_MASK_DEFAULT
#define TARGET_FEATURE_MASK_DEFAULT FEATURE_LOCAL_DEFAULT
#endif
#if !defined(TARGET_MOTOR_PWM_HZ)
#error "TARGET_MOTOR_PWM_HZ must be defined by the TARGET header"
#endif
#define OUTPUT_MODEL_SERVO_FALLBACK_HZ 50u

extern bool paramGet(const char *name, int32_t *out) __attribute__((weak));
extern void mixerBootSnapshotCapture(void) __attribute__((weak));
extern void portConfigBootSnapshotCapture(const portConfig_t *resolved)
    __attribute__((weak));
extern void ledConfigBootSnapshotCapture(void) __attribute__((weak));
extern void adcBootSnapshotCapture(void) __attribute__((weak));
extern bool ledConfigFeatureEnabled(void) __attribute__((weak));
extern int8_t ledConfigActiveStripPin(void) __attribute__((weak));
extern void ledConfigSetStripPin(int8_t pin) __attribute__((weak));
extern bool mixerActiveMotorDirectionInverted(void) __attribute__((weak));
extern const serialConfig_t *serialConfigActive(void) __attribute__((weak));
extern uint8_t adcActiveVbatChannel(void) __attribute__((weak));
extern uint8_t adcActiveCurrentChannel(void) __attribute__((weak));
extern bool mixerActiveServoRuleGet(uint8_t ruleIndex, servoMixer_t *out)
    __attribute__((weak));

/*
 * Host fixtures that link output_model without pg.c still need the timer-mode
 * config view; the firmware and full host targets use the strong pg.c copy.
 */
__attribute__((weak)) uint8_t timerOutputModes[TIMER_OUTPUT_OVERRIDE_COUNT];
__attribute__((weak)) uint8_t timerOutputModeConfigGet(uint8_t timer)
{
    return timer < TIMER_OUTPUT_OVERRIDE_COUNT ? timerOutputModes[timer]
                                               : TIMER_OUTPUT_MODE_AUTO;
}
__attribute__((weak)) bool timerOutputModeConfigSet(uint8_t timer,
                                                     uint8_t mode)
{
    if (timer >= TIMER_OUTPUT_OVERRIDE_COUNT ||
        !timerOutputModeIsValid((int32_t)mode)) {
        return false;
    }
    timerOutputModes[timer] = mode;
    return true;
}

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

static outputBootSnapshot_t s_bootSnapshot;
static bool s_bootResolvedOk;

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
        s_bootSnapshot.bootClaims[idx] = claim;
    } else if (input->claims[idx] != claim) {
        s_bootSnapshot.bootClaimConflicts[idx] = 1u;
    }
}

static int8_t explicitTimerLedPin(const uint8_t *modes)
{
    for (uint8_t i = 0u; i < TARGET_OUTPUT_CANDIDATE_COUNT; ++i) {
        uint8_t timer = s_candidates[i].virtualTimer;

        if (timer < TIMER_OUTPUT_OVERRIDE_COUNT &&
            modes[timer] == TIMER_OUTPUT_MODE_LED) {
            return s_candidates[i].pin;
        }
    }
    return -1;
}

static int8_t effectiveLedPin(const uint8_t *modes, int8_t configuredPin)
{
    int8_t explicitPin = explicitTimerLedPin(modes);
    int8_t index;

    if (explicitPin >= 0) {
        return explicitPin;
    }
    if (configuredPin < 0) {
        return -1;
    }
    index = candidateIndexForPin(configuredPin);
    if (index < 0) {
        return configuredPin;
    }
    {
        const outputCandidateDescriptor_t *descriptor =
            &s_candidates[(uint8_t)index];
        uint8_t timer = descriptor->virtualTimer;

        if ((descriptor->allowedUsage & OUTPUT_CANDIDATE_USE_LED) != 0u &&
            (timer >= TIMER_OUTPUT_OVERRIDE_COUNT ||
             modes[timer] == TIMER_OUTPUT_MODE_AUTO)) {
            return descriptor->pin;
        }
    }
    return -1;
}

uint8_t outputModelVirtualTimerCount(void)
{
    uint8_t timerCount = 0u;

    for (uint8_t i = 0u; i < TARGET_OUTPUT_CANDIDATE_COUNT; ++i) {
        uint8_t timer = s_candidates[i].virtualTimer;

        if (timer >= timerCount) {
            timerCount = (uint8_t)(timer + 1u);
        }
    }
    return timerCount > TIMER_OUTPUT_OVERRIDE_COUNT
               ? TIMER_OUTPUT_OVERRIDE_COUNT
               : timerCount;
}

int8_t outputModelTimerLedPin(void)
{
    int8_t configuredPin = -1;

#if defined(TARGET_LED_STRIP_GPIO)
    configuredPin = (int8_t)TARGET_LED_STRIP_GPIO;
#endif
    return effectiveLedPin(timerOutputModes, configuredPin);
}

int8_t outputModelActiveLedPin(void)
{
    return effectiveLedPin(s_bootSnapshot.bootTimerModes,
                           s_bootSnapshot.bootLedStripPin);
}

uint16_t outputModelCandidateAllowedUsage(uint8_t sourceS)
{
    outputCandidateInput_t input;

    memset(&input, 0, sizeof(input));
    input.table = &s_candidateTable;
    memcpy(input.timerModes, s_bootSnapshot.bootTimerModes,
           sizeof(input.timerModes));
    return outputCandidateEffectiveUsage(&input, sourceS);
}

bool outputTimerModeSetConfig(uint8_t timer, uint8_t mode)
{
    if (timer >= outputModelVirtualTimerCount() ||
        !timerOutputModeIsValid((int32_t)mode)) {
        return false;
    }
    if (!outputConfigRuntimeAllowed(true, outputConfigIsArmed(), NULL)) {
        return false;
    }
    return timerOutputModeConfigSet(timer, mode);
}

bool outputModelCandidateLedMode(uint8_t sourceS)
{
    uint8_t timer;

    if (sourceS >= TARGET_OUTPUT_CANDIDATE_COUNT) {
        return false;
    }
    timer = s_candidates[sourceS].virtualTimer;
    return timer < TIMER_OUTPUT_OVERRIDE_COUNT &&
           s_bootSnapshot.bootTimerModes[timer] == TIMER_OUTPUT_MODE_LED;
}

static bool addAdcClaim(outputCandidateInput_t *input, uint8_t channel,
                        int pin1, int pin2, bool hasPins, char *error,
                        size_t errorLen)
{
    int pin;

    if (channel <= 0u) {
        return true;
    }
    if (channel > 2u) {
        return fail(error, errorLen, "ADC channel out of range");
    }
    if (!hasPins) {
        return fail(error, errorLen, "ADC channel has no pin");
    }
    pin = channel == 1u ? pin1 : pin2;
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
        addPortClaims(input,
                      s_bootSnapshot.bootSerialConfig.portConfigs[row].functionMask,
                      s_bootSnapshot.bootSerialConfig.serialRxProvider, rxPin, txPin);
    }
}

static void addFeatureClaims(outputCandidateInput_t *input)
{
    int8_t ledPin = outputModelActiveLedPin();

    if (s_bootSnapshot.bootLedStripEnabled && ledPin >= 0 &&
        outputModelCandidatePinInTable(ledPin)) {
        claimPin(input, ledPin, OUTPUT_CANDIDATE_CLAIM_LED_STRIP);
    }
    (void)input;
}

static bool addAdcClaims(outputCandidateInput_t *input, char *error,
                         size_t errorLen)
{
#if defined(ADC_CHANNEL_1_PIN) && defined(ADC_CHANNEL_2_PIN)
    if (!addAdcClaim(input, s_bootSnapshot.bootAdcVbatChannel,
                     ADC_CHANNEL_1_PIN, ADC_CHANNEL_2_PIN, true, error,
                     errorLen)) {
        return false;
    }
    return addAdcClaim(input, s_bootSnapshot.bootAdcCurrentChannel,
                       ADC_CHANNEL_1_PIN, ADC_CHANNEL_2_PIN, true, error,
                       errorLen);
#else
    return addAdcClaim(input, s_bootSnapshot.bootAdcVbatChannel,
                       -1, -1, false, error, errorLen) &&
           addAdcClaim(input, s_bootSnapshot.bootAdcCurrentChannel,
                       -1, -1, false, error, errorLen);
#endif
}

static bool activeServoRule(uint8_t index, servoMixer_t *rule)
{
    if (mixerActiveServoRuleGet != NULL) {
        return mixerActiveServoRuleGet(index, rule);
    }
    return servoMixerGet(index, rule);
}

static bool addServoRuleTargets(outputCandidateInput_t *input, char *error,
                                size_t errorLen)
{
    uint8_t ruleCount = mixerLoadTable();

    if (ruleCount > OUTPUT_CANDIDATE_MAX_SERVO_RULES) {
        return fail(error, errorLen, "servo rule count exceeds capacity");
    }
    input->servoRuleCount = 0u;
    for (uint8_t i = 0u; i < ruleCount; ++i) {
        servoMixer_t rule;

        if (!activeServoRule(i, &rule)) {
            break;
        }
        if (rule.targetChannel >= OUTPUT_CANDIDATE_MAX_SERVO_TARGETS) {
            return fail(error, errorLen, "servo targetChannel out of range");
        }
        input->servoRuleTargets[input->servoRuleCount++] = rule.targetChannel;
    }
    return true;
}

static bool buildInput(outputCandidateInput_t *input, char *error,
                       size_t errorLen)
{
    memset(input, 0, sizeof(*input));
    input->table = &s_candidateTable;
    input->motorRequested = motorMixerRuleCount();
    input->motorFrequencyHz = TARGET_MOTOR_PWM_HZ;
    input->servoFrequencyHz = s_bootSnapshot.bootServoPwmRateHz;
    input->servoProtocol = s_bootSnapshot.bootServoProtocol;
    memcpy(input->timerModes, s_bootSnapshot.bootTimerModes,
           sizeof(input->timerModes));

    addSerialClaims(input);
    addFeatureClaims(input);
    if (!addAdcClaims(input, error, errorLen)) {
        return false;
    }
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

static uint8_t adcByteChannel(int32_t value)
{
    if (value <= 0) {
        return 0u;
    }
    if (value > 255) {
        return 255u;
    }
    return (uint8_t)value;
}

static uint32_t configFeatureMask(void)
{
    return (uint32_t)paramIntOr("feature_mask",
                                (int32_t)TARGET_FEATURE_MASK_DEFAULT);
}

static uint8_t effectiveAdcChannel(int32_t configured, int32_t meterType,
                                   uint32_t featureMask, bool vbat)
{
    bool active = vbat ? adcVbatMeterUsesAdc(featureMask, meterType)
                       : adcCurrentMeterUsesAdc(featureMask, meterType);

    return active ? adcByteChannel(configured) : 0u;
}

static void captureBootSnapshot(void)
{
    int32_t servoHz;
    int32_t protocol;
    int32_t servoProtocol;
    uint8_t ruleCount;
    uint8_t minTarget = 0xFFu;
    uint8_t maxTarget = 0u;
    int8_t explicitLedPin;

    memcpy(s_bootSnapshot.bootTimerModes, timerOutputModes,
           sizeof(s_bootSnapshot.bootTimerModes));
    explicitLedPin = explicitTimerLedPin(s_bootSnapshot.bootTimerModes);

    if (mixerBootSnapshotCapture != NULL) {
        mixerBootSnapshotCapture();
    }
    if (portConfigBootSnapshotCapture != NULL) {
        portConfigBootSnapshotCapture(NULL);
    }
    if (explicitLedPin >= 0 && ledConfigSetStripPin != NULL) {
        ledConfigSetStripPin(explicitLedPin);
    }
    if (ledConfigBootSnapshotCapture != NULL) {
        ledConfigBootSnapshotCapture();
    }
    if (adcBootSnapshotCapture != NULL) {
        adcBootSnapshotCapture();
    }

    if (serialConfigActive != NULL) {
        s_bootSnapshot.bootSerialConfig = *serialConfigActive();
    } else {
        s_bootSnapshot.bootSerialConfig = serialConfig;
    }

#if defined(TARGET_LED_STRIP_GPIO)
    s_bootSnapshot.bootLedStripPin = (int8_t)TARGET_LED_STRIP_GPIO;
#else
    s_bootSnapshot.bootLedStripPin = -1;
#endif
    if (ledConfigFeatureEnabled != NULL) {
        s_bootSnapshot.bootLedStripEnabled = ledConfigFeatureEnabled();
    } else {
        s_bootSnapshot.bootLedStripEnabled =
            paramBoolOr("feature_led_strip",
                        TARGET_FEATURE_LED_STRIP_DEFAULT != 0);
    }
    if (ledConfigActiveStripPin != NULL) {
        s_bootSnapshot.bootLedStripPin = ledConfigActiveStripPin();
    }
    s_bootSnapshot.bootLedStripPin = effectiveLedPin(
        s_bootSnapshot.bootTimerModes, s_bootSnapshot.bootLedStripPin);

    if (adcActiveVbatChannel != NULL) {
        s_bootSnapshot.bootAdcVbatChannel = adcActiveVbatChannel();
    } else {
        s_bootSnapshot.bootAdcVbatChannel = effectiveAdcChannel(
            paramIntOr("vbat_adc_channel", TARGET_VBAT_ADC_CHANNEL_DEFAULT),
            paramIntOr("vbat_meter_type", TARGET_VBAT_METER_TYPE_DEFAULT),
            configFeatureMask(), true);
    }
    if (adcActiveCurrentChannel != NULL) {
        s_bootSnapshot.bootAdcCurrentChannel = adcActiveCurrentChannel();
    } else {
        s_bootSnapshot.bootAdcCurrentChannel = effectiveAdcChannel(
            paramIntOr("current_adc_channel",
                       TARGET_CURRENT_ADC_CHANNEL_DEFAULT),
            paramIntOr("current_meter_type",
                       TARGET_CURRENT_METER_TYPE_DEFAULT),
            configFeatureMask(), false);
    }

    servoHz = paramIntOr("servo_pwm_rate",
                         (int32_t)OUTPUT_MODEL_SERVO_FALLBACK_HZ);
    if (servoHz <= 0) {
        servoHz = (int32_t)OUTPUT_MODEL_SERVO_FALLBACK_HZ;
    }
    s_bootSnapshot.bootServoPwmRateHz = (uint32_t)servoHz;

    protocol = paramIntOr("motor_pwm_protocol", 0);
    s_bootSnapshot.bootMotorPwmProtocol =
        (protocol > 0 && protocol <= (int32_t)UINT8_MAX)
            ? (uint8_t)protocol
            : 0u;

    servoProtocol = paramIntOr("servo_protocol", SERVO_PROTOCOL_PWM);
    s_bootSnapshot.bootServoProtocol =
        servoProtocolFromValue(servoProtocol);

    if (mixerActiveMotorDirectionInverted != NULL) {
        s_bootSnapshot.bootMotorDirectionInverted =
            mixerActiveMotorDirectionInverted();
    } else {
        s_bootSnapshot.bootMotorDirectionInverted =
            paramBoolOr("motor_direction_inverted", false);
    }

    ruleCount = mixerLoadTable();
    if (ruleCount > OUTPUT_CANDIDATE_MAX_SERVO_RULES) {
        ruleCount = OUTPUT_CANDIDATE_MAX_SERVO_RULES;
    }
    for (uint8_t i = 0u; i < ruleCount; ++i) {
        servoMixer_t rule;

        if (!activeServoRule(i, &rule) || rule.rate == 0) {
            break;
        }
        if (rule.targetChannel < minTarget) {
            minTarget = rule.targetChannel;
        }
        if (rule.targetChannel > maxTarget) {
            maxTarget = rule.targetChannel;
        }
    }
    if (ruleCount == 0u || minTarget == 0xFFu) {
        s_bootSnapshot.bootServoMin = 0u;
        s_bootSnapshot.bootServoMax = 0u;
        s_bootSnapshot.bootServoSpan = 0u;
    } else {
        s_bootSnapshot.bootServoMin = minTarget;
        s_bootSnapshot.bootServoMax = maxTarget;
        s_bootSnapshot.bootServoSpan =
            (uint8_t)(1u + (uint8_t)(maxTarget - minTarget));
    }
    s_bootSnapshot.bootMotorCount = motorMixerRuleCount();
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
    memset(s_bootSnapshot.bootClaims, 0, sizeof(s_bootSnapshot.bootClaims));
    memset(s_bootSnapshot.bootClaimConflicts, 0,
           sizeof(s_bootSnapshot.bootClaimConflicts));
    if (!buildInput(&input, error, sizeof(error))) {
        memset(s_bootSnapshot.bootClaims, 0, sizeof(s_bootSnapshot.bootClaims));
        memset(s_bootSnapshot.bootClaimConflicts, 0,
               sizeof(s_bootSnapshot.bootClaimConflicts));
        clearPlan(out, error);
        return false;
    }
    return outputCandidateResolve(&input, out);
}

bool outputModelBootResolve(void)
{
    bool ok;

    captureBootSnapshot();
    ok = outputModelResolve(&s_bootSnapshot.bootPlan);
    s_bootResolvedOk = ok;
    return ok;
}

bool outputModelBootResolvedOk(void)
{
    return s_bootResolvedOk;
}

const outputBootSnapshot_t *outputModelBootSnapshot(void)
{
    return &s_bootSnapshot;
}

static int8_t adcClaimCandidatePin(uint8_t channel)
{
    int8_t pin;

    if (channel == 0u || channel > 2u) {
        return -1;
    }
    pin = adcChannelPin(channel);
    if (pin < 0 || candidateIndexForPin(pin) < 0) {
        return -1;
    }
    return pin;
}

bool outputParamRuntimeGuard(const char *name, int32_t in,
                             const char **reason)
{
    bool affects = false;

    if (name == NULL) {
        return outputConfigRuntimeAllowed(false, outputConfigIsArmed(), reason);
    }
    if (strcmp(name, "feature_led_strip") == 0) {
        int8_t ledPin = outputModelActiveLedPin();
        bool oldClaim;
        bool newClaim;

        oldClaim = ledPin >= 0 && s_bootSnapshot.bootLedStripEnabled &&
                   outputModelCandidatePinInTable(ledPin);
        newClaim = ledPin >= 0 && in != 0 &&
                   outputModelCandidatePinInTable(ledPin);
        affects = oldClaim != newClaim;
    } else if (strcmp(name, "vbat_adc_channel") == 0) {
        uint32_t featureMask = configFeatureMask();
        int32_t meterType =
            paramIntOr("vbat_meter_type", TARGET_VBAT_METER_TYPE_DEFAULT);
        uint8_t newChannel =
            effectiveAdcChannel(in, meterType, featureMask, true);

        affects = adcClaimCandidatePin(s_bootSnapshot.bootAdcVbatChannel) !=
                  adcClaimCandidatePin(newChannel);
    } else if (strcmp(name, "current_adc_channel") == 0) {
        uint32_t featureMask = configFeatureMask();
        int32_t meterType =
            paramIntOr("current_meter_type", TARGET_CURRENT_METER_TYPE_DEFAULT);
        uint8_t newChannel =
            effectiveAdcChannel(in, meterType, featureMask, false);

        affects = adcClaimCandidatePin(s_bootSnapshot.bootAdcCurrentChannel) !=
                  adcClaimCandidatePin(newChannel);
    } else if (strcmp(name, "vbat_meter_type") == 0) {
        uint32_t featureMask = configFeatureMask();
        int32_t channel =
            paramIntOr("vbat_adc_channel", TARGET_VBAT_ADC_CHANNEL_DEFAULT);
        uint8_t newChannel =
            effectiveAdcChannel(channel, in, featureMask, true);

        affects = adcClaimCandidatePin(s_bootSnapshot.bootAdcVbatChannel) !=
                  adcClaimCandidatePin(newChannel);
    } else if (strcmp(name, "current_meter_type") == 0) {
        uint32_t featureMask = configFeatureMask();
        int32_t channel =
            paramIntOr("current_adc_channel",
                       TARGET_CURRENT_ADC_CHANNEL_DEFAULT);
        uint8_t newChannel =
            effectiveAdcChannel(channel, in, featureMask, false);

        affects = adcClaimCandidatePin(s_bootSnapshot.bootAdcCurrentChannel) !=
                  adcClaimCandidatePin(newChannel);
    } else if (strcmp(name, "motor_pwm_protocol") == 0) {
        uint8_t protocol =
            (in > 0 && in <= (int32_t)UINT8_MAX) ? (uint8_t)in : 0u;

        affects = s_bootSnapshot.bootMotorCount != 0u &&
                  protocol != s_bootSnapshot.bootMotorPwmProtocol;
    } else if (strcmp(name, "servo_pwm_rate") == 0) {
        uint32_t hz = in > 0 ? (uint32_t)in
                             : OUTPUT_MODEL_SERVO_FALLBACK_HZ;

        affects = hz != s_bootSnapshot.bootServoPwmRateHz;
    } else if (strcmp(name, "servo_protocol") == 0) {
        affects = servoProtocolFromValue(in) !=
                  s_bootSnapshot.bootServoProtocol;
    } else if (strcmp(name, "motor_direction_inverted") == 0) {
        affects = (in != 0) != s_bootSnapshot.bootMotorDirectionInverted;
    }
    return outputConfigRuntimeAllowed(affects, outputConfigIsArmed(), reason);
}

const outputCandidatePlan_t *outputModelPlan(void)
{
    return &s_bootSnapshot.bootPlan;
}

#if defined(OUTPUT_MODEL_TEST_HOOKS)
void outputModelTestSetPlan(const outputCandidatePlan_t *plan)
{
    if (plan != NULL) {
        s_bootSnapshot.bootPlan = *plan;
        s_bootResolvedOk = plan->error[0] == '\0';
    }
}
#endif

const char *outputModelLastError(void)
{
    return s_bootSnapshot.bootPlan.error;
}

uint8_t outputModelActiveCount(void)
{
    if (s_bootSnapshot.bootPlan.activeCount > OUTPUT_CANDIDATE_MAX_ACTIVE) {
        return OUTPUT_CANDIDATE_MAX_ACTIVE;
    }
    return s_bootSnapshot.bootPlan.activeCount;
}

int8_t outputModelActivePin(uint8_t hardwareChannel)
{
    if (hardwareChannel >= s_bootSnapshot.bootPlan.activeCount) {
        return -1;
    }
    return s_bootSnapshot.bootPlan.outputs[hardwareChannel].pin;
}

uint8_t outputModelActiveDomain(uint8_t hardwareChannel)
{
    if (hardwareChannel >= s_bootSnapshot.bootPlan.activeCount) {
        return OUTPUT_DOMAIN_SERVO;
    }
    return s_bootSnapshot.bootPlan.outputs[hardwareChannel].domain;
}

uint8_t outputModelCandidatePinClaim(int8_t pin)
{
    int8_t index = candidateIndexForPin(pin);
    uint8_t idx;

    if (index < 0 || (uint8_t)index >= TARGET_OUTPUT_CANDIDATE_COUNT) {
        return OUTPUT_MODEL_PIN_UNKNOWN;
    }
    idx = (uint8_t)index;
    if (s_bootSnapshot.bootClaimConflicts[idx] != 0u) {
        return OUTPUT_MODEL_PIN_UNKNOWN;
    }
    return s_bootSnapshot.bootClaims[idx];
}

bool outputModelCandidatePinInTable(int8_t pin)
{
    return candidateIndexForPin(pin) >= 0;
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
    if (claim == OUTPUT_CANDIDATE_CLAIM_STATUS_LED) {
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
    uint8_t count = s_bootSnapshot.bootPlan.activeCount;

    if (count > OUTPUT_CANDIDATE_MAX_ACTIVE) {
        count = OUTPUT_CANDIDATE_MAX_ACTIVE;
    }
    for (uint8_t i = 0u; i < count; ++i) {
        if (s_bootSnapshot.bootPlan.outputs[i].pin == pin) {
            return true;
        }
    }
    return false;
}


#else

bool outputModelBootResolve(void)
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

uint8_t outputModelVirtualTimerCount(void)
{
    return 0u;
}

uint16_t outputModelCandidateAllowedUsage(uint8_t sourceS)
{
    (void)sourceS;
    return 0u;
}

bool outputModelCandidateLedMode(uint8_t sourceS)
{
    (void)sourceS;
    return false;
}

int8_t outputModelTimerLedPin(void)
{
    return -1;
}

int8_t outputModelActiveLedPin(void)
{
    return -1;
}

bool outputTimerModeSetConfig(uint8_t timer, uint8_t mode)
{
    (void)timer;
    (void)mode;
    return false;
}

#endif
