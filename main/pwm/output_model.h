/*
 * Compile-time output-model seam.
 *
 * Legacy targets expose their fixed outputSlot table through the adapter;
 * candidate targets resolve the candidate S model from the live serial,
 * feature, ADC and mixer configuration into a cached active plan.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "target_config.h"
#include "pwm/output_slot.h"

#if TARGET_OUTPUT_MODEL_CANDIDATE_S
#include "config/port_config.h"
#endif

#if TARGET_OUTPUT_MODEL_CANDIDATE_S
#include "pwm/output_candidate.h"
#include "pwm/timer_override.h"

typedef struct {
    outputCandidatePlan_t bootPlan;
    uint8_t bootClaims[OUTPUT_CANDIDATE_CAPACITY];
    uint8_t bootClaimConflicts[OUTPUT_CANDIDATE_CAPACITY];
    uint8_t bootServoMin;
    uint8_t bootServoMax;
    uint8_t bootServoSpan;
    uint8_t bootMotorCount;
    uint32_t bootServoPwmRateHz;
    uint8_t bootMotorPwmProtocol;
    uint8_t bootServoProtocol;
    uint8_t bootAdcVbatChannel;
    uint8_t bootAdcCurrentChannel;
    bool bootLedStripEnabled;
    int8_t bootLedStripPin;
    serialConfig_t bootSerialConfig;
    bool bootMotorDirectionInverted;
    uint8_t bootTimerModes[TIMER_OUTPUT_OVERRIDE_COUNT];
} outputBootSnapshot_t;

const outputCandidateTable_t *outputModelCandidateTable(void);
uint8_t outputModelVirtualTimerCount(void);
uint16_t outputModelCandidateAllowedUsage(uint8_t sourceS);
bool outputModelCandidateLedMode(uint8_t sourceS);
int8_t outputModelTimerLedPin(void);
int8_t outputModelActiveLedPin(void);
bool outputTimerModeSetConfig(uint8_t timer, uint8_t mode);
bool outputModelResolve(outputCandidatePlan_t *out);
bool outputModelBootResolve(void);
bool outputModelBootResolvedOk(void);
const outputBootSnapshot_t *outputModelBootSnapshot(void);
const outputCandidatePlan_t *outputModelPlan(void);
bool outputParamRuntimeGuard(const char *name, int32_t in,
                             const char **reason);
const char *outputModelLastError(void);
uint8_t outputModelActiveCount(void);
int8_t outputModelActivePin(uint8_t hardwareChannel);
uint8_t outputModelActiveDomain(uint8_t hardwareChannel);
uint8_t outputModelCandidatePinClaim(int8_t pin);
bool outputModelCandidatePinClaimedBy(int8_t pin, uint8_t claim);
bool outputModelCandidatePinInTable(int8_t pin);
bool outputModelCandidatePinFree(int8_t pin);
bool outputModelCandidatePinActive(int8_t pin);
#if defined(OUTPUT_MODEL_TEST_HOOKS)
void outputModelTestSetPlan(const outputCandidatePlan_t *plan);
#endif
#else
bool outputModelBootResolve(void);
uint8_t outputModelActiveCount(void);
int8_t outputModelActivePin(uint8_t hardwareChannel);
uint8_t outputModelActiveDomain(uint8_t hardwareChannel);
uint8_t outputModelVirtualTimerCount(void);
uint16_t outputModelCandidateAllowedUsage(uint8_t sourceS);
bool outputModelCandidateLedMode(uint8_t sourceS);
int8_t outputModelTimerLedPin(void);
int8_t outputModelActiveLedPin(void);
bool outputTimerModeSetConfig(uint8_t timer, uint8_t mode);
#endif
