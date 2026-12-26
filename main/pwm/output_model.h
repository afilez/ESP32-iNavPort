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
#include "pwm/output_candidate.h"

const outputCandidateTable_t *outputModelCandidateTable(void);
bool outputModelResolve(outputCandidatePlan_t *out);
bool outputModelBootResolve(void);
const outputCandidatePlan_t *outputModelPlan(void);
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
#endif
