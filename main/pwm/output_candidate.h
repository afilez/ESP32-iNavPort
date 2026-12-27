/*
 * Pure candidate S output model: runtime claim subtraction, motor-first and
 * servo-next allocation, and ESP32-C6 frequency-group validation.
 *
 * This module is HAL-free and TARGET-free.  The caller supplies the candidate
 * descriptor table and runtime declarations; the resolver never reads
 * parameters, storage, serial configuration, GPIO or TARGET macros.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "hal_pwm.h"
#include "pwm/timer_override.h"

#define OUTPUT_CANDIDATE_CAPACITY              16u
#define OUTPUT_CANDIDATE_MAX_ACTIVE            HAL_PWM_MAX_CHANNELS
#define OUTPUT_CANDIDATE_MAX_SERVO_RULES       32u
#define OUTPUT_CANDIDATE_MAX_SERVO_TARGETS     16u
#define OUTPUT_CANDIDATE_ERROR_LEN             64u
#define OUTPUT_CANDIDATE_NO_TARGET_CHANNEL     0xFFu
#define OUTPUT_CANDIDATE_SOURCE_NONE           ((int8_t)-1)
#define OUTPUT_CANDIDATE_MAX_TIMERS            TIMER_OUTPUT_OVERRIDE_COUNT

typedef enum {
    OUTPUT_CANDIDATE_CAP_PWM        = 1u << 0,
    OUTPUT_CANDIDATE_CAP_ADC        = 1u << 1,
    OUTPUT_CANDIDATE_CAP_UART_TX    = 1u << 2,
    OUTPUT_CANDIDATE_CAP_UART_RX    = 1u << 3,
    OUTPUT_CANDIDATE_CAP_LED_STRIP  = 1u << 4,
    OUTPUT_CANDIDATE_CAP_STATUS_LED = 1u << 5,
    OUTPUT_CANDIDATE_CAP_I2C        = 1u << 6,
} outputCandidateCapability_e;

typedef enum {
    OUTPUT_CANDIDATE_CLAIM_FREE = 0,
    OUTPUT_CANDIDATE_CLAIM_UART_TX,
    OUTPUT_CANDIDATE_CLAIM_UART_RX,
    OUTPUT_CANDIDATE_CLAIM_LED_STRIP,
    OUTPUT_CANDIDATE_CLAIM_STATUS_LED,
    OUTPUT_CANDIDATE_CLAIM_ADC,
    OUTPUT_CANDIDATE_CLAIM_I2C,
} outputCandidateClaim_e;

typedef enum {
    OUTPUT_CANDIDATE_DOMAIN_SERVO = 0,
    OUTPUT_CANDIDATE_DOMAIN_MOTOR = 1,
} outputCandidateDomain_e;

typedef enum {
    OUTPUT_CANDIDATE_USE_MOTOR = 1u << 0,
    OUTPUT_CANDIDATE_USE_SERVO = 1u << 1,
    OUTPUT_CANDIDATE_USE_LED   = 1u << 2,
} outputCandidateUsage_e;

typedef struct {
    int8_t   pin;
    uint16_t capabilities; /* outputCandidateCapability_e bits */
    uint8_t  virtualTimer; /* grouped 0-based virtual timer for MSP reporting */
    uint16_t allowedUsage; /* outputCandidateUsage_e bits */
} outputCandidateDescriptor_t;

typedef struct {
    const outputCandidateDescriptor_t *descriptors;
    uint8_t count;
} outputCandidateTable_t;

typedef struct {
    const outputCandidateTable_t *table;
    uint8_t claims[OUTPUT_CANDIDATE_CAPACITY]; /* indexed by fixed source S */
    uint8_t motorRequested;
    uint8_t servoRuleTargets[OUTPUT_CANDIDATE_MAX_SERVO_RULES];
    uint8_t servoRuleCount;
    uint32_t motorFrequencyHz;
    uint32_t servoFrequencyHz;
    uint8_t servoProtocol;   /* servoProtocol_t */
    uint8_t timerModes[OUTPUT_CANDIDATE_MAX_TIMERS];
} outputCandidateInput_t;

typedef struct {
    int8_t   pin;
    uint8_t  sourceS;         /* 0-based fixed S index (S1 = 0) */
    uint8_t  hardwareChannel; /* 0..OUTPUT_CANDIDATE_MAX_ACTIVE-1 */
    uint8_t  domain;          /* outputCandidateDomain_e */
    uint8_t  targetChannel;   /* servo rule target; 0xFF for motor */
    bool     hasRule;         /* servo rule-backed; false for gap slots */
    uint32_t frequencyHz;
} outputCandidateOutput_t;

typedef struct {
    outputCandidateOutput_t outputs[OUTPUT_CANDIDATE_MAX_ACTIVE];
    uint8_t activeCount;
    uint8_t motorRequested;
    uint8_t motorAssigned;
    uint8_t servoRequested;       /* span = 1 + max - min */
    uint8_t servoAssigned;        /* logical slots satisfied (SBUS or PWM) */
    uint8_t unassignedServoCount;
    bool    motorMissing;
    bool    frequencyValid;
    int8_t  servoSourceS[OUTPUT_CANDIDATE_MAX_SERVO_TARGETS];
    uint8_t servoProtocol;   /* servoProtocol_t */
    uint8_t servoMinTarget;  /* first target in the servo span */
    char    error[OUTPUT_CANDIDATE_ERROR_LEN];
} outputCandidatePlan_t;

uint8_t outputCandidateTableCount(const outputCandidateTable_t *table);
const outputCandidateDescriptor_t *outputCandidateTableAt(
    const outputCandidateTable_t *table, uint8_t sourceS);

uint16_t outputCandidateEffectiveUsage(const outputCandidateInput_t *input,
                                       uint8_t sourceS);

/*
 * Mirror the ESP32-C6 HAL grouping rules: outputs[0..5] are LEDC slots with
 * first-fit periods and at most four distinct period groups; outputs[6..11]
 * are MCPWM slots where slot index % 3 shares one operator period.
 */
bool outputCandidateValidateFrequency(const outputCandidateOutput_t *outputs,
                                     uint8_t count,
                                     char *error, size_t errorLen);

/*
 * Resolve the candidate plan.  Returns true only when every requested motor
 * and servo slot (including gaps) is assigned and frequency grouping succeeds.
 * Invalid input produces a zero plan; shortage or frequency failure keeps the
 * partial plan and reports an error.  The resolver performs one TARGET-order
 * scan with no backtracking or runtime refresh.
 */
bool outputCandidateResolve(const outputCandidateInput_t *input,
                            outputCandidatePlan_t *plan);
