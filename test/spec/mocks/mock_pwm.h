#pragma once

#include <stdbool.h>
#include <stdint.h>

#define MOCK_PWM_LEDC_CHANNELS   6
#define MOCK_PWM_LEDC_TIMERS     4
#define MOCK_PWM_MCPWM_CHANNELS  6
#define MOCK_PWM_MCPWM_OPERATORS 3

void mockPwmReset(void);
void mockPwmFailLedcTimer(void);
void mockPwmFailLedcChannel(uint8_t channel);
void mockPwmFailMcpwm(void);

bool mockPwmConfiguredLedc(uint8_t channel);
bool mockPwmLedcEnabled(uint8_t channel);
bool mockPwmLedcTimerPaused(uint8_t timer);
int mockPwmLedcPin(uint8_t channel);
uint32_t mockPwmLedcDuty(uint8_t channel);
int mockPwmLedcTimerIndex(uint8_t channel);
bool mockPwmLedcTimerConfigured(uint8_t timer);
uint32_t mockPwmLedcFrequency(uint8_t timer);
uint8_t mockPwmLedcResolution(uint8_t timer);

bool mockPwmConfiguredMcpwm(uint8_t index);
int mockPwmMcpwmPin(uint8_t index);
uint32_t mockPwmMcpwmCompare(uint8_t index);
bool mockPwmMcpwmRunning(uint8_t index);
int mockPwmMcpwmTimerIndex(uint8_t index);
uint32_t mockPwmMcpwmPeriodTicks(uint8_t index);

int mockPwmLedcStops(void);
int mockPwmGpioResets(void);
bool mockPwmGpioResetSeen(int pin);

/* Number of pulse writes (ledc_set_duty + comparator updates) since reset. */
int mockPwmPulseWrites(void);
void mockPwmResetPulseWrites(void);
