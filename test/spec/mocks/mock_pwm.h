#pragma once

#include <stdbool.h>
#include <stdint.h>

#define MOCK_PWM_LEDC_CHANNELS  6
#define MOCK_PWM_MCPWM_CHANNELS 3

void mockPwmReset(void);
void mockPwmFailLedcTimer(void);
void mockPwmFailLedcChannel(uint8_t channel);
void mockPwmFailMcpwm(void);

bool mockPwmConfiguredLedc(uint8_t channel);
int mockPwmLedcPin(uint8_t channel);
uint32_t mockPwmLedcDuty(uint8_t channel);

bool mockPwmConfiguredMcpwm(uint8_t index);
int mockPwmMcpwmPin(uint8_t index);
uint32_t mockPwmMcpwmCompare(uint8_t index);
bool mockPwmMcpwmRunning(uint8_t index);

int mockPwmLedcStops(void);
int mockPwmGpioResets(void);
bool mockPwmGpioResetSeen(int pin);
