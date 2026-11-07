/*
 * Output slot table: per-TARGET pin, domain, frequency and protocol.
 *
 * A slot is a fixed PWM channel slot.  Its pin is only the GPIO route; on
 * ESP32-C6 the channel (LEDC 0..5 / MCPWM 6..11) selects the timer, and the
 * PWM HAL groups channels by base frequency.  There is no pin-to-timer map.
 *
 * This module is deliberately HAL-free.  The console, the serial port-config
 * table and the host tests link it without a PWM backend; pwm_output.c is the
 * only consumer that turns a slot into a HAL channel.
 */
#pragma once

#include <stdint.h>

typedef enum {
    OUTPUT_DOMAIN_SERVO = 0,
    OUTPUT_DOMAIN_MOTOR = 1,
} outputDomain_e;

typedef struct {
    int8_t   pin;
    uint8_t  domain;        /* outputDomain_e */
    uint16_t frequencyHz;   /* 0 = follow the domain rate parameter (E5) */
    uint8_t  protocol;      /* motor slots: 0 = inherit motor_pwm_protocol (E5) */
} outputSlotConfig_t;       /* 1+1+2+1 = 5 -> padded 6 */

_Static_assert(sizeof(outputSlotConfig_t) == 6,
               "outputSlotConfig_t must stay 6 bytes");

uint8_t  outputSlotCount(void);
int8_t   outputSlotPin(uint8_t slot);          /* -1 when out of range */
uint8_t  outputSlotDomain(uint8_t slot);       /* OUTPUT_DOMAIN_* */
uint8_t  outputSlotProtocol(uint8_t slot);     /* motor slots: 0 = inherit motor_pwm_protocol */
uint16_t outputSlotFrequencyHz(uint8_t slot);  /* 0 = inherit the domain rate parameter */

#if defined(OUTPUT_SLOT_TEST_HOOKS)
void     outputSlotTestSetDomain(uint8_t slot, uint8_t domain);
#endif
