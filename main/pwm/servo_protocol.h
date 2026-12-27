/*
 * Servo output protocol selection.
 *
 * Reference: iNav 8.0 src/main/drivers/pwm_mapping.h:51-54 and
 * src/main/fc/settings.yaml:37-38,1455-1459.  Values match the iNav wire/CLI
 * lookup indices: PWM=0, SBUS=1, SBUS_PWM=2.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    SERVO_PROTOCOL_PWM = 0,
    SERVO_PROTOCOL_SBUS = 1,
    SERVO_PROTOCOL_SBUS_PWM = 2,
} servoProtocol_t;

static inline bool servoProtocolIsValid(int32_t value)
{
    return value >= (int32_t)SERVO_PROTOCOL_PWM &&
           value <= (int32_t)SERVO_PROTOCOL_SBUS_PWM;
}

static inline uint8_t servoProtocolFromValue(int32_t value)
{
    return servoProtocolIsValid(value) ? (uint8_t)value
                                       : (uint8_t)SERVO_PROTOCOL_PWM;
}

/* iNav servosUseHardwareTimers(): PWM and SBUS_PWM drive hardware timers. */
static inline bool servoProtocolUsesPwm(uint8_t protocol)
{
    return protocol == (uint8_t)SERVO_PROTOCOL_PWM ||
           protocol == (uint8_t)SERVO_PROTOCOL_SBUS_PWM;
}

/* iNav pwmServoPreconfigure(): SBUS and SBUS_PWM open the SBUS transmitter. */
static inline bool servoProtocolUsesSbus(uint8_t protocol)
{
    return protocol == (uint8_t)SERVO_PROTOCOL_SBUS ||
           protocol == (uint8_t)SERVO_PROTOCOL_SBUS_PWM;
}
