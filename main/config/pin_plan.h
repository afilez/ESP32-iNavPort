/*
 * Pin priority plan: board capability, functional requests and ownership.
 *
 * Stage C/D of docs/fc/pin-resource-architecture.md.  This module is pure: it
 * never touches a GPIO or a peripheral driver.  A caller turns board macros and
 * runtime configuration into pinPlanRequest_t entries, the resolver decides
 * the owner, and Stage D consumers read the resulting plan.
 *
 * Priority follows the contract: SPI is the highest priority (1) and the LED
 * strip is the lowest (8).  A numerically smaller priority wins.
 *
 * The owner array is indexed by pin number (0..63).  UART arrays are indexed
 * by logical port 0..3.  I2C requests use index 0 for SDA and index 1 for SCL;
 * other owners ignore the index except for UART idempotency and PWM slot
 * identity.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "port_config.h"
#include "sensors/adc.h"

#define PIN_PLAN_PIN_COUNT      64u
#define PIN_PLAN_UART_COUNT     4u
#define PIN_PLAN_MAX_REQUESTS   32u

typedef enum {
    PIN_PRIORITY_SPI = 1,
    PIN_PRIORITY_I2C = 2,
    PIN_PRIORITY_UART = 3,
    PIN_PRIORITY_ADC = 4,
    PIN_PRIORITY_MOTOR = 5,
    PIN_PRIORITY_SERVO = 6,
    PIN_PRIORITY_STATUS_LED = 7,
    PIN_PRIORITY_LED_STRIP = 8,
} pinPriority_t;

typedef enum {
    PIN_OWNER_NONE = 0,
    PIN_OWNER_SPI,
    PIN_OWNER_I2C,
    PIN_OWNER_UART_TX,
    PIN_OWNER_UART_RX,
    PIN_OWNER_ADC,
    PIN_OWNER_MOTOR,
    PIN_OWNER_SERVO,
    PIN_OWNER_STATUS_LED,
    PIN_OWNER_LED_STRIP,
    PIN_OWNER_BEEPER,
    PIN_OWNER_BOOT,
    PIN_OWNER_USB,
} pinOwner_t;

typedef struct {
    int8_t       pin;        /* -1 = pad absent, 0..63 = pad number */
    pinOwner_t   owner;
    uint8_t      index;      /* UART port, I2C line (0=SDA/1=SCL) or slot */
    pinPriority_t priority;
    bool         required;   /* a missing or blocked pad is an error */
    bool         exclusive;  /* the claim can never be reclaimed */
} pinPlanRequest_t;

typedef struct {
    bool       valid;
    pinOwner_t owner[PIN_PLAN_PIN_COUNT];
    int8_t     uartTx[PIN_PLAN_UART_COUNT];
    int8_t     uartRx[PIN_PLAN_UART_COUNT];
    bool       uartTxEnabled[PIN_PLAN_UART_COUNT];
    bool       uartRxEnabled[PIN_PLAN_UART_COUNT];
    /* Fixed PWM channel slots, indexed by TARGET_OUTPUT_SLOTS position.  The
     * stored value is the GPIO route only; it does not select a timer.  On
     * ESP32-C6 the slot's LEDC channel / MCPWM operator selects the timer, and
     * the PWM HAL groups those channels by requested base frequency.  A
     * rejected/absent/conflicted slot keeps -1; slots are never compacted. */
    int8_t     pwmSlotPins[PIN_RESOURCE_MAX_OUTPUTS];
    uint8_t    pwmSlotCount;   /* fixed candidate slot count, not available count */
    /* Logical ADC channel -> currently owned GPIO, indexed by adcChannel_e.
     * Index 0 is ADC_CHN_NONE and stays -1; a blocked or disabled channel is
     * -1 and the shared ADC layer reads 0 for it. */
    int8_t     adcPins[ADC_CHN_COUNT];
    int8_t     i2cSda;
    int8_t     i2cScl;
    int8_t     statusLed;
    int8_t     ledStrip;
    uint8_t    droppedCount;
} pinPlan_t;

/*
 * Resolve requests into a plan.  Requests are processed from the highest
 * priority to the lowest; equal priorities keep their input order.  The
 * result is order-independent for different priorities and is written to
 * *out only on success.
 */
bool pinPlanResolve(const pinPlanRequest_t *requests, size_t count,
                    pinPlan_t *out, char *err, size_t errLen);

/*
 * Build the request list for one runtime serial configuration.  Board macros
 * provide capability, serialConfig and the feature parameters provide the
 * functional requests.  A required pad that is absent is emitted as pin = -1
 * so the resolver reports it; optional absent pads are skipped.
 */
bool pinPlanBuild(const serialConfig_t *cfg, pinPlanRequest_t *requests,
                  size_t maxRequests, size_t *outCount, char *err,
                  size_t errLen);

/*
 * Rebuild the global plan from cfg.  The previous plan stays untouched when
 * the build or resolve step fails; pinPlanLastError() then holds the reason.
 */
bool pinPlanRefresh(const serialConfig_t *cfg);
const pinPlan_t *pinPlanGet(void);

/* GPIO route for a fixed PWM channel slot (0..PIN_RESOURCE_MAX_OUTPUTS-1), or
 * -1 when the plan is invalid, the slot is out of range, or no pin was accepted
 * for that slot.  The value does not select a timer; the PWM HAL maps the slot
 * to an LEDC channel / MCPWM operator and groups channels by base frequency.
 * Slots are indexed like TARGET_OUTPUT_SLOTS; there is no compaction. */
int8_t pinPlanPwmSlotPin(uint8_t slot);

/*
 * GPIO currently owned by a logical ADC channel (ADC_CHN_1..ADC_CHN_MAX), or
 * -1 when the channel is not requested, was blocked by a higher-priority
 * request, or the plan is invalid.
 */
int8_t pinPlanAdcPin(uint8_t channel);

#if defined(PIN_PLAN_TEST_HOOKS)
/* Test-only: override one fixed slot entry after pinPlanRefresh(). */
void pinPlanTestSetSlotPin(uint8_t slot, int8_t pin);
#endif

/* Reason for the last failed pinPlanRefresh(), or an empty string. */
const char *pinPlanLastError(void);

const char *pinOwnerName(pinOwner_t owner);
const char *pinPriorityName(pinPriority_t priority);
