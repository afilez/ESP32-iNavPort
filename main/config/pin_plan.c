/*
 * Pin priority allocation (Stage C).
 *
 * The resolver owns the conflict policy; the builder only converts board
 * capability and runtime configuration into requests.  Nothing here programs
 * a pin or calls a consumer, see docs/fc/pin-resource-architecture.md.
 */
#include "pin_plan.h"

#include "config/feature_map.h"
#include "param.h"
#include "pwm/output_slot.h"
#include "sensors/battery.h"
#include "target_config.h"

#ifndef TARGET_FEATURE_LED_STRIP_DEFAULT
#define TARGET_FEATURE_LED_STRIP_DEFAULT 1
#endif
#ifndef TARGET_FEATURE_STATUS_LED_DEFAULT
#define TARGET_FEATURE_STATUS_LED_DEFAULT 1
#endif

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

extern bool halI2cIsReady(void) __attribute__((weak));
extern bool paramGet(const char *name, int32_t *out) __attribute__((weak));
extern uint8_t mixerGetRequiredMotorOutputs(void) __attribute__((weak));
extern uint8_t mixerGetRequiredServoOutputs(void) __attribute__((weak));

typedef struct {
    pinOwner_t    owner;
    uint8_t       index;
    pinPriority_t priority;
    bool          exclusive;
} pinClaim_t;

#define PIN_PLAN_ERROR_LEN 128u

static pinPlan_t s_plan;
static char s_lastError[PIN_PLAN_ERROR_LEN];

static bool fail(char *err, size_t errLen, const char *fmt, ...)
{
    if (err != NULL && errLen > 0) {
        va_list args;

        va_start(args, fmt);
        (void)vsnprintf(err, errLen, fmt, args);
        va_end(args);
    }
    return false;
}

static void storeLastError(const char *message)
{
    if (message == NULL) {
        message = "";
    }
    (void)snprintf(s_lastError, sizeof(s_lastError), "%s", message);
}

static bool priorityHigher(pinPriority_t a, pinPriority_t b)
{
    return (int)a < (int)b;
}

static void bumpDropped(pinPlan_t *plan)
{
    if (plan->droppedCount < UINT8_MAX) {
        ++plan->droppedCount;
    }
}

static void initPlan(pinPlan_t *plan)
{
    uint8_t slotCount = outputSlotCount();

    memset(plan, 0, sizeof(*plan));
    for (size_t i = 0; i < PIN_PLAN_PIN_COUNT; ++i) {
        plan->owner[i] = PIN_OWNER_NONE;
    }
    for (size_t i = 0; i < PIN_PLAN_UART_COUNT; ++i) {
        plan->uartTx[i] = -1;
        plan->uartRx[i] = -1;
    }
    if (slotCount > PIN_RESOURCE_MAX_OUTPUTS) {
        slotCount = PIN_RESOURCE_MAX_OUTPUTS;
    }
    plan->pwmSlotCount = slotCount;
    for (size_t i = 0; i < PIN_RESOURCE_MAX_OUTPUTS; ++i) {
        plan->pwmSlotPins[i] = -1;
    }
    for (size_t i = 0; i < ADC_CHN_COUNT; ++i) {
        plan->adcPins[i] = -1;
    }
    plan->i2cSda = -1;
    plan->i2cScl = -1;
    plan->statusLed = -1;
    plan->ledStrip = -1;
}

static void applyClaim(pinPlan_t *plan, const pinPlanRequest_t *req)
{
    switch (req->owner) {
    case PIN_OWNER_UART_TX:
        plan->uartTx[req->index] = req->pin;
        plan->uartTxEnabled[req->index] = true;
        break;
    case PIN_OWNER_UART_RX:
        plan->uartRx[req->index] = req->pin;
        plan->uartRxEnabled[req->index] = true;
        break;
    case PIN_OWNER_ADC:
        if (req->index > ADC_CHN_NONE && req->index < ADC_CHN_COUNT) {
            plan->adcPins[req->index] = req->pin;
        }
        break;
    case PIN_OWNER_I2C:
        if (req->index == 0u) {
            plan->i2cSda = req->pin;
        } else {
            plan->i2cScl = req->pin;
        }
        break;
    case PIN_OWNER_STATUS_LED:
        plan->statusLed = req->pin;
        break;
    case PIN_OWNER_LED_STRIP:
        plan->ledStrip = req->pin;
        break;
    default:
        break;
    }
}

static void releaseClaim(pinPlan_t *plan, int8_t pin, const pinClaim_t *claim)
{
    switch (claim->owner) {
    case PIN_OWNER_UART_TX:
        if ((uint32_t)claim->index < PIN_PLAN_UART_COUNT &&
            plan->uartTx[claim->index] == pin) {
            plan->uartTx[claim->index] = -1;
            plan->uartTxEnabled[claim->index] = false;
        }
        break;
    case PIN_OWNER_UART_RX:
        if ((uint32_t)claim->index < PIN_PLAN_UART_COUNT &&
            plan->uartRx[claim->index] == pin) {
            plan->uartRx[claim->index] = -1;
            plan->uartRxEnabled[claim->index] = false;
        }
        break;
    case PIN_OWNER_ADC:
        if (claim->index > ADC_CHN_NONE && claim->index < ADC_CHN_COUNT &&
            plan->adcPins[claim->index] == pin) {
            plan->adcPins[claim->index] = -1;
        }
        break;
    case PIN_OWNER_I2C:
        if (claim->index == 0u && plan->i2cSda == pin) {
            plan->i2cSda = -1;
        } else if (claim->index == 1u && plan->i2cScl == pin) {
            plan->i2cScl = -1;
        }
        break;
    case PIN_OWNER_STATUS_LED:
        if (plan->statusLed == pin) {
            plan->statusLed = -1;
        }
        break;
    case PIN_OWNER_LED_STRIP:
        if (plan->ledStrip == pin) {
            plan->ledStrip = -1;
        }
        break;
    default:
        break;
    }
    plan->owner[(size_t)pin] = PIN_OWNER_NONE;
}

static bool validateRequest(const pinPlanRequest_t *req, char *err,
                            size_t errLen)
{
    if ((int)req->owner <= (int)PIN_OWNER_NONE ||
        (int)req->owner > (int)PIN_OWNER_USB) {
        return fail(err, errLen, "Pin %d request has invalid owner %d",
                    (int)req->pin, (int)req->owner);
    }
    if ((int)req->priority < (int)PIN_PRIORITY_SPI ||
        (int)req->priority > (int)PIN_PRIORITY_LED_STRIP) {
        return fail(err, errLen, "Pin %d request %s[%u] has invalid priority %d",
                    (int)req->pin, pinOwnerName(req->owner),
                    (unsigned)req->index, (int)req->priority);
    }
    if ((req->owner == PIN_OWNER_UART_TX ||
         req->owner == PIN_OWNER_UART_RX) &&
        (uint32_t)req->index >= PIN_PLAN_UART_COUNT) {
        return fail(err, errLen, "Pin %d request %s[%u] has invalid UART port",
                    (int)req->pin, pinOwnerName(req->owner),
                    (unsigned)req->index);
    }
    if (req->owner == PIN_OWNER_ADC &&
        (req->index <= ADC_CHN_NONE || req->index >= ADC_CHN_COUNT)) {
        return fail(err, errLen, "Pin %d request %s[%u] has invalid ADC channel",
                    (int)req->pin, pinOwnerName(req->owner),
                    (unsigned)req->index);
    }
    if (req->owner == PIN_OWNER_I2C && req->index > 1u) {
        return fail(err, errLen, "Pin %d request %s[%u] has invalid I2C line",
                    (int)req->pin, pinOwnerName(req->owner),
                    (unsigned)req->index);
    }
    return true;
}

bool pinPlanResolve(const pinPlanRequest_t *requests, size_t count,
                    pinPlan_t *out, char *err, size_t errLen)
{
    pinClaim_t claims[PIN_PLAN_PIN_COUNT];
    pinPlan_t plan;

    if (out == NULL) {
        return fail(err, errLen, "Invalid plan buffer");
    }
    if (requests == NULL && count != 0) {
        return fail(err, errLen, "Invalid request buffer");
    }

    initPlan(&plan);
    memset(claims, 0, sizeof(claims));

    for (size_t i = 0; i < count; ++i) {
        if (!validateRequest(&requests[i], err, errLen)) {
            return false;
        }
    }

    for (int priority = (int)PIN_PRIORITY_SPI;
         priority <= (int)PIN_PRIORITY_LED_STRIP; ++priority) {
        for (size_t i = 0; i < count; ++i) {
            const pinPlanRequest_t *req = &requests[i];
            pinClaim_t *existing;
            bool exclusiveConflict;
            int8_t pin;

            if ((int)req->priority != priority) {
                continue;
            }

            if (req->pin < 0) {
                if (req->required) {
                    return fail(err, errLen,
                                "Pin %d required by %s[%u] is not present on "
                                "this board", (int)req->pin,
                                pinOwnerName(req->owner),
                                (unsigned)req->index);
                }
                bumpDropped(&plan);
                continue;
            }
            if ((int)req->pin >= (int)PIN_PLAN_PIN_COUNT) {
                return fail(err, errLen,
                            "Pin %d requested by %s[%u] is out of range "
                            "(0..%u)", (int)req->pin, pinOwnerName(req->owner),
                            (unsigned)req->index,
                            (unsigned)(PIN_PLAN_PIN_COUNT - 1u));
            }

            pin = req->pin;
            existing = &claims[(size_t)pin];
            if (existing->owner != PIN_OWNER_NONE) {
                if (existing->owner == req->owner &&
                    existing->index == req->index) {
                    continue;
                }

                exclusiveConflict =
                    existing->owner == PIN_OWNER_STATUS_LED ||
                    req->owner == PIN_OWNER_STATUS_LED ||
                    existing->exclusive || req->exclusive;
                if (exclusiveConflict) {
                    return fail(err, errLen,
                                "Pin %d conflict: %s[%u] (priority %s) "
                                "cannot share exclusive %s[%u] (priority %s)",
                                (int)pin, pinOwnerName(req->owner),
                                (unsigned)req->index,
                                pinPriorityName(req->priority),
                                pinOwnerName(existing->owner),
                                (unsigned)existing->index,
                                pinPriorityName(existing->priority));
                }

                if (priorityHigher(existing->priority, req->priority)) {
                    if (req->required) {
                        return fail(err, errLen,
                                    "Pin %d conflict: required %s[%u] "
                                    "(priority %s) is blocked by %s[%u] "
                                    "(priority %s)", (int)pin,
                                    pinOwnerName(req->owner),
                                    (unsigned)req->index,
                                    pinPriorityName(req->priority),
                                    pinOwnerName(existing->owner),
                                    (unsigned)existing->index,
                                    pinPriorityName(existing->priority));
                    }
                    bumpDropped(&plan);
                    continue;
                }

                if (priorityHigher(req->priority, existing->priority)) {
                    releaseClaim(&plan, pin, existing);
                    bumpDropped(&plan);
                } else {
                    return fail(err, errLen,
                                "Pin %d conflict: %s[%u] and %s[%u] both "
                                "have priority %s", (int)pin,
                                pinOwnerName(req->owner),
                                (unsigned)req->index,
                                pinOwnerName(existing->owner),
                                (unsigned)existing->index,
                                pinPriorityName(req->priority));
                }
            }

            claims[(size_t)pin].owner = req->owner;
            claims[(size_t)pin].index = req->index;
            claims[(size_t)pin].priority = req->priority;
            claims[(size_t)pin].exclusive = req->exclusive;
            plan.owner[(size_t)pin] = req->owner;
            applyClaim(&plan, req);
        }
    }

    for (size_t i = 0; i < count; ++i) {
        const pinPlanRequest_t *req = &requests[i];

        if (req->owner != PIN_OWNER_MOTOR && req->owner != PIN_OWNER_SERVO) {
            continue;
        }
        if (req->pin < 0 || (int)req->pin >= (int)PIN_PLAN_PIN_COUNT) {
            continue;
        }
        if ((uint32_t)req->index >= PIN_RESOURCE_MAX_OUTPUTS) {
            continue;
        }
        if (claims[(size_t)req->pin].owner != req->owner ||
            claims[(size_t)req->pin].index != req->index) {
            continue;
        }
        plan.pwmSlotPins[req->index] = req->pin;
    }

    plan.valid = true;
    *out = plan;
    return true;
}

#if defined(TARGET_STATUS_LED_GPIO) || defined(TARGET_LED_STRIP_GPIO)
static bool paramFeature(const char *name, bool fallback)
{
    int32_t value = 0;

    if (paramGet == NULL || !paramGet(name, &value)) {
        return fallback;
    }
    return value != 0;
}
#endif

static bool addRequest(pinPlanRequest_t *requests, size_t maxRequests,
                       size_t *count, int pin, pinOwner_t owner,
                       uint8_t index, pinPriority_t priority, bool required,
                       bool exclusive, char *err, size_t errLen)
{
    pinPlanRequest_t *req;

    if (pin < 0 && !required) {
        return true;
    }
    if (*count >= maxRequests) {
        return fail(err, errLen, "Pin request buffer full (capacity %u)",
                    (unsigned)maxRequests);
    }

    req = &requests[*count];
    memset(req, 0, sizeof(*req));
    req->pin = (int8_t)pin;
    req->owner = owner;
    req->index = index;
    req->priority = priority;
    req->required = required;
    req->exclusive = exclusive;
    ++*count;
    return true;
}

static bool addUartRequests(pinPlanRequest_t *requests, size_t maxRequests,
                            size_t *count, uint8_t port, bool rxWanted,
                            bool rxRequired, bool txWanted, bool txRequired,
                            int rxPin, int txPin, char *err, size_t errLen)
{
    if (rxWanted &&
        !addRequest(requests, maxRequests, count, rxPin, PIN_OWNER_UART_RX,
                    port, PIN_PRIORITY_UART, rxRequired, false, err, errLen)) {
        return false;
    }
    if (txWanted &&
        !addRequest(requests, maxRequests, count, txPin, PIN_OWNER_UART_TX,
                    port, PIN_PRIORITY_UART, txRequired, false, err, errLen)) {
        return false;
    }
    return true;
}

static bool addAdcRequests(pinPlanRequest_t *requests, size_t maxRequests,
                           size_t *count, char *err, size_t errLen)
{
    static const struct {
        const char *channelParam;
        const char *meterParam;
        bool vbat;
    } rows[] = {
        { "vbat_adc_channel", "vbat_meter_type", true },
        { "current_adc_channel", "current_meter_type", false },
    };
    int32_t featureMask = 0;

    if (paramGet == NULL || !paramGet("feature_mask", &featureMask)) {
        return true;
    }

    for (size_t i = 0; i < sizeof(rows) / sizeof(rows[0]); ++i) {
        int32_t value = ADC_CHN_NONE;
        int32_t meterType = 0;
        int pin;
        bool active;

        if (!paramGet(rows[i].meterParam, &meterType)) {
            continue;
        }
        active = rows[i].vbat
                     ? adcVbatMeterUsesAdc((uint32_t)featureMask, meterType)
                     : adcCurrentMeterUsesAdc((uint32_t)featureMask,
                                              meterType);
        if (!active) {
            continue;
        }
        if (!paramGet(rows[i].channelParam, &value) ||
            value <= ADC_CHN_NONE) {
            continue;
        }
        if (value > ADC_CHN_MAX) {
            return fail(err, errLen,
                        "Invalid ADC channel %ld for %s", (long)value,
                        rows[i].channelParam);
        }
        pin = adcChannelPin((uint8_t)value);
        if (pin < 0) {
            return fail(err, errLen,
                        "ADC channel %ld for %s has no pin on this board",
                        (long)value, rows[i].channelParam);
        }
        if (!addRequest(requests, maxRequests, count, pin, PIN_OWNER_ADC,
                        (uint8_t)value, PIN_PRIORITY_ADC, false, false, err,
                        errLen)) {
            return false;
        }
    }
    return true;
}

bool pinPlanBuild(const serialConfig_t *cfg, pinPlanRequest_t *requests,
                  size_t maxRequests, size_t *outCount, char *err,
                  size_t errLen)
{
    if (requests == NULL || outCount == NULL) {
        return fail(err, errLen, "Invalid request buffer");
    }
    *outCount = 0;
    if (cfg == NULL) {
        return fail(err, errLen, "Invalid configuration buffer");
    }

    for (uint8_t port = 0; port < PORT_CONFIG_PORT_COUNT; ++port) {
        int row = serialPortToRow(port);
        portFunction_t fn;
        portProvider_t provider;
        serialCommMode_t commMode;
        uint32_t mask;
        int rxPin = -1;
        int txPin = -1;
        bool rxWanted;
        bool rxRequired;
        bool txWanted;
        bool txRequired;

        if (row < 0) {
            continue;
        }
        mask = cfg->portConfigs[row].functionMask;

        if (!portFunctionFromMask(mask, &fn)) {
            return fail(err, errLen, "Invalid function mask 0x%lx on port %u",
                        (unsigned long)mask, (unsigned)port);
        }
        if (fn == PORT_FUNCTION_NONE) {
            continue;
        }
        provider = portConfigMaskProvider(mask, cfg->serialRxProvider);
        if (!portConfigCommMode(mask, provider, &commMode, err, errLen)) {
            return false;
        }
        switch (commMode) {
        case SERIAL_COMM_SIMPLEX_TX:
            rxWanted = false;
            rxRequired = false;
            txWanted = true;
            txRequired = true;
            break;
        case SERIAL_COMM_SIMPLEX_RX:
            rxWanted = true;
            rxRequired = true;
            txWanted = false;
            txRequired = false;
            break;
        case SERIAL_COMM_HALF_DUPLEX:
        case SERIAL_COMM_FULL_DUPLEX:
        default:
            rxWanted = true;
            rxRequired = true;
            txWanted = true;
            txRequired = true;
            break;
        }

        switch (port) {
        case 0:
#if defined(TARGET_PORT0_TX)
            txPin = TARGET_PORT0_TX;
#endif
#if defined(TARGET_PORT0_RX)
            rxPin = TARGET_PORT0_RX;
#endif
            break;
        case 1:
#if defined(TARGET_PORT1_TX)
            txPin = TARGET_PORT1_TX;
#endif
#if defined(TARGET_PORT1_RX)
            rxPin = TARGET_PORT1_RX;
#endif
            break;
        case 2:
#if defined(TARGET_LP_UART) && TARGET_LP_UART
#if defined(TARGET_LP_UART_RX)
            rxPin = TARGET_LP_UART_RX;
#endif
#if defined(TARGET_LP_UART_TX_ENABLE) && TARGET_LP_UART_TX_ENABLE
#if defined(TARGET_LP_UART_TX)
            txPin = TARGET_LP_UART_TX;
#endif
#endif
#else
#if defined(TARGET_PORT2_TX)
            txPin = TARGET_PORT2_TX;
#endif
#if defined(TARGET_PORT2_RX)
            rxPin = TARGET_PORT2_RX;
#endif
#endif
            break;
        default:
            break;
        }

        if (!addUartRequests(requests, maxRequests, outCount, port, rxWanted,
                             rxRequired, txWanted, txRequired, rxPin, txPin,
                             err, errLen)) {
            return false;
        }
    }

#if defined(TARGET_I2C_SDA) && defined(TARGET_I2C_SCL)
    if (halI2cIsReady != NULL && halI2cIsReady()) {
        if (!addRequest(requests, maxRequests, outCount, TARGET_I2C_SDA,
                        PIN_OWNER_I2C, 0u, PIN_PRIORITY_I2C, true, false, err,
                        errLen)) {
            return false;
        }
        if (!addRequest(requests, maxRequests, outCount, TARGET_I2C_SCL,
                        PIN_OWNER_I2C, 1u, PIN_PRIORITY_I2C, true, false, err,
                        errLen)) {
            return false;
        }
    }
#endif

    if (!addAdcRequests(requests, maxRequests, outCount, err, errLen)) {
        return false;
    }

    {
        uint8_t motorNeeded =
            mixerGetRequiredMotorOutputs != NULL
                ? mixerGetRequiredMotorOutputs()
#ifdef TARGET_MOTOR_OUTPUT_COUNT
                : TARGET_MOTOR_OUTPUT_COUNT;
#else
                : 1u;
#endif
        uint8_t servoNeeded =
            mixerGetRequiredServoOutputs != NULL
                ? mixerGetRequiredServoOutputs()
                : outputSlotCount();
        uint8_t motorSeen = 0;
        uint8_t servoSeen = 0;

        for (uint8_t slot = 0; slot < outputSlotCount(); ++slot) {
            uint8_t domain = outputSlotDomain(slot);
            pinOwner_t owner;
            pinPriority_t priority;

            if (domain == OUTPUT_DOMAIN_MOTOR) {
                if (motorSeen++ >= motorNeeded) {
                    continue;
                }
                owner = PIN_OWNER_MOTOR;
                priority = PIN_PRIORITY_MOTOR;
            } else {
                if (servoSeen++ >= servoNeeded) {
                    continue;
                }
                owner = PIN_OWNER_SERVO;
                priority = PIN_PRIORITY_SERVO;
            }

            if (!addRequest(requests, maxRequests, outCount,
                            outputSlotPin(slot), owner, slot, priority, false,
                            false, err, errLen)) {
                return false;
            }
        }
    }

#if defined(TARGET_STATUS_LED_GPIO)
    if (paramFeature("feature_status_led",
                     TARGET_FEATURE_STATUS_LED_DEFAULT != 0) &&
        !addRequest(requests, maxRequests, outCount, TARGET_STATUS_LED_GPIO,
                    PIN_OWNER_STATUS_LED, 0u, PIN_PRIORITY_STATUS_LED, false,
                    true, err, errLen)) {
        return false;
    }
#endif

#if defined(TARGET_LED_STRIP_GPIO)
    if (paramFeature("feature_led_strip",
                     TARGET_FEATURE_LED_STRIP_DEFAULT != 0) &&
        !addRequest(requests, maxRequests, outCount, TARGET_LED_STRIP_GPIO,
                    PIN_OWNER_LED_STRIP, 0u, PIN_PRIORITY_LED_STRIP, false,
                    false, err, errLen)) {
        return false;
    }
#endif

    return true;
}

bool pinPlanRefresh(const serialConfig_t *cfg)
{
    pinPlanRequest_t requests[PIN_PLAN_MAX_REQUESTS];
    pinPlan_t plan;
    size_t count = 0;
    char err[PIN_PLAN_ERROR_LEN] = "";

    s_lastError[0] = '\0';
    if (cfg == NULL) {
        storeLastError("Invalid configuration buffer");
        return false;
    }
    if (!pinPlanBuild(cfg, requests, PIN_PLAN_MAX_REQUESTS, &count, err,
                      sizeof(err))) {
        storeLastError(err);
        return false;
    }
    if (!pinPlanResolve(requests, count, &plan, err, sizeof(err))) {
        storeLastError(err);
        return false;
    }
    s_plan = plan;
    return true;
}

const pinPlan_t *pinPlanGet(void)
{
    return &s_plan;
}

int8_t pinPlanPwmSlotPin(uint8_t slot)
{
    if (!s_plan.valid || slot >= PIN_RESOURCE_MAX_OUTPUTS) {
        return -1;
    }
    return s_plan.pwmSlotPins[slot];
}

int8_t pinPlanAdcPin(uint8_t channel)
{
    if (!s_plan.valid || channel <= ADC_CHN_NONE ||
        channel >= ADC_CHN_COUNT) {
        return -1;
    }
    return s_plan.adcPins[channel];
}

#if defined(PIN_PLAN_TEST_HOOKS)
void pinPlanTestSetSlotPin(uint8_t slot, int8_t pin)
{
    if (slot < PIN_RESOURCE_MAX_OUTPUTS) {
        s_plan.pwmSlotPins[slot] = pin;
    }
}
#endif

const char *pinPlanLastError(void)
{
    return s_lastError;
}

const char *pinOwnerName(pinOwner_t owner)
{
    switch (owner) {
    case PIN_OWNER_NONE:
        return "NONE";
    case PIN_OWNER_SPI:
        return "SPI";
    case PIN_OWNER_I2C:
        return "I2C";
    case PIN_OWNER_UART_TX:
        return "UART_TX";
    case PIN_OWNER_UART_RX:
        return "UART_RX";
    case PIN_OWNER_ADC:
        return "ADC";
    case PIN_OWNER_MOTOR:
        return "MOTOR";
    case PIN_OWNER_SERVO:
        return "SERVO";
    case PIN_OWNER_STATUS_LED:
        return "STATUS_LED";
    case PIN_OWNER_LED_STRIP:
        return "LED_STRIP";
    case PIN_OWNER_BEEPER:
        return "BEEPER";
    case PIN_OWNER_BOOT:
        return "BOOT";
    case PIN_OWNER_USB:
        return "USB";
    default:
        return "UNKNOWN";
    }
}

const char *pinPriorityName(pinPriority_t priority)
{
    switch (priority) {
    case PIN_PRIORITY_SPI:
        return "SPI";
    case PIN_PRIORITY_I2C:
        return "I2C";
    case PIN_PRIORITY_UART:
        return "UART";
    case PIN_PRIORITY_ADC:
        return "ADC";
    case PIN_PRIORITY_MOTOR:
        return "MOTOR";
    case PIN_PRIORITY_SERVO:
        return "SERVO";
    case PIN_PRIORITY_STATUS_LED:
        return "STATUS_LED";
    case PIN_PRIORITY_LED_STRIP:
        return "LED_STRIP";
    default:
        return "UNKNOWN";
    }
}
