#include "pwm_output.h"

#include <stddef.h>

#include "config/pin_plan.h"
#include "hal_pwm.h"
#include "pwm/output_model.h"

extern const outputBootSnapshot_t *outputModelBootSnapshot(void)
    __attribute__((weak));
#include "pwm/output_slot.h"
#include "target_config.h"

#define PWM_OUTPUT_RANGE_MIN_US 500u
#define PWM_OUTPUT_RANGE_MAX_US 2500u
#define PWM_OUTPUT_FALLBACK_MIN_US 1000u
#define PWM_OUTPUT_FALLBACK_MAX_US 2000u
#define PWM_OUTPUT_SERVO_FALLBACK_HZ 50u
#define PWM_OUTPUT_MOTOR_FALLBACK_HZ 400u
/* iNav drivers/pwm_output.c:574-577: PWM_TYPE_STANDARD is fixed at 400 Hz. */
#define PWM_OUTPUT_MOTOR_STANDARD_HZ 400u

/*
 * C1 and the logger are optional link dependencies: the PWM unit test target
 * links this module without the parameter table.  Weak references keep that
 * link valid; production images provide both symbols.
 */
extern bool paramGet(const char *name, int32_t *out) __attribute__((weak));
extern void fcLogPrintf(const char *fmt, ...) __attribute__((weak));
/* Fixed-slot plan hooks are optional: fixtures without pin_plan.c fall back
 * to the build-time slot table. */
extern const pinPlan_t *pinPlanGet(void) __attribute__((weak));
extern int8_t pinPlanPwmSlotPin(uint8_t slot) __attribute__((weak));
/* HIL output suppression lives at the lowest shared write path so both the
 * servo (rc_output) and motor (fc_main) callers are covered.  Narrow host
 * fixtures link this module without hil.c, so the hook is weak. */
extern bool hilIsActive(void) __attribute__((weak));

#if defined(TARGET_PWM_MIN_US)
#define PWM_OUTPUT_DEFAULT_MIN_US TARGET_PWM_MIN_US
#else
#define PWM_OUTPUT_DEFAULT_MIN_US 1000u
#endif

#if defined(TARGET_PWM_MAX_US)
#define PWM_OUTPUT_DEFAULT_MAX_US TARGET_PWM_MAX_US
#else
#define PWM_OUTPUT_DEFAULT_MAX_US 2000u
#endif

static uint16_t s_rangeMinUs = PWM_OUTPUT_DEFAULT_MIN_US;
static uint16_t s_rangeMaxUs = PWM_OUTPUT_DEFAULT_MAX_US;

static bool rangeValid(uint16_t minUs, uint16_t maxUs)
{
    return minUs >= PWM_OUTPUT_RANGE_MIN_US &&
           maxUs <= PWM_OUTPUT_RANGE_MAX_US &&
           minUs < maxUs;
}

static uint16_t clampToRange(uint16_t pulseUs)
{
    if (pulseUs < s_rangeMinUs) {
        return s_rangeMinUs;
    }
    if (pulseUs > s_rangeMaxUs) {
        return s_rangeMaxUs;
    }
    return pulseUs;
}

void pwmOutputGetRange(uint16_t *minUs, uint16_t *maxUs)
{
    if (minUs != NULL) {
        *minUs = s_rangeMinUs;
    }
    if (maxUs != NULL) {
        *maxUs = s_rangeMaxUs;
    }
}

#if defined(TARGET_PWM_CHANNELS)
#if TARGET_OUTPUT_MODEL_CANDIDATE_S
#define PWM_OUTPUT_CAPACITY OUTPUT_CANDIDATE_MAX_ACTIVE
#else
#define PWM_OUTPUT_CAPACITY TARGET_PWM_CHANNELS
#endif

static uint16_t s_pulseUs[PWM_OUTPUT_CAPACITY];
static bool s_initialized;
static bool s_rangeFallbackLogged;
static bool s_protocolRefused[PWM_OUTPUT_CAPACITY];
static bool s_protocolLogged[PWM_OUTPUT_CAPACITY];

#if !TARGET_OUTPUT_MODEL_CANDIDATE_S
static uint16_t resolveDomainRate(const char *name, uint16_t fallbackHz)
{
    int32_t value = 0;

    if (paramGet == NULL || !paramGet(name, &value) ||
        value <= 0 || value > (int32_t)UINT16_MAX) {
        return fallbackHz;
    }
    return (uint16_t)value;
}
#endif

uint8_t pwmOutputResolveProtocol(uint8_t slot)
{
#if TARGET_OUTPUT_MODEL_CANDIDATE_S
    const outputCandidatePlan_t *plan = outputModelPlan();
    const outputBootSnapshot_t *snapshot =
        outputModelBootSnapshot != NULL ? outputModelBootSnapshot() : NULL;

    if (plan == NULL || slot >= plan->activeCount ||
        plan->outputs[slot].domain != OUTPUT_CANDIDATE_DOMAIN_MOTOR) {
        return 0;
    }
    if (snapshot == NULL) {
        return 0;
    }
    return snapshot->bootMotorPwmProtocol;
#else
    uint8_t protocol = outputSlotProtocol(slot);
    int32_t value = 0;

    if (protocol != 0) {
        return protocol;
    }
    if (outputSlotDomain(slot) != OUTPUT_DOMAIN_MOTOR) {
        return 0;
    }
    if (paramGet == NULL || !paramGet("motor_pwm_protocol", &value) ||
        value <= 0 || value > (int32_t)UINT8_MAX) {
        return 0;
    }
    return (uint8_t)value;
#endif
}

uint16_t pwmOutputResolveFrequency(uint8_t slot)
{
#if TARGET_OUTPUT_MODEL_CANDIDATE_S
    const outputCandidatePlan_t *plan = outputModelPlan();

    if (plan == NULL || slot >= plan->activeCount) {
        return 0;
    }
    return (uint16_t)plan->outputs[slot].frequencyHz;
#else
    uint16_t slotHz = outputSlotFrequencyHz(slot);

    if (slotHz != 0) {
        return slotHz;
    }
    if (outputSlotDomain(slot) == OUTPUT_DOMAIN_MOTOR) {
        /*
         * iNav drivers/pwm_output.c:574-577 fixes PWM_TYPE_STANDARD at 400 Hz;
         * motor_pwm_rate applies only to PWM_TYPE_BRUSHED, which this firmware
         * does not implement.  Using the parameter here would run a STANDARD
         * ESC at 16000 Hz.
         */
        return PWM_OUTPUT_MOTOR_STANDARD_HZ;
    }
    return resolveDomainRate("servo_pwm_rate", PWM_OUTPUT_SERVO_FALLBACK_HZ);
#endif
}

static uint8_t activePwmCount(void)
{
#if TARGET_OUTPUT_MODEL_CANDIDATE_S
    uint8_t count = outputModelActiveCount();

    return count > PWM_OUTPUT_CAPACITY ? PWM_OUTPUT_CAPACITY : count;
#else
    return outputSlotCount();
#endif
}

static bool readParamRange(uint16_t *minUs, uint16_t *maxUs)
{
    int32_t minValue = 0;
    int32_t maxValue = 0;

    if (!paramGet("pwm_min_us", &minValue) ||
        !paramGet("pwm_max_us", &maxValue)) {
        return false;
    }
    if (minValue < (int32_t)PWM_OUTPUT_RANGE_MIN_US ||
        minValue > (int32_t)PWM_OUTPUT_RANGE_MAX_US ||
        maxValue < (int32_t)PWM_OUTPUT_RANGE_MIN_US ||
        maxValue > (int32_t)PWM_OUTPUT_RANGE_MAX_US ||
        minValue >= maxValue) {
        return false;
    }
    *minUs = (uint16_t)minValue;
    *maxUs = (uint16_t)maxValue;
    return true;
}

static void applyParamRange(void)
{
    uint16_t minUs = 0;
    uint16_t maxUs = 0;

    if (paramGet == NULL) {
        return;
    }
    if (readParamRange(&minUs, &maxUs)) {
        (void)pwmOutputSetRange(minUs, maxUs);
        return;
    }

    (void)pwmOutputSetRange(PWM_OUTPUT_FALLBACK_MIN_US,
                            PWM_OUTPUT_FALLBACK_MAX_US);
    if (!s_rangeFallbackLogged && fcLogPrintf != NULL) {
        s_rangeFallbackLogged = true;
        fcLogPrintf("pwm: invalid pwm_min_us/pwm_max_us, using 1000..2000 us\n");
    }
}


#if !TARGET_OUTPUT_MODEL_CANDIDATE_S
static bool planSlotPinsAvailable(void)
{
    const pinPlan_t *plan;

    if (pinPlanGet == NULL || pinPlanPwmSlotPin == NULL) {
        return false;
    }
    plan = pinPlanGet();
    return plan != NULL && plan->valid;
}

static int8_t slotPin(uint8_t slot)
{
    if (planSlotPinsAvailable()) {
        return pinPlanPwmSlotPin(slot);
    }
    return outputSlotPin(slot);
}
#endif

static bool startHal(void)
{
#if TARGET_OUTPUT_MODEL_CANDIDATE_S
    const outputCandidatePlan_t *plan;
    hal_pwm_output_t outputs[PWM_OUTPUT_CAPACITY];
    hal_pwm_config_t config;
    uint8_t count;

    plan = outputModelPlan();
    if (plan == NULL || !plan->frequencyValid) {
        if (fcLogPrintf != NULL) {
            const char *reason = outputModelLastError();

            fcLogPrintf("pwm: candidate output invalid: %s\n",
                        reason != NULL && reason[0] != '\0' ? reason
                                                           : "invalid");
        }
        s_initialized = false;
        return false;
    }
    count = plan->activeCount;
    if (count > PWM_OUTPUT_CAPACITY) {
        if (fcLogPrintf != NULL) {
            fcLogPrintf("pwm: candidate active count %u exceeds %u\n",
                        (unsigned)count, (unsigned)PWM_OUTPUT_CAPACITY);
        }
        s_initialized = false;
        return false;
    }
    for (uint8_t i = 0; i < PWM_OUTPUT_CAPACITY; i++) {
        s_protocolRefused[i] = false;
    }
    if (count == 0u) {
        halPwmDeinit();
        s_initialized = true;
        return true;
    }
    for (uint8_t i = 0; i < count; i++) {
        uint8_t protocol = pwmOutputResolveProtocol(i);

        s_protocolRefused[i] = protocol != 0;
        outputs[i].frequencyHz = (uint16_t)plan->outputs[i].frequencyHz;
        if (s_protocolRefused[i]) {
            outputs[i].pin = -1;
            if (!s_protocolLogged[i] && fcLogPrintf != NULL) {
                s_protocolLogged[i] = true;
                fcLogPrintf("pwm: motor protocol %u unsupported on channel %u\n",
                            (unsigned)protocol, (unsigned)i);
            }
        } else {
            outputs[i].pin = plan->outputs[i].pin;
        }
    }

    config.channels = count;
    config.minPulseUs = s_rangeMinUs;
    config.maxPulseUs = s_rangeMaxUs;
    config.outputs = outputs;

    if (!halPwmInit(&config)) {
        s_initialized = false;
        return false;
    }
    s_initialized = true;
    return true;
#else
    hal_pwm_output_t outputs[PWM_OUTPUT_CAPACITY];
    hal_pwm_config_t config;
    uint8_t count = outputSlotCount();

    if (count > PWM_OUTPUT_CAPACITY) {
        count = PWM_OUTPUT_CAPACITY;
    }
    for (uint8_t i = 0; i < PWM_OUTPUT_CAPACITY; i++) {
        s_protocolRefused[i] = false;
    }
    for (uint8_t i = 0; i < count; i++) {
        uint8_t protocol = pwmOutputResolveProtocol(i);

        s_protocolRefused[i] = protocol != 0;
        outputs[i].frequencyHz = pwmOutputResolveFrequency(i);
        if (s_protocolRefused[i]) {
            outputs[i].pin = -1;
            if (!s_protocolLogged[i] && fcLogPrintf != NULL) {
                s_protocolLogged[i] = true;
                fcLogPrintf("pwm: motor protocol %u unsupported on slot %u\n",
                            (unsigned)protocol, (unsigned)i);
            }
        } else {
            outputs[i].pin = slotPin(i);
        }
    }

    config.channels = count;
    config.minPulseUs = s_rangeMinUs;
    config.maxPulseUs = s_rangeMaxUs;
    config.outputs = outputs;

    if (!halPwmInit(&config)) {
        s_initialized = false;
        return false;
    }
    s_initialized = true;
    return true;
#endif
}

bool pwmOutputSetRange(uint16_t minUs, uint16_t maxUs)
{
    uint16_t previousMinUs = s_rangeMinUs;
    uint16_t previousMaxUs = s_rangeMaxUs;

    if (!rangeValid(minUs, maxUs)) {
        return false;
    }

    s_rangeMinUs = minUs;
    s_rangeMaxUs = maxUs;

    (void)previousMinUs;
    (void)previousMaxUs;
    if (s_initialized) {
        uint8_t count = activePwmCount();

        for (uint8_t ch = 0; ch < count; ch++) {
            s_pulseUs[ch] = clampToRange(s_pulseUs[ch]);
        }
        if (hilIsActive != NULL && hilIsActive()) {
            return true;
        }
        for (uint8_t ch = 0; ch < count; ch++) {
            halPwmSetPulseUs(ch, s_pulseUs[ch]);
        }
    }

    return true;
}

bool pwmOutputInit(void)
{
    applyParamRange();
    if (!startHal()) {
        return false;
    }
    /*
     * iNav drivers/pwm_output.c does not preload a global safe pulse: the
     * output layer writes the real disarmed values (motor min_command, servo
     * servoParams[].middle) right after init. HAL timers stay stopped until
     * pwmOutputStart() so no pulse is emitted before that preload completes.
     */
    return true;
}

bool pwmOutputStart(void)
{
    if (!s_initialized) {
        return false;
    }
    if (activePwmCount() == 0u) {
        return true;
    }
    return halPwmStart();
}

void pwmOutputSetAllUs(uint16_t pulseUs)
{
    uint8_t count = activePwmCount();

    for (uint8_t ch = 0; ch < count; ch++) {
        pwmOutputSetChannelUs(ch, pulseUs);
    }
}

void pwmOutputSetChannelUs(uint8_t channel, uint16_t pulseUs)
{
    if (channel < PWM_OUTPUT_CAPACITY && s_protocolRefused[channel]) {
        return;
    }
    pulseUs = clampToRange(pulseUs);
    if (channel < PWM_OUTPUT_CAPACITY) {
        s_pulseUs[channel] = pulseUs;
    }
    if (hilIsActive != NULL && hilIsActive()) {
        return;
    }
    halPwmSetPulseUs(channel, pulseUs);
}

void pwmOutputSetSlotUs(uint8_t slot, uint16_t pulseUs)
{
    pwmOutputSetChannelUs(slot, pulseUs);
}

void pwmOutputDeinit(void)
{
    halPwmDeinit();
    s_initialized = false;
}

uint8_t pwmOutputGetPulses(uint16_t *out, uint8_t maxChannels)
{
    uint8_t total = activePwmCount();
    uint8_t count = 0;

    if (out == NULL) {
        return 0;
    }
    while (count < total && count < maxChannels) {
        out[count] = s_pulseUs[count];
        count++;
    }
    return count;
}

#else

bool pwmOutputSetRange(uint16_t minUs, uint16_t maxUs)
{
    if (!rangeValid(minUs, maxUs)) {
        return false;
    }
    s_rangeMinUs = minUs;
    s_rangeMaxUs = maxUs;
    return true;
}

bool pwmOutputInit(void) { return true; }
bool pwmOutputStart(void) { return true; }
void pwmOutputSetAllUs(uint16_t pulseUs) { (void)pulseUs; }
void pwmOutputSetChannelUs(uint8_t channel, uint16_t pulseUs)
{
    (void)channel;
    (void)pulseUs;
}
void pwmOutputSetSlotUs(uint8_t slot, uint16_t pulseUs)
{
    (void)slot;
    (void)pulseUs;
}
uint8_t pwmOutputResolveProtocol(uint8_t slot) { (void)slot; return 0; }
uint16_t pwmOutputResolveFrequency(uint8_t slot) { (void)slot; return 0; }
void pwmOutputDeinit(void) {}
uint8_t pwmOutputGetPulses(uint16_t *out, uint8_t maxChannels)
{
    (void)out;
    (void)maxChannels;
    return 0;
}

#endif
