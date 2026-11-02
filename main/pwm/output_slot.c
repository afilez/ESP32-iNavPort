#include "pwm/output_slot.h"

#include "target_config.h"

/*
 * A non-zero per-slot frequency overrides the domain rate parameter; 0 means
 * "follow the domain rate parameter" (servo_pwm_rate / motor_pwm_rate, E5).
 * The table is not const only because OUTPUT_SLOT_TEST_HOOKS writes it in host
 * tests; production code never writes it after initialisation.
 */
#if defined(TARGET_OUTPUT_SLOT_COUNT)

static outputSlotConfig_t s_slots[] = TARGET_OUTPUT_SLOTS;

_Static_assert(sizeof(s_slots) / sizeof(s_slots[0]) == TARGET_OUTPUT_SLOT_COUNT,
               "slot count mismatch");

uint8_t outputSlotCount(void)
{
    return (uint8_t)(sizeof(s_slots) / sizeof(s_slots[0]));
}

int8_t outputSlotPin(uint8_t slot)
{
    return slot < outputSlotCount() ? s_slots[slot].pin : -1;
}

uint8_t outputSlotDomain(uint8_t slot)
{
    return slot < outputSlotCount() ? s_slots[slot].domain : OUTPUT_DOMAIN_SERVO;
}

uint8_t outputSlotProtocol(uint8_t slot)
{
    return slot < outputSlotCount() ? s_slots[slot].protocol : 0;
}

uint16_t outputSlotFrequencyHz(uint8_t slot)
{
    return slot < outputSlotCount() ? s_slots[slot].frequencyHz : 0;
}

#if defined(OUTPUT_SLOT_TEST_HOOKS)
void outputSlotTestSetDomain(uint8_t slot, uint8_t domain)
{
    if (slot < outputSlotCount()) {
        s_slots[slot].domain = domain;
    }
}
#endif

#else

uint8_t outputSlotCount(void) { return 0; }
int8_t outputSlotPin(uint8_t slot) { (void)slot; return -1; }
uint8_t outputSlotDomain(uint8_t slot)
{
    (void)slot;
    return OUTPUT_DOMAIN_SERVO;
}
uint8_t outputSlotProtocol(uint8_t slot) { (void)slot; return 0; }
uint16_t outputSlotFrequencyHz(uint8_t slot) { (void)slot; return 0; }

#if defined(OUTPUT_SLOT_TEST_HOOKS)
void outputSlotTestSetDomain(uint8_t slot, uint8_t domain)
{
    (void)slot;
    (void)domain;
}
#endif

#endif
