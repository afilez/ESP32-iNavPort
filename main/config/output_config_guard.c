/*
 * Shared runtime write guard for output-mapping configuration.
 */
#include "config/output_config_guard.h"

#include <stddef.h>

extern bool rcOutputIsArmed(void) __attribute__((weak));

static bool s_bootFrozen;

bool outputConfigRuntimeAllowed(bool affectsMapping, bool armed,
                                const char **reason)
{
    if (reason != NULL) {
        *reason = NULL;
    }
    if (!affectsMapping) {
        return true;
    }
    if (!s_bootFrozen) {
        return true;
    }
    if (armed) {
        if (reason != NULL) {
            *reason = "Output mapping changes require disarmed configuration "
                      "and reboot";
        }
        return false;
    }
    return true;
}

bool outputConfigIsArmed(void)
{
    return rcOutputIsArmed != NULL && rcOutputIsArmed();
}

bool outputConfigIsBootFrozen(void)
{
    return s_bootFrozen;
}

void outputConfigMarkBootFrozen(void)
{
    s_bootFrozen = true;
}

#if defined(OUTPUT_MODEL_TEST_HOOKS)
void outputConfigTestSetBootFrozen(bool frozen)
{
    s_bootFrozen = frozen;
}
#endif
