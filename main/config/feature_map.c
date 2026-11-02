#include "config/feature_map.h"

#include <stddef.h>

#include "config/param.h"

extern void fcLogPrintf(const char *fmt, ...) __attribute__((weak));

static bool setFlag(const char *name, bool enabled)
{
    return paramSet(name, enabled ? 1 : 0, NULL);
}

static bool readFlag(const char *name)
{
    int32_t value = 0;

    return paramGet(name, &value) && value != 0;
}

uint32_t featureCurrentMask(void)
{
    uint32_t mask = 0;

    if (readFlag("feature_led_strip")) {
        mask |= FEATURE_LED_STRIP;
    }
    return mask;
}

bool featureApplyMask(uint32_t mask)
{
    uint32_t unknown = mask & ~(uint32_t)FEATURE_LED_STRIP;
    bool ok = true;

    /* Only mask-representable parameters are owned by the mask; the CLI-only
     * project extensions have no iNav bit and must survive the round-trip. */
    ok = setFlag("feature_led_strip", (mask & FEATURE_LED_STRIP) != 0) && ok;

    if (unknown != 0 && fcLogPrintf != NULL) {
        fcLogPrintf("feature: ignoring unknown mask bits 0x%08lx\n",
                    (unsigned long)unknown);
    }
    return ok;
}
