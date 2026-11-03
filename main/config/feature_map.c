#include "config/feature_map.h"

#include <stddef.h>

#include "config/param.h"

#define FEATURE_MASK_PARAM "feature_mask"
#define FEATURE_LED_PARAM  "feature_led_strip"

static bool readMask(uint32_t *out)
{
    int32_t value = 0;

    if (!paramGet(FEATURE_MASK_PARAM, &value)) {
        return false;
    }
    *out = (uint32_t)value;
    return true;
}

static bool writeMask(uint32_t mask)
{
    return paramSet(FEATURE_MASK_PARAM, (int32_t)mask, NULL);
}

bool featureInit(void)
{
    uint32_t mask;
    int32_t led = 0;

    if (readMask(&mask)) {
        return true;
    }
    /* A blob written before the mask existed keeps only the LED flag. */
    if (paramGet(FEATURE_LED_PARAM, &led) && led != 0) {
        return writeMask(FEATURE_LOCAL_DEFAULT);
    }
    return writeMask(FEATURE_LOCAL_DEFAULT);
}

bool feature(uint32_t mask)
{
    uint32_t current = 0;

    if (!readMask(&current)) {
        return false;
    }
    return (current & mask) != 0;
}

void featureSet(uint32_t mask)
{
    uint32_t current = 0;

    if (readMask(&current)) {
        (void)writeMask(current | mask);
    }
}

void featureClear(uint32_t mask)
{
    uint32_t current = 0;

    if (readMask(&current)) {
        (void)writeMask(current & ~mask);
    }
}

void featureClearAll(void)
{
    (void)writeMask(0);
}

uint32_t featureMask(void)
{
    uint32_t mask = 0;

    (void)readMask(&mask);
    return mask;
}

bool featureApplyMask(uint32_t mask)
{
    bool ok = writeMask(mask);
    int32_t led = 0;

    if (paramGet(FEATURE_LED_PARAM, &led)) {
        ok = paramSet(FEATURE_LED_PARAM, (mask & FEATURE_LED_STRIP) ? 1 : 0,
                      NULL) && ok;
    }
    return ok;
}
