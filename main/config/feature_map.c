#include "config/feature_map.h"

#include <stddef.h>

#include "config/param.h"
#include "target_config.h"

#ifndef TARGET_FEATURE_MASK_DEFAULT
#define TARGET_FEATURE_MASK_DEFAULT FEATURE_LOCAL_DEFAULT
#endif

#define FEATURE_MASK_PARAM "feature_mask"
#define FEATURE_LED_PARAM  "feature_led_strip"

#if TARGET_OUTPUT_MODEL_CANDIDATE_S
extern bool ledConfigSetFeatureEnabled(bool enabled) __attribute__((weak));
#endif

static uint32_t s_featureMask;
static bool s_featureBound;
static uint32_t s_featureGeneration;

static void bindMask(void)
{
    uint32_t generation = paramTableGeneration();

    if (s_featureBound && generation == s_featureGeneration) {
        return;
    }
    s_featureGeneration = generation;
    s_featureBound = paramBind(FEATURE_MASK_PARAM, &s_featureMask);
}

static bool readMask(uint32_t *out)
{
    bindMask();
    if (!s_featureBound) {
        return false;
    }
    *out = s_featureMask;
    return true;
}

static bool writeMask(uint32_t mask)
{
    bindMask();
    if (!s_featureBound) {
        return false;
    }
    return paramSetU32Bits(FEATURE_MASK_PARAM, mask);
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
        return writeMask(TARGET_FEATURE_MASK_DEFAULT);
    }
    return writeMask(TARGET_FEATURE_MASK_DEFAULT);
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
#if TARGET_OUTPUT_MODEL_CANDIDATE_S
    int32_t led = 0;
    bool haveLed = paramGet(FEATURE_LED_PARAM, &led);
    bool desired = (mask & FEATURE_LED_STRIP) != 0;
    bool current = led != 0;

    if (haveLed && desired != current) {
        bool ok = ledConfigSetFeatureEnabled != NULL
                      ? ledConfigSetFeatureEnabled(desired)
                      : paramSet(FEATURE_LED_PARAM, desired ? 1 : 0, NULL);

        if (!ok) {
            return false;
        }
    }
    if (!writeMask(mask)) {
        if (haveLed && desired != current) {
            bool ok = ledConfigSetFeatureEnabled != NULL
                          ? ledConfigSetFeatureEnabled(current)
                          : paramSet(FEATURE_LED_PARAM, current ? 1 : 0, NULL);

            (void)ok;
        }
        return false;
    }
    return true;
#else
    bool ok = writeMask(mask);
    int32_t led = 0;

    if (paramGet(FEATURE_LED_PARAM, &led)) {
        ok = paramSet(FEATURE_LED_PARAM, (mask & FEATURE_LED_STRIP) ? 1 : 0,
                      NULL) && ok;
    }
    return ok;
#endif
}
