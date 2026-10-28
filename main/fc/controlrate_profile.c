/*
 * Live control-rate profile, following iNav 6.0 fc/controlrate_profile.c.
 *
 * iNav makes currentControlRateProfile point into controlRateProfiles[].  Here
 * the control law takes a private copy so a PG write is picked up only when
 * setControlRateProfile() runs; every writer (MSP 0x2008, MSP 204, the profile
 * switch in TODO 5) therefore has to call it after updating the array.
 */
#include "fc/controlrate_profile.h"

#include "config/pg.h"

static controlRateConfig_t s_activeRateProfile;
static bool s_activeRateProfileLoaded;

void setControlRateProfile(uint8_t index)
{
    if (index >= MAX_CONTROL_RATE_PROFILE_COUNT) {
        return;
    }
    s_activeRateProfile = controlRateProfiles[index];
    s_activeRateProfileLoaded = true;
}

const controlRateConfig_t *controlRateProfileActive(void)
{
    if (!s_activeRateProfileLoaded) {
        return &controlRateProfiles[0];
    }
    return &s_activeRateProfile;
}
