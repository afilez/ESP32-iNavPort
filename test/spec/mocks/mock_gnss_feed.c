#include "mock_gnss_feed.h"

#include <stddef.h>

static uint32_t s_nmeaCalls;
static uint32_t s_ubxCalls;
static uint32_t s_nmeaBytes;
static uint32_t s_ubxBytes;

void mockGnssFeedReset(void)
{
    s_nmeaCalls = 0U;
    s_ubxCalls = 0U;
    s_nmeaBytes = 0U;
    s_ubxBytes = 0U;
}

uint32_t mockGnssNmeaCalls(void)
{
    return s_nmeaCalls;
}

uint32_t mockGnssUbxCalls(void)
{
    return s_ubxCalls;
}

uint32_t mockGnssNmeaBytes(void)
{
    return s_nmeaBytes;
}

uint32_t mockGnssUbxBytes(void)
{
    return s_ubxBytes;
}

int gnssFeedBytes(const uint8_t *data, int len)
{
    if (data == NULL || len <= 0) {
        return 0;
    }
    s_nmeaCalls++;
    s_nmeaBytes += (uint32_t)len;
    return len;
}

int gnssUbxFeedBytes(const uint8_t *data, int len)
{
    if (data == NULL || len <= 0) {
        return 0;
    }
    s_ubxCalls++;
    s_ubxBytes += (uint32_t)len;
    return len;
}
