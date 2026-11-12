#pragma once

#include <stdint.h>

/* Counting stubs for the real parsers, used by test_gnss_uart. */
void mockGnssFeedReset(void);
uint32_t mockGnssNmeaCalls(void);
uint32_t mockGnssUbxCalls(void);
uint32_t mockGnssNmeaBytes(void);
uint32_t mockGnssUbxBytes(void);

int gnssFeedBytes(const uint8_t *data, int len);
int gnssUbxFeedBytes(const uint8_t *data, int len);
