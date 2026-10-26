#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    int32_t pressurePa;
    int16_t temperatureCentiC;
    uint32_t timestampMs;
} baroSample_t;

bool bmp180Init(void);
bool bmp180StartConversion(void);
bool bmp180Poll(baroSample_t *out);
uint32_t bmp180ErrorCount(void);
