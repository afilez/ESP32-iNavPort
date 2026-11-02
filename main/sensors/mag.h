#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    int16_t mx, my, mz;
    uint32_t timestampMs;
} magSample_t;

typedef enum {
    MAG_NONE = 0,
    MAG_QMC5883L,
    MAG_HMC5883L,
    MAG_AK8963,
    MAG_QMC5883P
} magType_t;

bool magInit(void);
magType_t magGetType(void);
bool magRead(magSample_t *out);
uint32_t magErrorCount(void);
