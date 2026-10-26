#pragma once

#include <stdbool.h>
#include <stdint.h>

bool hmc5883lInit(void);
bool hmc5883lRead(int16_t *mx, int16_t *my, int16_t *mz);
