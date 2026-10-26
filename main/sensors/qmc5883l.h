#pragma once

#include <stdbool.h>
#include <stdint.h>

bool qmc5883lInit(void);
bool qmc5883lRead(int16_t *mx, int16_t *my, int16_t *mz);
