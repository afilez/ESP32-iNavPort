/*
 * T3 - checked-in scenario table.
 */
#pragma once

#include <stddef.h>

#include "sil.h"

typedef struct {
    silScenario_t scenario;
    bool expectPass;
    silFailure_t expectedFailure;
} silScenarioEntry_t;

const silScenarioEntry_t *silScenarioTable(size_t *count);
const silScenarioEntry_t *silScenarioFind(const char *name);
