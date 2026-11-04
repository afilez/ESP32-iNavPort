/*
 * T3 - shared state between the harness, its fake platform and the host stubs.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "sil_input.h"

uint32_t silClockNowMs(void);
uint32_t silClockStartMs(void);
bool silClockShouldStop(void);

void silPlatformPrime(void);
void silPlatformArmStop(uint32_t durationMs);

const silImuRow_t *silCurrentImuRow(void);
const silRcRow_t *silCurrentRcRow(void);

void silPumpGnss(void);
void silPlantTick(uint32_t nowMs);
int silTakeGnss(uint8_t *buf, int maxLen);

/* Metrics collected by silHostTelemetry(). */
void silTelemetryRecordInvalidAttitude(void);
void silTelemetryRecordInvalidOutput(void);
