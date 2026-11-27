/*
 * T3 - fake platform clock and input injection.
 *
 * Time only moves when platformDelayMs() is called, so a scenario is a pure
 * function of its input logs and the fixed 1 ms tick. The periodic callback
 * registered by the real scheduler is dispatched from the same tick.
 */
#include "sil_internal.h"

#include <stddef.h>

#include "hal_i2c.h"
#include "mock_i2c.h"
#include "platform.h"
#include "sched/scheduler.h"

#define SIL_MPU_ADDR 0x68
#define SIL_BMP_ADDR 0x77
#define SIL_CYCLES_PER_US 160U
#define SIL_MPU_ACCEL_REG 0x3B
#define SIL_BMP_CTRL_REG 0xF4
#define SIL_BMP_DATA_REG 0xF6

static uint32_t s_nowUs;
static uint32_t s_startUs;
static bool s_started;

static platformPeriodicFn s_periodicFn;
static void *s_periodicArg;
static bool s_periodicRunning;
static uint32_t s_timerPeriodUs;
static uint32_t s_nextTimerUs;

static uint8_t s_bmpCtrl;
static bool s_bmpHaveCtrl;

static void write16(uint8_t addr, uint8_t reg, int16_t value)
{
    mockI2cSetRegister(addr, reg, (uint8_t)((uint16_t)value >> 8));
    mockI2cSetRegister(addr, (uint8_t)(reg + 1U),
                       (uint8_t)((uint16_t)value & 0xFFU));
}

static void write24(uint8_t addr, uint8_t reg, int32_t value)
{
    mockI2cSetRegister(addr, reg, (uint8_t)((value >> 16) & 0xFF));
    mockI2cSetRegister(addr, (uint8_t)(reg + 1U),
                       (uint8_t)((value >> 8) & 0xFF));
    mockI2cSetRegister(addr, (uint8_t)(reg + 2U),
                       (uint8_t)(value & 0xFF));
}

static void injectImu(const silImuRow_t *row)
{
    if (row == NULL) {
        return;
    }
    mockI2cSetDevice(SIL_MPU_ADDR, row->i2cPresent);
    if (!row->i2cPresent) {
        return;
    }
    write16(SIL_MPU_ADDR, SIL_MPU_ACCEL_REG, row->ax);
    write16(SIL_MPU_ADDR, (uint8_t)(SIL_MPU_ACCEL_REG + 2U), row->ay);
    write16(SIL_MPU_ADDR, (uint8_t)(SIL_MPU_ACCEL_REG + 4U), row->az);
    write16(SIL_MPU_ADDR, (uint8_t)(SIL_MPU_ACCEL_REG + 6U), 0);
    write16(SIL_MPU_ADDR, (uint8_t)(SIL_MPU_ACCEL_REG + 8U), row->gx);
    write16(SIL_MPU_ADDR, (uint8_t)(SIL_MPU_ACCEL_REG + 10U), row->gy);
    write16(SIL_MPU_ADDR, (uint8_t)(SIL_MPU_ACCEL_REG + 12U), row->gz);
}

static void injectBaro(uint32_t nowMs)
{
    const silImuRow_t *row = silCurrentImuRow();
    uint8_t ctrl;

    if (row == NULL || !row->hasBaro) {
        return;
    }
    if (!halI2cRead(SIL_BMP_ADDR, SIL_BMP_CTRL_REG, &ctrl, 1U)) {
        return;
    }
    (void)nowMs;
    if (!s_bmpHaveCtrl || ctrl != s_bmpCtrl) {
        s_bmpCtrl = ctrl;
        s_bmpHaveCtrl = true;
        if (ctrl == 0x2EU) {
            write16(SIL_BMP_ADDR, SIL_BMP_DATA_REG, (int16_t)row->baroUt);
        } else if ((ctrl & 0x3FU) == 0x34U) {
            write24(SIL_BMP_ADDR, SIL_BMP_DATA_REG, row->baroRaw24);
        }
    }
}

static void injectInputs(void)
{
    uint32_t nowMs = (s_nowUs - s_startUs) / 1000U;

    silPlantTick(nowMs);
    injectImu(silCurrentImuRow());
    injectBaro(nowMs);
    silPumpGnss();
}

void silPlatformPrime(void)
{
    if (s_started) {
        return;
    }
    s_nowUs = 1000000U;
    s_startUs = s_nowUs;
    s_started = true;
    injectImu(silCurrentImuRow());
    injectBaro(0U);
}

void silPlatformArmStop(uint32_t durationMs)
{
    (void)durationMs;
}

uint32_t platformMicros(void)
{
    return s_nowUs;
}

uint32_t platformMillis(void)
{
    return s_nowUs / 1000U;
}

/* SIL tasks advance wall time only through platformDelayMs(), so deriving
 * cycles from the same clock keeps CPU load equal to the previous wall-based
 * measurement while still linking the Phase 0 platform API. */
uint32_t platformCpuCycles(void)
{
    return s_nowUs * SIL_CYCLES_PER_US;
}

uint32_t platformCpuCyclesPerUs(void)
{
    return SIL_CYCLES_PER_US;
}

void platformInit(void)
{
}

void platformReboot(void)
{
    /* The SIL harness must not terminate the scenario; a reboot request ends
     * the simulated run at the next scheduler stop check. */
    schedulerStop();
}

void platformDelayMs(uint32_t ms)
{
    for (uint32_t i = 0U; i < ms; i++) {
        s_nowUs += 1000U;
        injectInputs();
        if (s_periodicRunning && s_periodicFn != NULL &&
            (int32_t)(s_nowUs - s_nextTimerUs) >= 0) {
            s_periodicFn(s_periodicArg);
            s_nextTimerUs += s_timerPeriodUs;
        }
        if (silClockShouldStop()) {
            schedulerStop();
            break;
        }
    }
}

bool platformPeriodicStart(uint32_t hz, platformPeriodicFn fn, void *arg)
{
    if (hz == 0U || hz > PLATFORM_PERIODIC_MAX_HZ || fn == NULL ||
        s_periodicRunning) {
        return false;
    }
    s_periodicFn = fn;
    s_periodicArg = arg;
    s_timerPeriodUs = 1000000U / hz;
    s_nextTimerUs = s_nowUs + s_timerPeriodUs;
    s_periodicRunning = true;
    return true;
}

bool platformPeriodicStop(void)
{
    s_periodicRunning = false;
    s_periodicFn = NULL;
    s_periodicArg = NULL;
    return true;
}
