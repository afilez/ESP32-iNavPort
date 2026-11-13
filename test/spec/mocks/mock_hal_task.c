/*
 * Host task seam: record the requested function instead of creating a thread.
 */

#include "hal_task.h"

#include <stddef.h>

static halTaskFn_t s_fn;
static void *s_arg;
static int s_calls;
static bool s_result = true;

bool halTaskStart(halTaskFn_t fn, const char *name, uint32_t stack,
                  uint8_t priority, void *arg)
{
    (void)name;
    (void)stack;
    (void)priority;
    s_fn = fn;
    s_arg = arg;
    ++s_calls;
    return s_result;
}

void mockHalTaskReset(void)
{
    s_fn = NULL;
    s_arg = NULL;
    s_calls = 0;
    s_result = true;
}

void mockHalTaskSetResult(bool result)
{
    s_result = result;
}

int mockHalTaskCallCount(void)
{
    return s_calls;
}

void *mockHalTaskArg(void)
{
    return s_arg;
}

void mockHalTaskRun(void)
{
    if (s_fn != NULL) {
        s_fn(s_arg);
    }
}

__attribute__((weak)) void platformDelayMs(uint32_t ms)
{
    (void)ms;
}
