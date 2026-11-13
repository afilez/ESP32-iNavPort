/*
 * ESP32-C6 task seam.
 *
 * xTaskCreate creates an unpinned task (tskNO_AFFINITY); on the single HP core
 * this is equivalent to the only available affinity.
 */

#include "hal_task.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

bool halTaskStart(halTaskFn_t fn, const char *name, uint32_t stack,
                  uint8_t priority, void *arg)
{
    if (fn == NULL) {
        return false;
    }
    return xTaskCreate(fn, name, stack, arg, priority, NULL) == pdPASS;
}
