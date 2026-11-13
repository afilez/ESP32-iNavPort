/*
 * ESP32-S3 task seam.
 *
 * xTaskCreate creates an unpinned task (tskNO_AFFINITY); the passthrough task
 * may run on either core.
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
