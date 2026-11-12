/*
 * ESP32-S3 persistent boot record.
 *
 * The record lives in its own NVS namespace/key.  It never opens, erases or
 * rewrites the "fc"/"params" parameter blob, so a boot-record failure cannot
 * damage the persisted configuration.
 */

#include "hal_boot_record.h"

#include "hal_storage.h"

#include "esp_err.h"
#include "nvs.h"

#include <string.h>

#define BOOT_RECORD_NAMESPACE "fc_boot"
#define BOOT_RECORD_KEY       "record"

_Static_assert(sizeof(hal_boot_record_t) == 32U,
               "boot record must stay a 32-byte NVS blob");

static hal_boot_record_t s_record;
static bool s_ready;

static bool bootRecordRead(hal_boot_record_t *out)
{
    nvs_handle_t handle;
    hal_boot_record_t stored;
    size_t len = sizeof(stored);
    esp_err_t err;

    if (out == NULL) {
        return false;
    }

    err = nvs_open(BOOT_RECORD_NAMESPACE, NVS_READONLY, &handle);
    if (err != ESP_OK) {
        return false;
    }

    err = nvs_get_blob(handle, BOOT_RECORD_KEY, &stored, &len);
    nvs_close(handle);
    if (err != ESP_OK || len != sizeof(stored)) {
        return false;
    }
    if (stored.magic != HAL_BOOT_RECORD_MAGIC ||
        stored.version != HAL_BOOT_RECORD_VERSION) {
        return false;
    }

    *out = stored;
    return true;
}

static bool bootRecordWrite(const hal_boot_record_t *record)
{
    nvs_handle_t handle;
    esp_err_t err;

    err = nvs_open(BOOT_RECORD_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return false;
    }

    err = nvs_set_blob(handle, BOOT_RECORD_KEY, record, sizeof(*record));
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);

    return err == ESP_OK;
}

bool halBootRecordInit(uint32_t resetReason)
{
    hal_boot_record_t previous;

    memset(&s_record, 0, sizeof(s_record));
    s_record.magic = HAL_BOOT_RECORD_MAGIC;
    s_record.version = HAL_BOOT_RECORD_VERSION;
    s_record.resetReason = resetReason;
    s_record.bootCount = 1U;
    s_ready = false;

    if (!halStorageInit()) {
        return false;
    }

    if (bootRecordRead(&previous)) {
        s_record.bootCount = previous.bootCount + 1U;
        s_record.lastOnTimeS = previous.lastOnTimeS;
        s_record.minStackFree = previous.minStackFree;
        s_record.hilTimeoutCount = previous.hilTimeoutCount;
        s_record.mspDropCount = previous.mspDropCount;
    }

    /* Keep the in-RAM record available even if the NVS write fails; the
     * previous blob is left untouched and is not erased here. */
    s_ready = true;
    return bootRecordWrite(&s_record);
}

bool halBootRecordGet(hal_boot_record_t *out)
{
    if (out == NULL || !s_ready ||
        s_record.magic != HAL_BOOT_RECORD_MAGIC ||
        s_record.version != HAL_BOOT_RECORD_VERSION) {
        return false;
    }

    *out = s_record;
    return true;
}

bool halBootRecordUpdate(uint32_t onTimeS, uint32_t minStackFree)
{
    if (!s_ready) {
        return false;
    }

    s_record.lastOnTimeS = onTimeS;
    s_record.minStackFree = minStackFree;
    return bootRecordWrite(&s_record);
}

void halBootRecordSetHilCounters(uint32_t hilTimeoutCount,
                                 uint32_t mspDropCount)
{
    if (!s_ready) {
        return;
    }

    s_record.hilTimeoutCount = hilTimeoutCount;
    s_record.mspDropCount = mspDropCount;
}
