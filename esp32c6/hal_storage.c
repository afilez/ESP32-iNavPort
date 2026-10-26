/*
 * ESP32-C6 persistent storage HAL: a single NVS blob.
 *
 * Namespace and key are build-time constants; the blob layout is owned by
 * main/config/storage.c and is opaque here.
 */

#include "hal_storage.h"

#include "esp_err.h"
#include "nvs.h"
#include "nvs_flash.h"

#define STORAGE_NVS_NAMESPACE "fc"
#define STORAGE_NVS_KEY       "params"

bool halStorageInit(void)
{
    esp_err_t err = nvs_flash_init();

    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        if (nvs_flash_erase() != ESP_OK) {
            return false;
        }
        err = nvs_flash_init();
    }

    return err == ESP_OK;
}

int halStorageRead(uint8_t *buf, size_t bufSize, size_t *outLen)
{
    nvs_handle_t handle;
    size_t len = 0;
    esp_err_t err;

    if (buf == NULL || outLen == NULL) {
        return -1;
    }

    err = nvs_open(STORAGE_NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return 0;
    }
    if (err != ESP_OK) {
        return -1;
    }

    err = nvs_get_blob(handle, STORAGE_NVS_KEY, NULL, &len);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        nvs_close(handle);
        return 0;
    }
    if (err != ESP_OK) {
        nvs_close(handle);
        return -1;
    }
    if (len > bufSize) {
        nvs_close(handle);
        return -1;
    }

    err = nvs_get_blob(handle, STORAGE_NVS_KEY, buf, &len);
    nvs_close(handle);
    if (err != ESP_OK) {
        return -1;
    }

    *outLen = len;
    return (int)len;
}

bool halStorageWrite(const uint8_t *buf, size_t len)
{
    nvs_handle_t handle;
    esp_err_t err;

    if (buf == NULL || len == 0) {
        return false;
    }

    err = nvs_open(STORAGE_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return false;
    }

    err = nvs_set_blob(handle, STORAGE_NVS_KEY, buf, len);
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);

    return err == ESP_OK;
}

bool halStorageErase(void)
{
    nvs_handle_t handle;
    esp_err_t err;

    err = nvs_open(STORAGE_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return true;
    }
    if (err != ESP_OK) {
        return false;
    }

    err = nvs_erase_key(handle, STORAGE_NVS_KEY);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        err = ESP_OK;
    }
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);

    return err == ESP_OK;
}
