/*
 * Pure BLE connect-window state machine implementation.
 */
#include "ble_window.h"

#include <stddef.h>

#include "hal_ble.h"

void bleWindowInit(bleWindow_t *w, uint32_t nowMs)
{
    if (w == NULL) {
        return;
    }
    w->deadlineMs = nowMs + HAL_BLE_CONNECT_WINDOW_MS;
    w->connected = false;
    w->advertising = true;
}

void bleWindowOnConnect(bleWindow_t *w, uint32_t nowMs)
{
    (void)nowMs;

    if (w == NULL) {
        return;
    }
    w->connected = true;
    w->advertising = false;
}

bleWindowAction_t bleWindowOnDisconnect(bleWindow_t *w, uint32_t nowMs)
{
    if (w == NULL) {
        return BLE_WINDOW_NONE;
    }
    w->connected = false;
    w->deadlineMs = nowMs + HAL_BLE_CONNECT_WINDOW_MS;
    w->advertising = true;
    return BLE_WINDOW_START_ADV;
}

bleWindowAction_t bleWindowPoll(bleWindow_t *w, uint32_t nowMs)
{
    if (w == NULL) {
        return BLE_WINDOW_NONE;
    }
    /* Wrap-safe: the deadline may pass through UINT32_MAX. */
    if (!w->connected && w->advertising &&
        (int32_t)(nowMs - w->deadlineMs) >= 0) {
        w->advertising = false;
        return BLE_WINDOW_STOP_ADV;
    }
    return BLE_WINDOW_NONE;
}

bool bleWindowConnected(const bleWindow_t *w)
{
    return w != NULL && w->connected;
}

bool bleWindowAdvertising(const bleWindow_t *w)
{
    return w != NULL && w->advertising;
}
