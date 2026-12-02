/*
 * Pure BLE connect-window state machine.
 *
 * Reference: docs/fc/ble-msp-transport-design.md §2.
 *
 * The BLE radio advertises for HAL_BLE_CONNECT_WINDOW_MS after boot.  Once a
 * peer connects the window stops applying and the connection never times out;
 * any disconnect re-arms a fresh window.  When an unconnected window expires
 * the radio stops advertising; a reboot or CLI `ble enable` can reopen it.
 *
 * This module has no platform dependencies so it is testable on the host.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    BLE_WINDOW_NONE = 0,
    BLE_WINDOW_START_ADV,
    BLE_WINDOW_STOP_ADV,
} bleWindowAction_t;

typedef struct {
    uint32_t deadlineMs;
    bool     connected;
    bool     advertising;
} bleWindow_t;

/* Boot: deadline = now + window, advertising, not connected. */
void bleWindowInit(bleWindow_t *w, uint32_t nowMs);

/* Connection accepted: stop advertising and leave the window inert. */
void bleWindowOnConnect(bleWindow_t *w, uint32_t nowMs);

/* Any disconnect: re-arm the window and request a fresh START_ADV. */
bleWindowAction_t bleWindowOnDisconnect(bleWindow_t *w, uint32_t nowMs);

/* Expire an idle advertising window; connected sessions never time out. */
bleWindowAction_t bleWindowPoll(bleWindow_t *w, uint32_t nowMs);

bool bleWindowConnected(const bleWindow_t *w);
bool bleWindowAdvertising(const bleWindow_t *w);
