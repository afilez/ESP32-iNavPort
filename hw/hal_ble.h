/*
 * Platform-agnostic BLE serial transport interface.
 *
 * BLE behaves like a VCP-type serial port: a bidirectional byte stream that
 * the serial usage table and serialPlatform* dispatch reach through the same
 * read/write/tryWrite/waitTxDone contract as UART/USB.  This header exposes
 * only that contract; the NimBLE/GATT implementation lives in the platform
 * layer (Workstream C) and is not referenced by main/ or hw/.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Connectable window after boot, and after every disconnect.  Not configurable
 * and not persisted: see docs/fc/ble-msp-transport-design.md §2. */
#define HAL_BLE_CONNECT_WINDOW_MS 180000u

/* advertising is the window's intent; adv_active is the controller state. */
typedef struct {
    bool ready;
    bool connected;
    bool advertising;
    bool adv_active;
    uint32_t generation;
    uint32_t window_deadline_ms;
    uint32_t tx_drop_bytes;
    uint32_t rx_drop_bytes;
} hal_ble_status_t;

/* Copy the current runtime state; false when the BLE stack is unavailable. */
bool halBleGetStatus(hal_ble_status_t *out);

/* Re-arm or close the connect window without rebooting. */
bool halBleSetAdvertising(bool enable);

/*
 * Start the BLE stack and advertising with advertisingName (never NULL).
 * Returns false when the radio cannot be brought up; the caller keeps running
 * and the port stays closed.
 */
bool halBleInit(const char *advertisingName);

/* Advance the connect-window state machine and drive connect/disconnect
 * actions.  Call from the 10 Hz housekeeping slot with platformMillis(). */
void halBlePoll(uint32_t nowMs);

bool halBleIsReady(void);
bool halBleIsConnected(void);
bool halBleIsAdvertising(void);

/* Non-blocking when timeoutMs is 0, matching the serial poll path. */
int halBleRead(uint8_t *buf, int maxLen, int timeoutMs);

/* Enqueue a whole frame; returns the number of bytes accepted. */
int halBleWrite(const uint8_t *data, int len);

/* All-or-nothing non-blocking variant used for HIL replies. */
int halBleTryWrite(const uint8_t *data, int len);

/* Wait until the previously enqueued TX bytes left the stack. */
bool halBleWaitTxDone(uint32_t timeoutMs);

/*
 * Monotonic link generation: incremented on every GAP connect and disconnect.
 * An MSP parser bound to the BLE slot resets when this value changes, so a
 * partial frame from a previous connection can never be completed by bytes
 * from a new one.  Returns 0 when the radio was never brought up.
 */
uint32_t halBleConnectionGeneration(void);
