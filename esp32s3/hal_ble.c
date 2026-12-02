/*
 * ESP32-S3 BLE transport.
 *
 * NimBLE, the FreeRTOS NPL port and the GATT API are identical on the C6 and
 * S3, so the implementation is shared verbatim instead of duplicated.  The
 * included file is fully guarded by CONFIG_BT_ENABLED, making this an empty
 * translation unit when Bluetooth is disabled.
 */
#include "../esp32c6/hal_ble.c"
