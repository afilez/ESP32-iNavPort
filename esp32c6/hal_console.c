#include "hal_console.h"

#include "driver/usb_serial_jtag.h"
#include "esp_err.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"

/* Holds a complete 424-byte HIL reply plus framing so the non-blocking write
 * can queue a frame in one atomic ring-buffer send. */
#define HAL_CONSOLE_TX_BUFFER_SIZE 1024u

static bool s_ready;

bool halConsoleInit(void)
{
    usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();

    cfg.tx_buffer_size = HAL_CONSOLE_TX_BUFFER_SIZE;
    if (usb_serial_jtag_driver_install(&cfg) != ESP_OK) {
        return false;
    }
    s_ready = true;
    return true;
}

int halConsoleRead(uint8_t *buf, int maxLen)
{
    if (buf == NULL || maxLen <= 0 || !s_ready) {
        return -1;
    }
    return (int)usb_serial_jtag_read_bytes(buf, (uint32_t)maxLen, 0);
}

int halConsoleWrite(const uint8_t *buf, int len)
{
    int written = 0;

    if (buf == NULL || len <= 0 || !s_ready) {
        return 0;
    }
    /* iNav drivers/serial_uart.c:258 uartWrite only copies into the TX ring
     * buffer; it never waits for the wire.  The USB Serial/JTAG TX ring is
     * 1024 bytes, enough for the largest reply, so a zero timeout queues a
     * frame atomically and a full ring drops the remainder instead of blocking
     * the caller (the caller is the 100 Hz SERIAL task, never the PID path).
     */
    while (written < len) {
        size_t chunk = (size_t)(len - written);
        int n;

        if (chunk > 64u) {
            chunk = 64u;
        }
        n = (int)usb_serial_jtag_write_bytes(buf + written, chunk, 0);
        if (n <= 0) {
            break;
        }
        written += n;
    }
    return written;
}

int halConsoleTryWrite(const uint8_t *buf, int len)
{
    if (buf == NULL || len <= 0 || !s_ready) {
        return 0;
    }
    /*
     * The IDF ring-buffer send is all-or-nothing when ticks_to_wait is 0: it
     * either copies the whole frame or reports 0.  The TX buffer holds a full
     * HIL reply, so the simulator path never stores a half frame.
     */
    return (int)usb_serial_jtag_write_bytes(buf, (size_t)len, 0);
}

uint32_t halConsoleResetReason(void)
{
    return (uint32_t)esp_reset_reason();
}
