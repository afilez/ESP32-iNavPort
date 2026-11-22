#include "hal_console.h"

#include "driver/usb_serial_jtag.h"
#include "esp_err.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"

/* Holds a complete 424-byte HIL reply plus framing so the non-blocking write
 * can queue a frame in one atomic ring-buffer send. */
#define HAL_CONSOLE_TX_BUFFER_SIZE 1024u

/* The blocking console write queues in bounded chunks so a full TX ring only
 * delays the frame instead of truncating it.  Each chunk waits at most 20 ms
 * for ring space and the whole frame has a 100 ms budget. */
#define HAL_CONSOLE_WRITE_CHUNK         64u
#define HAL_CONSOLE_WRITE_CHUNK_WAIT_MS 20
#define HAL_CONSOLE_WRITE_TIMEOUT_US    100000

static bool s_ready;

bool halConsoleInit(void)
{
    usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();

    if (s_ready) {
        return true;
    }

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
    int64_t deadlineUs;

    if (buf == NULL || len <= 0 || !s_ready) {
        return 0;
    }
    /* usb_serial_jtag_write_bytes() may reject a chunk when the TX ring is
     * full and may accept only part of the requested length.  Queue the frame
     * in bounded chunks, retrying partial and zero results until everything is
     * in the ring or the total deadline expires.  A timeout returns the bytes
     * actually queued so the caller counts the drop; it is never reported as
     * a complete write. */
    deadlineUs = esp_timer_get_time() + HAL_CONSOLE_WRITE_TIMEOUT_US;
    while (written < len) {
        size_t chunk = (size_t)(len - written);
        int n;

        if (chunk > HAL_CONSOLE_WRITE_CHUNK) {
            chunk = HAL_CONSOLE_WRITE_CHUNK;
        }
        n = (int)usb_serial_jtag_write_bytes(
            buf + written, chunk,
            pdMS_TO_TICKS(HAL_CONSOLE_WRITE_CHUNK_WAIT_MS));
        if (n > 0) {
            written += n;
        }
        if (written >= len) {
            break;
        }
        if (esp_timer_get_time() >= deadlineUs) {
            break;
        }
    }
    return written;
}

int halConsoleTryWrite(const uint8_t *buf, int len)
{
    int n;

    if (buf == NULL || len <= 0 || !s_ready) {
        return 0;
    }
    /*
     * Single zero-timeout attempt.  Return the full length only when the
     * driver accepted the whole frame; a short or failed send reports 0 so the
     * caller counts and discards the frame instead of emitting a partial one.
     */
    n = (int)usb_serial_jtag_write_bytes(buf, (size_t)len, 0);
    if (n != len) {
        return 0;
    }
    return len;
}

uint32_t halConsoleResetReason(void)
{
    return (uint32_t)esp_reset_reason();
}
