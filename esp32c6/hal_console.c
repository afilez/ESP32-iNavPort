#include "hal_console.h"

#include "driver/usb_serial_jtag.h"
#include "esp_err.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"

static bool s_ready;

bool halConsoleInit(void)
{
    usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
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
    if (buf == NULL || len <= 0 || !s_ready) {
        return 0;
    }
    return (int)usb_serial_jtag_write_bytes(buf, (size_t)len, pdMS_TO_TICKS(5));
}

uint32_t halConsoleResetReason(void)
{
    return (uint32_t)esp_reset_reason();
}
