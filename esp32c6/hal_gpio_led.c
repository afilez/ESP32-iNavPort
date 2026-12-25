/*
 * ESP32-C6 plain GPIO LED backend.
 *
 * One push-pull output for a discrete single-colour status LED. Level only;
 * brightness is a boolean threshold at the driver layer.
 */

#include "hal_gpio_led.h"

#include "driver/gpio.h"

#define HAL_GPIO_LED_PIN_MAX 30

static int8_t s_pin = -1;
static bool s_ready;

bool halGpioLedInit(int8_t pin)
{
    gpio_config_t config = {0};

    if (pin < 0 || pin > HAL_GPIO_LED_PIN_MAX) {
        s_ready = false;
        s_pin = -1;
        return false;
    }

    config.pin_bit_mask = 1ULL << (uint8_t)pin;
    config.mode = GPIO_MODE_OUTPUT;
    config.pull_up_en = GPIO_PULLUP_DISABLE;
    config.pull_down_en = GPIO_PULLDOWN_DISABLE;
    config.intr_type = GPIO_INTR_DISABLE;

    if (gpio_config(&config) != ESP_OK) {
        s_ready = false;
        s_pin = -1;
        return false;
    }
    if (gpio_set_level((gpio_num_t)pin, 0) != ESP_OK) {
        s_ready = false;
        s_pin = -1;
        return false;
    }

    s_pin = pin;
    s_ready = true;
    return true;
}

void halGpioLedWrite(bool on)
{
    if (!s_ready || s_pin < 0) {
        return;
    }
    (void)gpio_set_level((gpio_num_t)s_pin, on ? 1 : 0);
}

void halGpioLedDeinit(void)
{
    if (s_pin >= 0) {
        (void)gpio_set_level((gpio_num_t)s_pin, 0);
        (void)gpio_reset_pin((gpio_num_t)s_pin);
    }
    s_pin = -1;
    s_ready = false;
}
