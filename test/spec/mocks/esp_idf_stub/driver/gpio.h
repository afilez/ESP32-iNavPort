/* Host stub for the ESP-IDF GPIO driver. */
#pragma once

#include "esp_err.h"

typedef int gpio_num_t;

esp_err_t gpio_reset_pin(gpio_num_t pin);
