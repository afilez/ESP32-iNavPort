/*
 * ESP32-S3 WS2812 backend (RMT TX, raw symbols, 1..128 pixels).
 *
 * 800 kHz class WS2812 bit stream at 10 MHz RMT resolution (100 ns/tick):
 *   bit 0 -> T0H 300 ns, T0L 900 ns
 *   bit 1 -> T1H 900 ns, T1L 300 ns
 *   reset -> 300 us low
 * All pixels are encoded into one RMT frame: 24 symbols per pixel plus the
 * reset symbol. The symbol buffer is static so a full 128-pixel frame costs
 * no stack and no heap.
 *
 * GPIO48 drives the onboard WS2812 DIN net on the S3 SuperMini. The LED is one
 * pixel on that net; DOUT is not routed, which only prevents chaining.
 */

#include "hal_ws2812.h"

#include <stdio.h>

#include "driver/rmt_encoder.h"
#include "driver/rmt_tx.h"

#define WS2812_RESOLUTION_HZ 10000000u
#define WS2812_T0H_TICKS 3u
#define WS2812_T0L_TICKS 9u
#define WS2812_T1H_TICKS 9u
#define WS2812_T1L_TICKS 3u
#define WS2812_RESET_TICKS 3000u
#define WS2812_BITS_PER_BYTE 8u
#define WS2812_COLOUR_BYTES 3u
#define WS2812_SYMBOLS_PER_PIXEL \
    (WS2812_BITS_PER_BYTE * WS2812_COLOUR_BYTES)
#define WS2812_SYMBOL_COUNT \
    (HAL_WS2812_MAX_PIXELS * WS2812_SYMBOLS_PER_PIXEL + 1u)
#define WS2812_MEM_BLOCK_SYMBOLS 48u
#define WS2812_TX_TIMEOUT_BASE_MS 10u
#define WS2812_NOMINAL_US_PER_PIXEL 30u

static rmt_channel_handle_t s_txChannel = NULL;
static rmt_encoder_handle_t s_copyEncoder = NULL;
static uint8_t s_gpio = HAL_WS2812_GPIO_MAX;
static rmt_symbol_word_t s_symbols[WS2812_SYMBOL_COUNT];

static void encodeByte(uint8_t value, size_t *count)
{
    for (int bit = (int)WS2812_BITS_PER_BYTE - 1; bit >= 0; bit--) {
        bool one = ((value >> bit) & 1u) != 0u;
        rmt_symbol_word_t *symbol = &s_symbols[*count];

        symbol->level0 = 1;
        symbol->duration0 = one ? WS2812_T1H_TICKS : WS2812_T0H_TICKS;
        symbol->level1 = 0;
        symbol->duration1 = one ? WS2812_T1L_TICKS : WS2812_T0L_TICKS;
        (*count)++;
    }
}

static uint32_t txTimeoutMs(uint16_t count)
{
    uint32_t nominalUs = (uint32_t)count * WS2812_NOMINAL_US_PER_PIXEL;

    return WS2812_TX_TIMEOUT_BASE_MS + (nominalUs + 999u) / 1000u;
}

/*
 * The channel is bound to one GPIO for its lifetime, and this HAL has no
 * length parameter (frame length is per halWs2812WriteFrame() call), so a
 * second init is only idempotent for the same pin. A different pin is
 * rejected rather than silently ignored; the caller must deinit first.
 */
bool halWs2812Init(uint8_t gpio)
{
    if (s_txChannel != NULL) {
        return s_gpio == gpio;
    }
    if (gpio > HAL_WS2812_GPIO_MAX) {
        return false;
    }

    rmt_tx_channel_config_t channelConfig = {0};
    channelConfig.gpio_num = (gpio_num_t)gpio;
    channelConfig.clk_src = RMT_CLK_SRC_DEFAULT;
    channelConfig.resolution_hz = WS2812_RESOLUTION_HZ;
    channelConfig.mem_block_symbols = WS2812_MEM_BLOCK_SYMBOLS;
    channelConfig.trans_queue_depth = 1;

    {
        esp_err_t err = rmt_new_tx_channel(&channelConfig, &s_txChannel);

        if (err != ESP_OK) {
            s_txChannel = NULL;
            printf("ws2812: rmt_new_tx_channel(gpio %u) failed: %s\n",
                   (unsigned)gpio, esp_err_to_name(err));
            return false;
        }
    }

    static const rmt_copy_encoder_config_t encoderConfig;
    if (rmt_new_copy_encoder(&encoderConfig, &s_copyEncoder) != ESP_OK) {
        rmt_del_channel(s_txChannel);
        s_txChannel = NULL;
        return false;
    }

    {
        esp_err_t err = rmt_enable(s_txChannel);

        if (err != ESP_OK) {
            printf("ws2812: rmt_enable failed: %s\n", esp_err_to_name(err));
            rmt_del_encoder(s_copyEncoder);
            rmt_del_channel(s_txChannel);
            s_copyEncoder = NULL;
            s_txChannel = NULL;
            return false;
        }
    }

    s_gpio = gpio;
    return true;
}

bool halWs2812WriteFrame(const uint8_t *grb, uint16_t count)
{
    rmt_transmit_config_t transmitConfig = {0};
    size_t symbolCount = 0;

    if (s_txChannel == NULL || s_copyEncoder == NULL) {
        return false;
    }
    if (grb == NULL || count == 0u || count > HAL_WS2812_MAX_PIXELS) {
        return false;
    }

    for (uint32_t i = 0; i < (uint32_t)count * WS2812_COLOUR_BYTES; i++) {
        encodeByte(grb[i], &symbolCount);
    }

    s_symbols[symbolCount].level0 = 0;
    s_symbols[symbolCount].duration0 = WS2812_RESET_TICKS;
    s_symbols[symbolCount].level1 = 0;
    s_symbols[symbolCount].duration1 = 0;
    symbolCount++;

    transmitConfig.loop_count = 0;
    {
        static bool s_txErrorLogged;
        esp_err_t err = rmt_transmit(s_txChannel, s_copyEncoder, s_symbols,
                                     symbolCount * sizeof(rmt_symbol_word_t),
                                     &transmitConfig);

        if (err != ESP_OK) {
            if (!s_txErrorLogged) {
                s_txErrorLogged = true;
                printf("ws2812: rmt_transmit failed: %s\n", esp_err_to_name(err));
            }
            return false;
        }
        err = rmt_tx_wait_all_done(s_txChannel, txTimeoutMs(count));
        if (err != ESP_OK) {
            if (!s_txErrorLogged) {
                s_txErrorLogged = true;
                printf("ws2812: tx timeout: %s\n", esp_err_to_name(err));
            }
            return false;
        }
    }
    return true;
}

bool halWs2812WriteGrb(uint8_t r, uint8_t g, uint8_t b)
{
    const uint8_t pixel[3] = {g, r, b};

    return halWs2812WriteFrame(pixel, 1);
}

void halWs2812Deinit(void)
{
    if (s_txChannel != NULL) {
        rmt_disable(s_txChannel);
        if (s_copyEncoder != NULL) {
            rmt_del_encoder(s_copyEncoder);
        }
        rmt_del_channel(s_txChannel);
    }
    s_copyEncoder = NULL;
    s_txChannel = NULL;
}
