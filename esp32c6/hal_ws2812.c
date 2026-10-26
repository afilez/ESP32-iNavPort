/*
 * ESP32-C6 WS2812 backend (RMT TX, raw symbols, single LED).
 *
 * 800 kHz class WS2812 bit stream at 10 MHz RMT resolution (100 ns/tick):
 *   bit 0 -> T0H 300 ns, T0L 900 ns
 *   bit 1 -> T1H 900 ns, T1L 300 ns
 *   reset -> 300 us low
 * Three GRB bytes plus the reset symbol are copied straight out of RMT
 * memory by the copy encoder, so no LED-strip component is required.
 *
 * DOUT is not routed to a pad on this board; this backend is deliberately
 * limited to one LED and cannot feed a chain.
 */

#include "hal_ws2812.h"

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
#define WS2812_SYMBOL_COUNT \
    (WS2812_BITS_PER_BYTE * WS2812_COLOUR_BYTES + 1u)
#define WS2812_MEM_BLOCK_SYMBOLS 48u
#define WS2812_TX_TIMEOUT_MS 10

static rmt_channel_handle_t s_txChannel = NULL;
static rmt_encoder_handle_t s_copyEncoder = NULL;

static void encodeByte(uint8_t value, rmt_symbol_word_t *symbols, size_t *count)
{
    for (int bit = (int)WS2812_BITS_PER_BYTE - 1; bit >= 0; bit--) {
        bool one = ((value >> bit) & 1u) != 0u;
        rmt_symbol_word_t *symbol = &symbols[*count];

        symbol->level0 = 1;
        symbol->duration0 = one ? WS2812_T1H_TICKS : WS2812_T0H_TICKS;
        symbol->level1 = 0;
        symbol->duration1 = one ? WS2812_T1L_TICKS : WS2812_T0L_TICKS;
        (*count)++;
    }
}

bool halWs2812Init(uint8_t gpio)
{
    if (s_txChannel != NULL) {
        return true;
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

    if (rmt_new_tx_channel(&channelConfig, &s_txChannel) != ESP_OK) {
        s_txChannel = NULL;
        return false;
    }

    static const rmt_copy_encoder_config_t encoderConfig;
    if (rmt_new_copy_encoder(&encoderConfig, &s_copyEncoder) != ESP_OK) {
        rmt_del_channel(s_txChannel);
        s_txChannel = NULL;
        return false;
    }

    if (rmt_enable(s_txChannel) != ESP_OK) {
        rmt_del_encoder(s_copyEncoder);
        rmt_del_channel(s_txChannel);
        s_copyEncoder = NULL;
        s_txChannel = NULL;
        return false;
    }

    return true;
}

bool halWs2812WriteGrb(uint8_t r, uint8_t g, uint8_t b)
{
    rmt_symbol_word_t symbols[WS2812_SYMBOL_COUNT];
    rmt_transmit_config_t transmitConfig = {0};
    size_t count = 0;

    if (s_txChannel == NULL || s_copyEncoder == NULL) {
        return false;
    }

    encodeByte(g, symbols, &count);
    encodeByte(r, symbols, &count);
    encodeByte(b, symbols, &count);

    symbols[count].level0 = 0;
    symbols[count].duration0 = WS2812_RESET_TICKS;
    symbols[count].level1 = 0;
    symbols[count].duration1 = 0;
    count++;

    transmitConfig.loop_count = 0;
    if (rmt_transmit(s_txChannel, s_copyEncoder, symbols,
                     count * sizeof(rmt_symbol_word_t),
                     &transmitConfig) != ESP_OK) {
        return false;
    }

    return rmt_tx_wait_all_done(s_txChannel, WS2812_TX_TIMEOUT_MS) == ESP_OK;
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
