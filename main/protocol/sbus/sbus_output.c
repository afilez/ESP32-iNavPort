/*
 * SBUS servo-output wire encoder and serial sender.
 *
 * Wire format follows iNav src/main/io/servo_sbus.c (sync 0x0F, 16 x 11-bit
 * channels LSB-first, flags, end 0x00) and the channel scaling in
 * src/main/rx/sbus_channels.c.  The packing is explicit byte arithmetic so it
 * does not depend on compiler bitfield layout.
 */
#include "sbus_output.h"

#include <stddef.h>
#include <string.h>

#include "config/port_config.h"
#include "sbus.h"
#include "uart/serial_port.h"

static bool s_active;
static uint8_t s_identifier = 0xFFu;
static uint16_t s_channelsUs[SBUS_OUTPUT_CHANNEL_COUNT];
static uint8_t s_flags;

/* The output layer owns PWM/SBUS readiness; host fixtures without it keep the
 * legacy standalone behavior. */
extern bool rcOutputOutputsReady(void) __attribute__((weak));

static bool sbusOutputsEnabled(void)
{
    return rcOutputOutputsReady == NULL || rcOutputOutputsReady();
}

uint16_t sbusOutputUsToRaw(uint16_t pulseUs)
{
    int32_t raw = (((int32_t)pulseUs - 880) * 8 + 4) / 5;

    if (raw < (int32_t)SBUS_RAW_MIN) {
        raw = SBUS_RAW_MIN;
    } else if (raw > (int32_t)SBUS_RAW_MAX) {
        raw = SBUS_RAW_MAX;
    }
    return (uint16_t)raw;
}

void sbusOutputEncodeFrame(
    const uint16_t channelsUs[SBUS_OUTPUT_CHANNEL_COUNT], uint8_t flags,
    uint8_t frame[SBUS_OUTPUT_FRAME_SIZE])
{
    if (frame == NULL) {
        return;
    }

    memset(frame, 0, SBUS_OUTPUT_FRAME_SIZE);
    frame[0] = SBUS_SYNC_BYTE;
    if (channelsUs != NULL) {
        for (uint8_t channel = 0; channel < SBUS_OUTPUT_CHANNEL_COUNT;
             ++channel) {
            uint16_t raw = sbusOutputUsToRaw(channelsUs[channel]);
            uint32_t bit = (uint32_t)channel * 11u;

            for (uint8_t i = 0; i < 11u; ++i) {
                if ((raw & (1u << i)) != 0u) {
                    uint32_t offset = bit + i;
                    frame[1u + (offset >> 3)] |= (uint8_t)(1u << (offset & 7u));
                }
            }
        }
    }
    frame[23] = flags;
    frame[24] = 0x00u;
}

static bool sbusFrameFormat(const uartFrameFormat_t *frame)
{
    return frame != NULL && frame->dataBits == HAL_UART_DATA_BITS_8 &&
           frame->parity == HAL_UART_PARITY_EVEN &&
           frame->stopBits == HAL_UART_STOP_BITS_2;
}

bool sbusOutputInit(void)
{
    s_active = false;
    s_identifier = 0xFFu;
    s_flags = 0u;
    for (uint8_t channel = 0; channel < SBUS_OUTPUT_CHANNEL_COUNT; ++channel) {
        s_channelsUs[channel] = 1500u;
    }

    for (uint8_t port = 0; port < PORT_CONFIG_PORT_COUNT; ++port) {
        serialPortUsage_t *usage = serialFindUsage(port);
        bool standalone;
        bool rxExtension;

        if (usage == NULL || usage->handle == SERIAL_PORT_NONE ||
            usage->function == PORT_FUNCTION_NONE) {
            continue;
        }
        standalone = usage->function == PORT_FUNCTION_SBUS_OUTPUT &&
                     usage->baud == SBUS_BAUDRATE &&
                     sbusFrameFormat(&usage->frame) && !usage->rxInvert &&
                     usage->txInvert &&
                     usage->commMode == SERIAL_COMM_SIMPLEX_TX;
        /*
         * Phase A marks RX_SERIAL|SERVO_SERIAL as FULL_DUPLEX with TX
         * inversion, while a plain SBUS receiver is SIMPLEX_RX without TX
         * inversion.  That derived record is the auxiliary output request,
         * but it is only operational when the live RX baud is SBUS 100000;
         * configuration acceptance alone must not activate the TX path.
         */
        rxExtension = usage->function == PORT_FUNCTION_SERIAL_RX &&
                      usage->commMode == SERIAL_COMM_FULL_DUPLEX &&
                      usage->txInvert && usage->baud == SBUS_BAUDRATE;
        if (standalone || rxExtension) {
            s_identifier = port;
            s_active = true;
            return true;
        }
    }
    return false;
}

void sbusOutputSetChannel(uint8_t channel, uint16_t pulseUs)
{
    if (!sbusOutputsEnabled()) {
        return;
    }
    if (channel < SBUS_OUTPUT_CHANNEL_COUNT) {
        s_channelsUs[channel] = pulseUs;
    } else if (channel == SBUS_OUTPUT_DG1_CHANNEL) {
        if (pulseUs > 1500u) {
            s_flags |= SBUS_FLAG_CHANNEL_17;
        } else {
            s_flags &= (uint8_t)~SBUS_FLAG_CHANNEL_17;
        }
    } else if (channel == SBUS_OUTPUT_DG2_CHANNEL) {
        if (pulseUs > 1500u) {
            s_flags |= SBUS_FLAG_CHANNEL_18;
        } else {
            s_flags &= (uint8_t)~SBUS_FLAG_CHANNEL_18;
        }
    }
}

void sbusOutputSetChannels(const uint16_t *channelsUs, uint8_t count)
{
    if (!sbusOutputsEnabled() || channelsUs == NULL) {
        return;
    }
    if (count > SBUS_OUTPUT_CHANNEL_COUNT) {
        count = SBUS_OUTPUT_CHANNEL_COUNT;
    }
    memcpy(s_channelsUs, channelsUs, (size_t)count * sizeof(s_channelsUs[0]));
}

void sbusOutputSetFlags(uint8_t flags)
{
    if (!sbusOutputsEnabled()) {
        return;
    }
    s_flags = flags;
}

void sbusOutputSetFailsafe(bool failsafe)
{
    if (!sbusOutputsEnabled()) {
        return;
    }
    if (failsafe) {
        s_flags |= SBUS_FLAG_FAILSAFE;
    } else {
        s_flags &= (uint8_t)~SBUS_FLAG_FAILSAFE;
    }
}

void sbusOutputProcess(void)
{
    uint8_t frame[SBUS_OUTPUT_FRAME_SIZE];

    if (!s_active || !sbusOutputsEnabled()) {
        return;
    }
    sbusOutputEncodeFrame(s_channelsUs, s_flags, frame);
    (void)serialTryWrite(s_identifier, frame, (int)sizeof(frame));
}

bool sbusOutputIsActive(void)
{
    return s_active;
}

uint8_t sbusOutputPort(void)
{
    return s_identifier;
}
