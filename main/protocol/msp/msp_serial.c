/*
 * MSP serial service implementation.
 */

#include "msp_serial.h"

#include "msp_fc.h"
#include "msp_sensor.h"
#include "uart/serial_port.h"

#include <string.h>

mspPort_t mspPorts[MAX_MSP_PORT_COUNT];

static bool mspPortHasUart(const mspPort_t *port)
{
    return port->allocated && port->transport == MSP_TRANSPORT_UART &&
           port->identifier >= 0;
}

static mspPort_t *freePortSlot(void)
{
    for (uint8_t i = 0; i < MAX_MSP_PORT_COUNT; i++) {
        if (mspPorts[i].transport == MSP_TRANSPORT_NONE) {
            return &mspPorts[i];
        }
    }
    return NULL;
}

void mspSerialInit(void)
{
    for (uint8_t i = 0; i < MAX_MSP_PORT_COUNT; i++) {
        mspPortInit(&mspPorts[i], MSP_PORT_IDENTIFIER_NONE,
                    MSP_TRANSPORT_NONE, NULL);
    }
    mspSerialAllocatePorts();
}

void mspSerialAllocatePorts(void)
{
    serialPortUsage_t *usage;

    for (uint8_t i = 0; i < MAX_MSP_PORT_COUNT; i++) {
        if (mspPorts[i].transport == MSP_TRANSPORT_UART) {
            mspPortInit(&mspPorts[i], MSP_PORT_IDENTIFIER_NONE,
                        MSP_TRANSPORT_NONE, NULL);
        }
    }

    usage = serialFindFirstByFunction(PORT_FUNCTION_MSP);
    while (usage != NULL) {
        serialPortUsage_t *live = NULL;

        if (usage->handle != SERIAL_PORT_NONE &&
            serialOpen(usage->identifier, PORT_FUNCTION_MSP, usage->baud,
                       usage->frame, usage->rxInvert, usage->txInvert,
                       usage->commMode, &live) &&
            live != NULL) {
            mspPort_t *slot = freePortSlot();

            if (slot == NULL) {
                break;
            }
            mspPortInit(slot, (int)live->identifier, MSP_TRANSPORT_UART, NULL);
        }
        usage = serialFindNextByFunction(PORT_FUNCTION_MSP, usage->identifier);
    }
}

uint8_t mspSerialPortCount(void)
{
    uint8_t count = 0;

    for (uint8_t i = 0; i < MAX_MSP_PORT_COUNT; i++) {
        if (mspPortHasUart(&mspPorts[i])) {
            count++;
        }
    }
    return count;
}

static int mspPortWrite(mspPort_t *port, const uint8_t *buf, int len)
{
    if (port->write != NULL) {
        return port->write(buf, len);
    }
    if (port->identifier < 0) {
        return 0;
    }
    return serialWrite((uint8_t)port->identifier, buf, len);
}

/*
 * HIL replies carry a 424-byte payload and must not stall the control slot, so
 * a transport that provides tryWrite uses it for MSP_SIMULATOR only.  Every
 * other command keeps the existing blocking transport semantics.
 */
static void mspPortWriteFrame(mspPort_t *port, const uint8_t *buf, int len)
{
    if (len <= 0) {
        return;
    }
    if (port->packet.cmd == MSP_FC_SIMULATOR && port->tryWrite != NULL) {
        (void)port->tryWrite(buf, len);
        return;
    }
    (void)mspPortWrite(port, buf, len);
}

void mspSerialProcessCommand(mspPort_t *port)
{
    uint8_t reply[MSP_PORT_OUTBUF_SIZE];
    uint8_t frame[MSP_PORT_OUTBUF_SIZE + MSP_HEADER_V2_SIZE + 3];
    int replyLen = 0;

    if (port == NULL) {
        return;
    }

    if (MSP2_IS_SENSOR_MSG(port->packet.cmd)) {
        (void)mspSensorProcessPacket(&port->packet);
        port->c_state = MSP_STATE_IDLE;
        return;
    }

    if (!mspFcHandle(&port->packet, reply, (int)sizeof(reply), &replyLen)) {
        int errLen = mspEncodeErrorPacket(port->packet.cmd,
                                          port->packet.version, frame,
                                          (int)sizeof(frame));
        if (errLen > 0) {
            mspPortWriteFrame(port, frame, errLen);
        }
        port->c_state = MSP_STATE_IDLE;
        return;
    }

    if (port->packet.version == 2 || replyLen > 255) {
        mspPacket_t out;

        memset(&out, 0, sizeof(out));
        out.cmd = port->packet.cmd;
        out.dataSize = (uint16_t)replyLen;
        memcpy(out.payload, reply, (size_t)replyLen);
        int n = mspEncodePacket(&out, frame, (int)sizeof(frame));
        if (n > 0) {
            mspPortWriteFrame(port, frame, n);
        }
    } else {
        int n = mspEncodePacketV1(port->packet.cmd, reply, replyLen, frame,
                                  (int)sizeof(frame));
        if (n > 0) {
            mspPortWriteFrame(port, frame, n);
        }
    }

    port->c_state = MSP_STATE_IDLE;
}

void mspSerialProcessOnePort(mspPort_t *port)
{
    uint8_t byte;

    if (!mspPortHasUart(port)) {
        return;
    }

    while (serialRead((uint8_t)port->identifier, &byte, 1, 0) == 1) {
        mspPortProcessByte(port, byte);
        if (port->c_state == MSP_STATE_COMMAND_RECEIVED) {
            mspSerialProcessCommand(port);
            break;
        }
    }
}

void mspSerialProcess(void)
{
    for (uint8_t i = 0; i < MAX_MSP_PORT_COUNT; i++) {
        if (mspPortHasUart(&mspPorts[i])) {
            mspSerialProcessOnePort(&mspPorts[i]);
        }
    }
}
