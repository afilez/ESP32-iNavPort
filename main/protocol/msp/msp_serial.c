/*
 * MSP serial service implementation.
 */

#include "msp_serial.h"

#include "msp_fc.h"
#include "msp_sensor.h"
#include "platform.h"
#include "uart/serial_port.h"

#include <string.h>

#ifdef CONFIG_BT_ENABLED
#include "hal_ble.h"
#endif

/*
 * Host MSP-serial targets do not link the console router.  The firmware and
 * the console target provide the strong symbols; when they are absent a '#'
 * is simply not evaluated as non-MSP data.
 */
extern bool consoleEnterUart(int identifier) __attribute__((weak));
extern bool consoleIsActive(void) __attribute__((weak));
extern void consoleAbortCli(void) __attribute__((weak));
extern bool rcOutputIsArmed(void) __attribute__((weak));

#define MSP_CLI_ENTRY_QUIET_MS 100U

mspPort_t mspPorts[MAX_MSP_PORT_COUNT];

/* The one UART that owns the CLI session.  iNav nulls mspPort->port on entry
 * and reboots to leave CLI (msp_serial.c:445-462), so this identifier stays
 * locked until mspSerialInit() runs again. */
static int s_cliIdentifier = MSP_PORT_IDENTIFIER_NONE;
static uint32_t s_bleCliGeneration;

#ifdef CONFIG_BT_ENABLED
static uint32_t s_bleGeneration;
#endif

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

#ifdef CONFIG_BT_ENABLED
static bool mspPortHasBle(void)
{
    for (uint8_t i = 0; i < MAX_MSP_PORT_COUNT; i++) {
        if (mspPorts[i].transport == MSP_TRANSPORT_UART &&
            mspPorts[i].identifier == (int)SERIAL_PORT_BLE) {
            return true;
        }
    }
    return false;
}
#endif

/*
 * BLE is a usage-table slot outside the persisted port-config range, so the
 * findByFunctionFrom() loop above never sees it.  Open it once and bind a
 * parser context; the guard keeps a repeated mspSerialAllocatePorts() re-run
 * from adding a second BLE context.
 */
static void mspSerialAttachBle(void)
{
#ifdef CONFIG_BT_ENABLED
    serialPortUsage_t *live = NULL;
    uartFrameFormat_t frame = { 0, 0, 0 };

    if (mspPortHasBle()) {
        return;
    }
    if (s_cliIdentifier == (int)SERIAL_PORT_BLE) {
        return;
    }
    if (serialOpen(SERIAL_PORT_BLE, PORT_FUNCTION_MSP, 0u, frame, false, false,
                   SERIAL_COMM_FULL_DUPLEX, &live) && live != NULL) {
        mspPort_t *slot = freePortSlot();

        if (slot != NULL) {
            mspPortInit(slot, SERIAL_PORT_BLE, MSP_TRANSPORT_UART, NULL);
        }
    }
#endif
}

void mspSerialInit(void)
{
    s_cliIdentifier = MSP_PORT_IDENTIFIER_NONE;
    for (uint8_t i = 0; i < MAX_MSP_PORT_COUNT; i++) {
        mspPortInit(&mspPorts[i], MSP_PORT_IDENTIFIER_NONE,
                    MSP_TRANSPORT_NONE, NULL);
    }
    mspSerialAllocatePorts();
    mspSerialAttachBle();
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

        if ((int)usage->identifier == s_cliIdentifier) {
            usage = serialFindNextByFunction(PORT_FUNCTION_MSP,
                                             usage->identifier);
            continue;
        }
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
    mspSerialAttachBle();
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
 * HIL replies carry the simulator state and must not stall the control slot.
 * A transport callback (the USB console) provides its own tryWrite; a UART
 * MSP port has none, so route MSP_SIMULATOR through the all-or-nothing
 * serialTryWrite() instead of the blocking serialWrite().  Every other
 * command keeps the existing blocking transport semantics.
 */
static void mspPortWriteFrame(mspPort_t *port, const uint8_t *buf, int len)
{
    if (len <= 0) {
        return;
    }
    if (port->packet.cmd == MSP_FC_SIMULATOR) {
        if (port->tryWrite != NULL) {
            (void)port->tryWrite(buf, len);
            return;
        }
        if (port->transport == MSP_TRANSPORT_UART && port->identifier >= 0) {
            (void)serialTryWrite((uint8_t)port->identifier, buf, len);
            return;
        }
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

/*
 * iNav passes MSP_SKIP_NON_MSP_DATA while armed, so '#' cannot enter CLI from
 * an MSP port in flight (fc_tasks.c:105-118).  The USB console path in
 * console.c keeps its existing ungated policy; only the MSP-port evaluation is
 * gated here.
 */
static bool mspCliEntryAllowed(void)
{
    return (rcOutputIsArmed == NULL) || !rcOutputIsArmed();
}

static bool mspCliNonMspByte(uint8_t byte)
{
    return byte == '#' && mspCliEntryAllowed() &&
           (consoleIsActive == NULL || !consoleIsActive());
}

static void mspEnterCli(mspPort_t *port)
{
    if (consoleEnterUart == NULL || !consoleEnterUart(port->identifier)) {
        port->cliPending = false;
        return;
    }
    s_cliIdentifier = port->identifier;
#ifdef CONFIG_BT_ENABLED
    if (port->identifier == (int)SERIAL_PORT_BLE) {
        s_bleCliGeneration = halBleConnectionGeneration();
    }
#endif
    mspPortInit(port, MSP_PORT_IDENTIFIER_NONE, MSP_TRANSPORT_NONE, NULL);
}

static void mspServiceCliPending(mspPort_t *port)
{
    if (!port->cliPending) {
        return;
    }
    if ((uint32_t)(platformMillis() - port->lastActivityMs) <
        MSP_CLI_ENTRY_QUIET_MS) {
        return;
    }
    mspEnterCli(port);
}

void mspSerialProcessOnePort(mspPort_t *port)
{
    uint8_t byte;

    if (!mspPortHasUart(port)) {
        return;
    }

#ifdef CONFIG_BT_ENABLED
    if (port->identifier == (int)SERIAL_PORT_BLE) {
        uint32_t generation = halBleConnectionGeneration();

        if (generation != s_bleGeneration) {
            s_bleGeneration = generation;
            mspPortInit(port, (int)SERIAL_PORT_BLE, MSP_TRANSPORT_UART, NULL);
        }
    }
#endif

    while (serialRead((uint8_t)port->identifier, &byte, 1, 0) == 1) {
        port->lastActivityMs = platformMillis();

        if (port->cliPending) {
            if (byte == '$') {
                port->cliPending = false;
            } else {
                continue;
            }
        } else if (port->c_state == MSP_STATE_IDLE && mspCliNonMspByte(byte)) {
            port->cliPending = true;
            continue;
        }

        mspPortProcessByte(port, byte);
        if (port->c_state == MSP_STATE_COMMAND_RECEIVED) {
            mspSerialProcessCommand(port);
            break;
        }
    }

    mspServiceCliPending(port);
}

void mspSerialProcess(void)
{
#ifdef CONFIG_BT_ENABLED
    if (s_cliIdentifier == (int)SERIAL_PORT_BLE &&
        halBleConnectionGeneration() != s_bleCliGeneration) {
        s_cliIdentifier = MSP_PORT_IDENTIFIER_NONE;
        if (consoleAbortCli != NULL) {
            consoleAbortCli();
        }
        mspSerialAllocatePorts();
    }
#endif
    for (uint8_t i = 0; i < MAX_MSP_PORT_COUNT; i++) {
        if (mspPortHasUart(&mspPorts[i])) {
            mspSerialProcessOnePort(&mspPorts[i]);
        }
    }
}
