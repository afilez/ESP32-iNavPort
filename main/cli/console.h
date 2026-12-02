#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "control/setpoint.h"

typedef bool (*consoleCmdFn)(int argc, char **argv);

/* Console routing state. Exactly one value applies at a time. */
typedef enum {
    CONSOLE_MODE_IDLE = 0,      /* text bytes are not CLI commands */
    CONSOLE_MODE_CLI_PENDING,   /* '#' seen; waiting for 100 ms of quiet */
    CONSOLE_MODE_CLI,           /* line editor active; MSP disabled */
    CONSOLE_MODE_MSP            /* receiving one MSP frame */
} consoleMode_t;

bool consoleInit(void);
void consoleProcess(void);
/* Run at most one deferred i2cscan request. Call from the housekeeping slot. */
void consoleI2cService(void);
int  consoleWrite(const uint8_t *buf, int len);

/* Attach the single CLI session to a runtime MSP UART.  Returns false when a
 * console session is already active or pending, so only one CLI instance can
 * exist (iNav cliEnter() ignores a second serial port, cli.c:5030-5034).
 * Input and output then use serialRead()/serialWrite() on that identifier. */
bool consoleEnterUart(int identifier);

/* Abort the active CLI session without rebooting (e.g. its transport link
 * disappeared).  Clears routing so MSP can own the port again. */
void consoleAbortCli(void);

/* True while a CLI session is active or waiting for its quiet window.  Other
 * MSP ports keep processing commands during this time. */
bool consoleIsActive(void);
bool consoleRegisterCommand(const char *name, consoleCmdFn fn,
                            const char *help);

/* Current routing state, for host tests and diagnostics. */
consoleMode_t consoleMode(void);

/* True while a prompt is waiting to be emitted. */
bool consolePromptPending(void);

/* Number of console errors (bad MSP frame, failed write) since init. */
uint32_t consoleErrorCount(void);

/* MSP_SIMULATOR replies discarded whole because the non-blocking USB write
 * could not queue the entire frame. */
uint32_t consoleMspDropCount(void);

/* Latest derived flight mode and validity, supplied by the control loop. */
void consoleSetModeStatus(outputMode_t mode, bool navValid,
                          bool attitudeValid);

/* True when `save`, `defaults` or MSP_EEPROM_WRITE asked for a reboot. The
 * main loop must let the reply reach the host before calling
 * consoleResetComplete() and platformReboot(). */
bool consoleResetRequested(void);

/* Clear the pending request after the reboot has been performed. */
void consoleResetComplete(void);
