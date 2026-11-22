#include "ibus_master_service.h"

#include <stddef.h>

#include "ibus_esc.h"
#include "ibus_master.h"
#include "rc/rc_channels.h"

/*
 * fc_main.c owns the resolved port table; these weak seams keep narrow host
 * binaries linkable without the bridge or the output layer.  The firmware
 * resolves the strong symbols.
 */
extern const rcChannels_t *fcBridgeGetChannels(void) __attribute__((weak));
extern bool rcOutputIsArmed(void) __attribute__((weak));

static bool s_active;

void ibusMasterServiceConfigure(bool active)
{
    s_active = active;
}

bool ibusMasterServiceActive(void)
{
    return s_active;
}

void ibusMasterServiceInit(void)
{
    if (!s_active) {
        return;
    }
    (void)ibusMasterInit();
}

void ibusMasterServiceProcess(void)
{
    const rcChannels_t *channels;
    bool armed;

    if (!s_active) {
        return;
    }
    channels = fcBridgeGetChannels != NULL ? fcBridgeGetChannels() : NULL;
    armed = rcOutputIsArmed != NULL && rcOutputIsArmed();
    ibusMasterProcess();
    ibusEscProcess(channels, armed);
}