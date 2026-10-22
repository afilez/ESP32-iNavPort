#pragma once

#include "rc_channels.h"

bool rcOutputInit(void);
void rcOutputProcess(const rcChannels_t *channels);
bool rcOutputIsArmed(void);
