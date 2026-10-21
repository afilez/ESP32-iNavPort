#pragma once

#include <stdbool.h>
#include "rc_channels.h"

bool rcSourceInit(void);
void rcSourceProcess(void);
const rcChannels_t *rcSourceGetChannels(void);
