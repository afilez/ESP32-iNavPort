/*
 * iNav global setting index -> local parameter name.
 *
 * The Configurator addresses MSP2_COMMON_SETTING by iNav's settings.yaml
 * ordinal.  Only the parameters that exist on both sides are mapped; a name
 * that iNav does not define has no index here.
 */
#pragma once

#include <stdint.h>

const char *paramNameFromInavIndex(uint16_t index);
int paramInavIndexForName(const char *name);
