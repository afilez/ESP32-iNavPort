/*
 * iNav setting index -> local parameter name.
 *
 * The index is the firmware's own key: MSP2_COMMON_SETTING_INFO reports it and
 * the Configurator echoes it back verbatim.  It must be unique and round-trip
 * through both lookups; it is not required to equal iNav's target-specific
 * settingsTable position.  Only parameters that exist on both sides are
 * mapped; a name that iNav does not define has no index here.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

const char *paramNameFromInavIndex(uint16_t index);
int paramInavIndexForName(const char *name);

/* Read-only enumeration of the generated table, in file order. */
size_t paramInavIndexCount(void);
bool paramInavIndexAt(size_t row, uint16_t *index, const char **name);
