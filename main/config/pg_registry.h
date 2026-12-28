/*
 * Parameter-group registry.
 *
 * Gives every configuration group a stable PG id and a version so the iNav
 * MSP2_COMMON_PG_LIST (0x1008) and MSP2_COMMON_SETTING_INFO (0x1007) commands
 * can report which group owns a setting and which setting indexes it spans.
 *
 * Ids reuse iNav's numbers where a counterpart exists
 * (tools/reference/inav-7.1.0-rc1/src/main/config/parameter_group_ids.h:29-63). Groups without an
 * iNav counterpart use the private 2000..2999 range and are marked INVENTED;
 * they stay outside iNav's PG_ID_FIRST..PG_ID_LAST window on purpose.
 *
 * The registry owns no values. A group maps a parameter-name prefix onto an id,
 * so the group list cannot drift from the table owned by param.c.
 *
 * The registry API itself is INVENTED: iNav has no enumerable PG registry in
 * this sense. Only the id values and the MSP2_COMMON_PG_LIST wire format are
 * taken from iNav; the grouping of local parameters is a local decision.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define PG_REGISTRY_ID_LOCAL_FIRST 2000u
#define PG_REGISTRY_ID_LOCAL_LAST  2999u

typedef struct {
    uint16_t id;          /* stable PG id reported on the wire */
    uint16_t version;     /* layout version of the group, 1 = first layout */
    const char *name;     /* group name, for diagnostics and PG enumeration */
    const char *paramPrefix; /* owned parameter-name prefixes, comma separated,
                              * NULL = values live outside the C1 table */
} pgRegistryEntry_t;

/* Registry size and indexed access. Entries are ordered by ascending id. */
int pgRegistryCount(void);
const pgRegistryEntry_t *pgRegistryAt(int index);

const pgRegistryEntry_t *pgRegistryFind(uint16_t id);

/* Group that owns `paramName`, or NULL when no prefix covers it.  The longest
 * matching token wins, so a group can list a full name to claim exactly that
 * parameter ahead of another group's shorter, broader prefix. */
const pgRegistryEntry_t *pgRegistryFindByParam(const char *paramName);

/*
 * Enumerate one group: id, name, size in bytes and version. `size` is the sum
 * of the stored widths of the group's parameters, 0 for value-less groups.
 * Out pointers may be NULL. Returns false for an out-of-range index.
 */
bool pgRegistryDescribe(int index, uint16_t *id, const char **name,
                        uint16_t *size, uint16_t *version);

/* Bytes of parameter storage owned by the group (0 when it owns none). */
uint16_t pgRegistrySize(const pgRegistryEntry_t *entry);

/*
 * First and last parameter-table index owned by the group. False when the
 * group has no parameters, the table is not initialised, or the group's
 * parameters are not one contiguous run.
 *
 * A group may own several prefixes, listed comma separated in
 * pgRegistryEntry_t::paramPrefix; a single prefix is still a one-token list.
 * The prefixes may be disjoint, but every parameter they match must still form
 * one run in the table.
 *
 * Both indexes are absolute setting indexes: they count positions in the
 * single ordered table exposed by paramAt()/paramCount(), which is the same
 * space MSP2_COMMON_SETTING_INFO reports as the "absolute setting index"
 * (tools/reference/inav-7.1.0-rc1/src/main/fc/settings.c:132-135, fc_msp.c:3454-3455) and the index
 * form of MSP2_COMMON_SETTING accepts (fc_msp.c:3289-3317). iNav derives a
 * PG_LIST entry by accumulating per-PG setting counts
 * (settings.c:334-347) and writes (pgId, start, end)
 * (fc_msp.c:3502-3524), so a span must never contain a setting owned by
 * another group. Split groups are refused rather than widened.
 */
bool pgRegistryParamRange(const pgRegistryEntry_t *entry, uint16_t *start,
                          uint16_t *end);
