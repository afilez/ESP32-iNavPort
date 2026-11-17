# Flash partition layout (4 MiB, no OTA)

Status: decided 2026-11-17. Applies to `FC_C6_GY87` and `FC_S3_GY87`.
Source of truth for the on-flash table: `partitions.csv` at the repository root.

## Table

| Name | Type | SubType | Offset | Size |
|---|---|---|---|---|
| nvs | data | nvs | `0x9000` | `0x10000` (64 KiB) |
| phy_init | data | phy | `0x19000` | `0x1000` (4 KiB) |
| factory | app | factory | `0x20000` | `0x3E0000` (3.875 MiB) |

The partition table itself stays at the ESP-IDF default offset `0x8000`
(`CONFIG_PARTITION_TABLE_OFFSET=0x8000`).

Budget: `0x20000 + 0x3E0000 = 0x400000` (4 MiB). The gap
`0x1A000-0x20000` is 24 KiB of slack between the end of `phy_init` and the
factory app offset; it is not assigned to any partition.

Alignment: `factory` starts at `0x20000`, so the app offset is 0x10000-aligned.
The 64 KiB NVS requirement is satisfied by `nvs` at `0x9000` with
`0x10000` bytes.

## Why no OTA

The control firmware is flashed over USB-Serial/JTAG on the bench and has no
field-update requirement. Both boards carry 4 MiB of in-package flash. A
dual-slot OTA layout at 4 MiB would split the flash into two ~1.9 MiB app
slots, or `factory` plus two OTA slots of ~1.2 MiB each, which is tight for
the control firmware plus the configuration container. There is therefore no
`otadata` partition, no OTA slot and no coredump partition; the single
`factory` slot is maximized instead.

If OTA is required later, that is a new decision: it needs a new partition
table and a new plan, not an edit of this one.

## Changing this layout

Changing any offset or size requires a new decision record. Do not edit
`partitions.csv` or this table in place: a partition-table change invalidates
the existing NVS contents, so the board must be erased and provisioned again
(`erase-flash` plus the provisioning checklist).
