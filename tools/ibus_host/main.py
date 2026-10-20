#!/usr/bin/env python3
"""iBUS host tool: act as the telemetry master and poll sensor devices.

The host scans addresses 1..15 (or one address with --address), requests the
sensor type, then polls measurements continuously.

Examples:
    python3 tools/ibus_host/main.py --port /dev/ttyUSB0
    python3 tools/ibus_host/main.py --port /dev/ttyUSB0 --address 15 --once
    python3 tools/ibus_host/main.py --port /dev/ttyUSB0 --json
"""

import argparse
import json
import sys
import time
from datetime import datetime

import serial

from host import IbusMaster
from ibus_protocol import decode, type_name


def _timestamp() -> str:
    return datetime.now().strftime("%H:%M:%S.%f")[:-3]


def _print_scan(found: dict) -> None:
    if not found:
        print("scan: no sensor responded", file=sys.stderr)
        return
    for address, (type_id, size) in found.items():
        if type_id is None:
            print(f"scan: addr={address:02d} discovery echo only, no type", file=sys.stderr)
        else:
            print(
                f"scan: addr={address:02d} type=0x{type_id:02X} ({type_name(type_id)}) size={size}",
                file=sys.stderr,
            )


def _emit(master: IbusMaster, address: int, type_id: int, as_json: bool) -> None:
    frame = master.measure(address)
    if frame is None:
        if as_json:
            print(json.dumps({"ts": time.time(), "addr": address, "timeout": True}))
        else:
            print(f"[{_timestamp()}] addr={address:02d} TIMEOUT")
        return

    name, value, unit = decode(type_id, frame.payload)
    raw = frame.payload.hex().upper()
    if as_json:
        print(
            json.dumps(
                {
                    "ts": time.time(),
                    "addr": address,
                    "type": type_id,
                    "name": name,
                    "value": value,
                    "unit": unit,
                    "raw": raw,
                }
            )
        )
    else:
        print(f"[{_timestamp()}] addr={address:02d} {name}={value} {unit} raw={raw}")


def _parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="iBUS telemetry master: discover sensors and poll measurements.",
    )
    p.add_argument("--port", required=True, help="serial port, e.g. /dev/ttyUSB0")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--address", type=int, default=None, help="poll only this address (0..15)")
    p.add_argument("--stop-on-miss", action="store_true", help="stop scanning at the first silent address")
    p.add_argument("--period-ms", type=int, default=10, help="delay between two requests")
    p.add_argument("--timeout-ms", type=int, default=30, help="response timeout per request")
    p.add_argument("--duration", type=float, default=0.0, help="stop after N seconds (0 = forever)")
    p.add_argument("--once", action="store_true", help="one measurement per sensor, then exit")
    p.add_argument("--json", action="store_true", help="emit one JSON object per measurement")
    return p


def main() -> int:
    args = _parser().parse_args()
    if args.address is not None and not 0 <= args.address <= 0x0F:
        print("--address must be 0..15", file=sys.stderr)
        return 2

    try:
        master = IbusMaster(args.port, args.baud, args.timeout_ms)
    except serial.SerialException as exc:
        print(f"open {args.port} failed: {exc}", file=sys.stderr)
        return 2

    try:
        addresses = [args.address] if args.address is not None else range(1, 16)
        found = master.scan(addresses, stop_on_miss=args.stop_on_miss)
        _print_scan(found)

        sensors = {addr: type_id for addr, (type_id, _) in found.items() if type_id is not None}
        if not sensors:
            print(
                "no usable sensor found; check wiring/baud and whether the device "
                "answers discovery with a 4-byte echo",
                file=sys.stderr,
            )
            return 1

        start = time.monotonic()
        period = max(args.period_ms, 0) / 1000.0

        if args.once:
            for address, type_id in sensors.items():
                _emit(master, address, type_id, args.json)
        else:
            while True:
                for address, type_id in sensors.items():
                    _emit(master, address, type_id, args.json)
                    time.sleep(period)
                    if args.duration and time.monotonic() - start >= args.duration:
                        break
                if args.duration and time.monotonic() - start >= args.duration:
                    break
    except KeyboardInterrupt:
        pass
    finally:
        master.stats.invalid = master.parser.invalid
        s = master.stats
        print(
            f"stats: sent={s.sent} recv={s.received} timeout={s.timeouts} "
            f"invalid={s.invalid} unsolicited={s.unsolicited}",
            file=sys.stderr,
        )
        master.close()

    return 0


if __name__ == "__main__":
    sys.exit(main())
