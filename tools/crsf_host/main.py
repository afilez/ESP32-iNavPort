#!/usr/bin/env python3
"""CRSF host: send RC channel frames and read airspeed telemetry from the bridge.

The PC acts as the receiver side of a CRSF link.  It sends 0x16 channel frames
to keep the bridge's receiver parser alive, then decodes the bridge's 0x0A
airspeed telemetry (ASPD, 0.1 km/h).
"""

import argparse
import json
import sys
import time
from datetime import datetime

import serial

from crsf_protocol import (
    CHANNEL_CENTER,
    TYPE_AIRSPEED,
    Frame,
    FrameParser,
    build_airspeed,
    build_rc_channels,
    decode_airspeed,
    unpack_channels,
)
from host import CrsfHost


def _timestamp() -> str:
    return datetime.now().strftime("%H:%M:%S.%f")[:-3]


def _print_airspeed(frame: Frame, as_json: bool) -> None:
    kmh = decode_airspeed(frame.payload)
    if as_json:
        print(
            json.dumps(
                {
                    "ts": time.time(),
                    "type": "airspeed",
                    "kmh": kmh,
                    "raw": frame.payload.hex().upper(),
                }
            ),
            flush=True,
        )
    else:
        print(f"[{_timestamp()}] ASPD={kmh:.1f} km/h raw={frame.payload.hex().upper()}", flush=True)


def _self_test() -> int:
    channels = list(range(172, 172 + 16 * 100, 100))
    frame = build_rc_channels(channels)
    parsed = FrameParser().feed(frame)
    assert len(parsed) == 1 and parsed[0].frame_type == 0x16
    assert unpack_channels(parsed[0].payload) == channels

    airspeed = build_airspeed(12.3)
    parsed = FrameParser().feed(airspeed)
    assert len(parsed) == 1 and parsed[0].frame_type == TYPE_AIRSPEED
    assert abs(decode_airspeed(parsed[0].payload) - 12.3) < 0.05

    corrupt = bytearray(airspeed)
    corrupt[-1] ^= 0xFF
    assert FrameParser().feed(bytes(corrupt)) == []
    print("crsf_host self-test: ok")
    return 0


def _parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="CRSF host: send RC channels and read bridge airspeed telemetry.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""\
examples:
  %(prog)s --port /dev/ttyUSB0
      send RC frames at 50 Hz and print ASPD until Ctrl-C
  %(prog)s --port /dev/ttyUSB0 --once --timeout-ms 5000
      wait for one ASPD frame, then exit
  %(prog)s --port /dev/ttyUSB0 --duration 10 --json
      print JSON lines for 10 seconds
  %(prog)s --self-test
      run framing and parser checks without hardware

exit codes:
  0  airspeed received (or self-test passed)
  1  no airspeed telemetry within the deadline
  2  serial port failure
""",
    )
    p.add_argument("--port", help="serial port of the receiver link, e.g. /dev/ttyUSB0")
    p.add_argument("--baud", type=int, default=420000,
                   help="CRSF baud rate (default: %(default)s)")
    p.add_argument("--rate-hz", type=float, default=50.0,
                   help="RC channel frame rate (default: %(default)s)")
    p.add_argument("--duration", type=float, default=0.0,
                   help="stop after N seconds; 0 means until Ctrl-C (default: %(default)s)")
    p.add_argument("--timeout-ms", type=int, default=5000,
                   help="give up if no airspeed frame arrives in N ms (default: %(default)s)")
    p.add_argument("--once", action="store_true",
                   help="exit after the first airspeed frame")
    p.add_argument("--no-rc", action="store_true",
                   help="do not send RC channel frames (diagnostic only)")
    p.add_argument("--json", action="store_true", help="print one JSON object per frame")
    p.add_argument("--self-test", action="store_true",
                   help="run framing/parser checks without opening a port")
    return p


def main() -> int:
    args = _parser().parse_args()

    if args.self_test:
        return _self_test()
    if not args.port:
        print("--port is required unless --self-test is used", file=sys.stderr)
        return 2
    if args.rate_hz <= 0:
        print("--rate-hz must be positive", file=sys.stderr)
        return 2

    print(
        f"crsf_host: port={args.port} baud={args.baud} rate={args.rate_hz:g}Hz "
        f"timeout={args.timeout_ms}ms",
        file=sys.stderr,
    )

    try:
        host = CrsfHost(args.port, args.baud)
    except serial.SerialException as exc:
        print(f"open {args.port} failed: {exc}", file=sys.stderr)
        return 2

    start = time.monotonic()
    next_send = start
    next_status = start + 1.0
    deadline = start + args.timeout_ms / 1000.0
    airspeed_seen = 0

    try:
        while True:
            now = time.monotonic()
            if not args.no_rc and now >= next_send:
                host.send_rc([CHANNEL_CENTER] * 16)
                next_send += 1.0 / args.rate_hz
                if next_send < now:
                    next_send = now + 1.0 / args.rate_hz

            for frame in host.poll():
                if frame.frame_type == TYPE_AIRSPEED:
                    _print_airspeed(frame, args.json)
                    airspeed_seen += 1
                    if args.once:
                        return 0

            now = time.monotonic()
            if args.duration and now - start >= args.duration:
                break
            if airspeed_seen == 0 and now >= deadline:
                print("no airspeed telemetry before deadline", file=sys.stderr)
                break
            if now >= next_status and not args.json:
                print(
                    f"[{_timestamp()}] RX frames={host.stats.frames} "
                    f"ASPD={airspeed_seen} rc_tx={host.stats.rc_sent}",
                    file=sys.stderr,
                )
                next_status = now + 1.0
            time.sleep(0.001)
    except KeyboardInterrupt:
        pass
    finally:
        host.close()
        s = host.stats
        print(
            f"stats: rc_sent={s.rc_sent} frames={s.frames} airspeed={airspeed_seen} "
            f"invalid={s.invalid} crc_errors={s.crc_errors}",
            file=sys.stderr,
        )

    if airspeed_seen > 0:
        return 0
    if args.no_rc:
        print("no RC frames were sent; the bridge gates telemetry on channel frames",
              file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main())
