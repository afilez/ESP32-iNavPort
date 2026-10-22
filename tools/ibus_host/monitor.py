#!/usr/bin/env python3
"""Read-only iBUS frame monitor: classify whatever the bus carries.

Opens a serial port without transmitting anything (DTR/RTS deasserted), frames
incoming bytes with FrameParser and reports the traffic mix:

    4-byte frames    master requests / discovery echoes (cmd|addr byte)
    32-byte frames   servo/RC frames (first two header bytes)
    other            any other checksum-valid frame length (4..32)
    invalid          bytes dropped because of a bad length or checksum

This tool never writes to the port and never scans addresses, so it is safe to
attach to a live bus.

Examples:
    python3 tools/ibus_host/monitor.py --port /dev/ttyUSB0
    python3 tools/ibus_host/monitor.py --port /dev/ttyUSB0 --duration 10
"""

import argparse
import sys
import time
from collections import Counter

import serial

from ibus_protocol import FrameParser, checksum

READ_CHUNK_MIN = 1
IDLE_SLEEP = 0.002


def _rx_checksum(raw: bytes) -> int:
    return raw[-2] | (raw[-1] << 8)


def _format_counts(counts: Counter, indent: str = "  ") -> list[str]:
    return [f"{indent}{key}: {value}" for key, value in sorted(counts.items())]


def _parser() -> argparse.ArgumentParser:
    epilog = """\
examples:
  %(prog)s --port /dev/ttyUSB0
      listen for 5 seconds and print the frame classification
  %(prog)s --port /dev/ttyUSB0 --duration 30
      listen for 30 seconds

notes:
  The monitor is read-only: no request is ever sent, DTR and RTS stay low.
  Frame lengths are classified as 4-byte (request/echo), 32-byte (servo),
  other valid, and invalid bytes.

exit codes:
  0  normal completion or Ctrl-C
  2  serial port failure or invalid --duration
"""
    p = argparse.ArgumentParser(
        description="Read-only iBUS frame monitor and traffic classifier.",
        epilog=epilog,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    p.add_argument("--port", required=True,
                   help="serial port to listen on, e.g. /dev/ttyUSB0")
    p.add_argument("--baud", type=int, default=115200,
                   help="serial baud rate (default: %(default)s)")
    p.add_argument("--duration", type=float, default=5.0,
                   help="listen duration in seconds (default: %(default)s)")
    return p


def main() -> int:
    args = _parser().parse_args()
    if args.duration <= 0:
        print("--duration must be greater than 0", file=sys.stderr)
        return 2

    try:
        ser = serial.Serial(args.port, args.baud, timeout=0)
        try:
            ser.dtr = False
            ser.rts = False
        except (OSError, serial.SerialException):
            pass
        ser.reset_input_buffer()
    except (OSError, serial.SerialException) as exc:
        print(f"open {args.port} failed: {exc}", file=sys.stderr)
        return 2

    parser = FrameParser()
    total_bytes = 0
    count_4 = 0
    count_32 = 0
    count_other = 0
    cmd_addr: Counter = Counter()
    header_32: Counter = Counter()
    last_frame_ts = None
    intervals: list[float] = []
    interrupted = False

    print(
        f"ibus_monitor: port={args.port} baud={args.baud} "
        f"duration={args.duration}s read-only",
        file=sys.stderr,
    )

    start = time.monotonic()
    try:
        while time.monotonic() - start < args.duration:
            chunk = ser.read(ser.in_waiting or READ_CHUNK_MIN)
            now = time.monotonic()
            if not chunk:
                time.sleep(IDLE_SLEEP)
                continue

            total_bytes += len(chunk)
            for frame in parser.feed(chunk):
                if checksum(frame.raw[:-2]) != _rx_checksum(frame.raw):
                    parser.invalid += 1
                    continue
                if last_frame_ts is not None:
                    intervals.append((now - last_frame_ts) * 1000.0)
                last_frame_ts = now
                length = frame.length
                if length == 4:
                    count_4 += 1
                    cmd_addr[f"0x{frame.raw[1]:02X}"] += 1
                elif length == 32:
                    count_32 += 1
                    header_32[f"0x{frame.raw[0]:02X} 0x{frame.raw[1]:02X}"] += 1
                else:
                    count_other += 1
    except KeyboardInterrupt:
        interrupted = True
    finally:
        ser.close()

    if intervals:
        interval_min = min(intervals)
        interval_avg = sum(intervals) / len(intervals)
        interval_max = max(intervals)
        interval_text = (
            f"min={interval_min:.2f}ms avg={interval_avg:.2f}ms max={interval_max:.2f}ms"
        )
    else:
        interval_text = "min=0.00ms avg=0.00ms max=0.00ms"

    print(
        f"summary: total_bytes={total_bytes} frames_4b={count_4} frames_32b={count_32} "
        f"frames_other={count_other} invalid={parser.invalid} "
        f"intervals={len(intervals)} interval_{interval_text}"
    )
    print(f"4-byte cmd|addr counts: {count_4}")
    for line in _format_counts(cmd_addr):
        print(line)
    print(f"32-byte header counts: {count_32}")
    for line in _format_counts(header_32):
        print(line)
    print(f"other valid frames: {count_other}")
    print(f"invalid bytes: {parser.invalid}")

    trailing = len(parser._buf)
    if trailing:
        print(f"unparsed trailing bytes: {trailing}")
    if interrupted:
        print("interrupted: Ctrl-C")

    return 0


if __name__ == "__main__":
    sys.exit(main())
