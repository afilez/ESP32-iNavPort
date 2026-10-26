#!/usr/bin/env python3
"""CRSF host: send RC channel frames and read telemetry from the bridge.

The PC acts as the receiver side of a CRSF link.  It sends 0x16 channel frames
to keep the bridge's receiver parser alive, then decodes the bridge's 0x0A
airspeed telemetry (ASPD, 0.1 km/h), 0x1E attitude telemetry (radians x 10000,
field order pitch/roll/yaw) and 0x02 GPS telemetry (E7 degrees, 0.1 km/h,
0.01 deg course, metres + 1000 altitude).
"""

import argparse
import json
import math
import struct
import sys
import time
from datetime import datetime

import serial

from crsf_protocol import (
    ADDRESS_FLIGHT_CONTROLLER,
    TYPE_AIRSPEED,
    TYPE_ATTITUDE,
    TYPE_GPS,
    Frame,
    FrameParser,
    build_airspeed,
    build_frame,
    build_rc_channels,
    decode_airspeed,
    decode_attitude,
    decode_position,
    unpack_channels,
)
from host import CrsfHost
from rc_profiles import (
    PROFILE_NAMES,
    channels_to_raw,
    parse_overrides,
    profile_channels,
)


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


def _print_attitude(frame: Frame, as_json: bool) -> None:
    roll, pitch, yaw = decode_attitude(frame.payload)
    roll_deg = math.degrees(roll)
    pitch_deg = math.degrees(pitch)
    yaw_deg = math.degrees(yaw)
    if as_json:
        print(
            json.dumps(
                {
                    "ts": time.time(),
                    "type": "attitude",
                    "roll_deg": roll_deg,
                    "pitch_deg": pitch_deg,
                    "yaw_deg": yaw_deg,
                    "roll_rad": roll,
                    "pitch_rad": pitch,
                    "yaw_rad": yaw,
                    "raw": frame.payload.hex().upper(),
                }
            ),
            flush=True,
        )
    else:
        print(
            f"[{_timestamp()}] ATT pitch={pitch_deg:.2f}deg "
            f"roll={roll_deg:.2f}deg yaw={yaw_deg:.2f}deg "
            f"raw={frame.payload.hex().upper()}",
            flush=True,
        )


def _print_position(frame: Frame, as_json: bool) -> None:
    pos = decode_position(frame.payload)
    if as_json:
        print(
            json.dumps(
                {
                    "ts": time.time(),
                    "type": "position",
                    "lat": pos["lat"],
                    "lon": pos["lon"],
                    "altitude_m": pos["altitude_m"],
                    "speed_kmh": pos["speed_kmh"],
                    "course_deg": pos["course_deg"],
                    "satellites": pos["satellites"],
                    "raw": frame.payload.hex().upper(),
                }
            ),
            flush=True,
        )
    else:
        print(
            f"[{_timestamp()}] GPS lat={pos['lat']:.7f} lon={pos['lon']:.7f} "
            f"alt={pos['altitude_m']}m speed={pos['speed_kmh']:.1f}km/h "
            f"course={pos['course_deg']:.2f} sats={pos['satellites']} "
            f"raw={frame.payload.hex().upper()}",
            flush=True,
        )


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

    attitude = build_frame(
        ADDRESS_FLIGHT_CONTROLLER, TYPE_ATTITUDE, struct.pack(">hhh", -872, 1745, 15707)
    )
    parsed = FrameParser().feed(attitude)
    assert len(parsed) == 1 and parsed[0].frame_type == TYPE_ATTITUDE
    roll, pitch, yaw = decode_attitude(parsed[0].payload)
    assert abs(roll - 0.1745) < 0.0001
    assert abs(pitch + 0.0872) < 0.0001
    assert abs(yaw - 1.5707) < 0.0001

    position = build_frame(
        ADDRESS_FLIGHT_CONTROLLER,
        TYPE_GPS,
        struct.pack(">iiHHHB", 475000000, 85000000, 444, 27050, 1512, 11),
    )
    parsed = FrameParser().feed(position)
    assert len(parsed) == 1 and parsed[0].frame_type == TYPE_GPS
    pos = decode_position(parsed[0].payload)
    assert abs(pos["lat"] - 47.5) < 1e-6
    assert abs(pos["lon"] - 8.5) < 1e-6
    assert abs(pos["speed_kmh"] - 44.4) < 1e-6
    assert abs(pos["course_deg"] - 270.5) < 1e-6
    assert pos["altitude_m"] == 512
    assert pos["satellites"] == 11

    corrupt = bytearray(airspeed)
    corrupt[-1] ^= 0xFF
    assert FrameParser().feed(bytes(corrupt)) == []
    print("crsf_host self-test: ok")
    return 0


def _parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="CRSF host: send RC channels and read bridge telemetry.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""\
examples:
  %(prog)s --port /dev/ttyUSB0
      send RC frames at 50 Hz and print ASPD until Ctrl-C
  %(prog)s --port /dev/ttyUSB0 --once --timeout-ms 5000
      wait for one telemetry frame, then exit
  %(prog)s --port /dev/ttyUSB0 --duration 10 --json
      print JSON lines for 10 seconds
  %(prog)s --port /dev/ttyUSB0 --profile aileron-pos --set 5=2000
      send a scripted channel profile (see --list-profiles)
  %(prog)s --self-test
      run framing and parser checks without hardware

decoded telemetry:
  0x0A  airspeed, 0.1 km/h
  0x1E  attitude, pitch/roll/yaw, radians x 10000 on the wire
  0x02  GPS, E7 degrees, 0.1 km/h, 0.01 deg course, metres + 1000

exit codes:
  0  telemetry received (or self-test passed)
  1  no telemetry within the deadline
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
                   help="give up if no telemetry frame arrives in N ms (default: %(default)s)")
    p.add_argument("--once", action="store_true",
                   help="exit after the first telemetry frame of any type")
    p.add_argument("--no-rc", action="store_true",
                   help="do not send RC channel frames (diagnostic only)")
    p.add_argument("--json", action="store_true", help="print one JSON object per frame")
    p.add_argument("--profile", choices=PROFILE_NAMES, default="neutral",
                   help="RC channel profile sent at --rate-hz (default: %(default)s)")
    p.add_argument("--set", action="append", metavar="CHANNEL=US",
                   help="override one channel in microseconds (repeatable)")
    p.add_argument("--list-profiles", action="store_true",
                   help="print the built-in profile names and exit")
    p.add_argument("--self-test", action="store_true",
                   help="run framing/parser checks without opening a port")
    return p


def main() -> int:
    args = _parser().parse_args()

    if args.self_test:
        return _self_test()
    if args.list_profiles:
        for name in PROFILE_NAMES:
            print(name)
        return 0
    if not args.port:
        print("--port is required unless --self-test is used", file=sys.stderr)
        return 2
    if args.rate_hz <= 0:
        print("--rate-hz must be positive", file=sys.stderr)
        return 2

    try:
        rc_channels = channels_to_raw(
            profile_channels(args.profile, parse_overrides(args.set))
        )
    except ValueError as exc:
        print(f"bad channel profile: {exc}", file=sys.stderr)
        return 2

    print(
        f"crsf_host: port={args.port} baud={args.baud} rate={args.rate_hz:g}Hz "
        f"profile={args.profile} timeout={args.timeout_ms}ms",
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
    attitude_seen = 0
    position_seen = 0

    try:
        while True:
            now = time.monotonic()
            if not args.no_rc and now >= next_send:
                host.send_rc(rc_channels)
                next_send += 1.0 / args.rate_hz
                if next_send < now:
                    next_send = now + 1.0 / args.rate_hz

            for frame in host.poll():
                if frame.frame_type == TYPE_AIRSPEED:
                    _print_airspeed(frame, args.json)
                    airspeed_seen += 1
                elif frame.frame_type == TYPE_ATTITUDE:
                    _print_attitude(frame, args.json)
                    attitude_seen += 1
                elif frame.frame_type == TYPE_GPS:
                    _print_position(frame, args.json)
                    position_seen += 1
                else:
                    continue
                if args.once:
                    return 0

            now = time.monotonic()
            if args.duration and now - start >= args.duration:
                break
            if airspeed_seen + attitude_seen + position_seen == 0 and now >= deadline:
                print("no telemetry before deadline", file=sys.stderr)
                break
            if now >= next_status and not args.json:
                print(
                    f"[{_timestamp()}] RX frames={host.stats.frames} "
                    f"ASPD={airspeed_seen} ATT={attitude_seen} GPS={position_seen} "
                    f"rc_tx={host.stats.rc_sent}",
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
            f"attitude={attitude_seen} position={position_seen} "
            f"invalid={s.invalid} crc_errors={s.crc_errors}",
            file=sys.stderr,
        )

    if airspeed_seen + attitude_seen + position_seen > 0:
        return 0
    if args.no_rc:
        print("no RC frames were sent; the bridge gates telemetry on channel frames",
              file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main())
