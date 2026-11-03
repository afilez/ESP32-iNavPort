#!/usr/bin/env python3
"""CRSF RC frame injector with an MSP_RC/MSP_SERVO observer.

The PC replaces the receiver on the FC's CRSF link: it sends
RC_CHANNELS_PACKED (0x16) frames at a fixed rate and, optionally, polls the
FC console (MSPv1) for MSP_RC, MSP_SERVO and MSP_STATUS so the receiver ->
mixer -> PWM path can be checked without sensors.

Ctrl-C stops the frame stream and keeps the MSP poll running for a short
hold window, so the failsafe transition can be observed.
"""

# pyright: reportMissingImports=false

import argparse
import struct
import sys
import time
from pathlib import Path

TOOLS_DIR = Path(__file__).resolve().parents[2] / "tools" / "crsf_host"
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

from crsf_protocol import (  # noqa: E402
    ADDRESS_FLIGHT_CONTROLLER,
    TYPE_LINK_STATISTICS,
    TYPE_RC_CHANNELS,
    build_frame,
    build_rc_channels,
    crc8,
    unpack_channels,
)
from rc_profiles import (  # noqa: E402
    PROFILE_NAMES,
    channels_to_raw,
    parse_overrides,
    profile_channels,
    raw_to_us,
    us_to_raw,
)

DEFAULT_CRSF_BAUD = 420000
DEFAULT_MSP_BAUD = 115200

MSP_STATUS = 101
MSP_SERVO = 103
MSP_RC = 105

MSP_FLAG_ARM = 0x00000001
MSP_FLAG_ANGLE = 0x00000002
MSP_FLAG_NAV_RTH = 0x00004000

LINK_STATS_PAYLOAD = bytes([80, 100, 8, 0, 0, 1, 60, 100, 8, 0])

NEUTRAL_FRAME = bytes.fromhex(
    "C81816E0031F2BC0C70AF0B1027CE0031FF8C0073EF0810F7C7D"
)
AILERON_POS_FRAME = bytes.fromhex(
    "C8181613071F2BC0C70AF0B1027CE0031FF8C0073EF0810F7CC7"
)
THROTTLE_HIGH_FRAME = bytes.fromhex(
    "C81816E003DFC4C1C70AF0B1027CE0031FF8C0073EF0810F7C2D"
)
LINK_STATS_FRAME = bytes.fromhex("C80C145064080000013C64080023")


def msp_v1_request(cmd):
    body = bytes((0, cmd))
    return b"$M<" + body + bytes((body[0] ^ body[1],))


def msp_v1_reply(cmd, payload):
    body = bytes((len(payload), cmd)) + payload
    crc = 0
    for byte in body:
        crc ^= byte
    return b"$M>" + body + bytes((crc,))


class MspParser:
    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        self.buffer.extend(data)
        replies = []
        while True:
            start = self.buffer.find(b"$M")
            if start < 0:
                if self.buffer and self.buffer[-1] == ord("$"):
                    del self.buffer[:-1]
                else:
                    self.buffer.clear()
                break
            if start:
                del self.buffer[:start]
            if len(self.buffer) < 5:
                break
            direction = self.buffer[2]
            if direction != ord(">"):
                del self.buffer[0]
                continue
            size = self.buffer[3]
            cmd = self.buffer[4]
            total = 5 + size + 1
            if len(self.buffer) < total:
                break
            payload = bytes(self.buffer[5:5 + size])
            crc = 0
            for byte in bytes((size, cmd)) + payload:
                crc ^= byte
            if crc != self.buffer[total - 1]:
                del self.buffer[0]
                continue
            del self.buffer[:total]
            replies.append((cmd, payload))
        return replies


def close_serial(ser):
    for action in (ser.reset_output_buffer, ser.reset_input_buffer, ser.close):
        try:
            action()
        except Exception:
            pass


class MspClient:
    def __init__(self, port, baud, timeout_s):
        import serial

        self.ser = serial.Serial(
            port, baud, bytesize=serial.EIGHTBITS, parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE, timeout=0, write_timeout=timeout_s,
        )
        try:
            self.ser.dtr = False
            self.ser.rts = False
        except (OSError, serial.SerialException):
            pass
        self.ser.reset_input_buffer()
        self.parser = MspParser()

    def close(self):
        close_serial(self.ser)

    def write_request(self, cmd):
        self.ser.write(msp_v1_request(cmd))

    def read_replies(self):
        data = self.ser.read(self.ser.in_waiting or 1)
        return self.parser.feed(data) if data else []


def build_snapshot(results):
    status = results.get(MSP_STATUS)
    rc = results.get(MSP_RC)
    servo = results.get(MSP_SERVO)
    if (status is None or len(status) < 10 or rc is None or len(rc) < 32
            or servo is None):
        return None
    flags = int.from_bytes(status[6:10], "little")
    channels = list(struct.unpack_from("<16H", rc, 0))
    rssi = rc[32] if len(rc) >= 33 else 0
    pulses = list(struct.unpack_from("<%dH" % (len(servo) // 2), servo, 0))
    return {"flags": flags, "rc": channels, "rssi": rssi, "servo": pulses}


class MspObserver:
    def __init__(self, client, interval_s, timeout_s):
        self.client = client
        self.interval_s = interval_s
        self.timeout_s = timeout_s
        self.order = (MSP_STATUS, MSP_RC, MSP_SERVO)
        self.idle = True
        self.next_cycle = time.monotonic()
        self.index = 0
        self.results = {}
        self.pending = None
        self.deadline = 0.0
        self.consecutive_failures = 0
        self.timeouts = 0

    def poll(self, now):
        for cmd, payload in self.client.read_replies():
            if self.pending is not None and cmd == self.pending:
                self.results[cmd] = payload
                self.pending = None
                break

        if self.pending is not None and now >= self.deadline:
            self.results[self.pending] = None
            self.pending = None
            self.timeouts += 1

        if self.idle:
            if now < self.next_cycle:
                return None
            self.idle = False
            self.index = 0
            self.results = {}

        if self.pending is None:
            if self.index < len(self.order):
                cmd = self.order[self.index]
                self.index += 1
                try:
                    self.client.write_request(cmd)
                    self.pending = cmd
                    self.deadline = now + self.timeout_s
                except Exception:
                    self.results[cmd] = None
                return None
            snapshot = build_snapshot(self.results)
            self.idle = True
            self.next_cycle = now + self.interval_s
            if snapshot is None:
                self.consecutive_failures += 1
            else:
                self.consecutive_failures = 0
            return snapshot
        return None


def mode_name(flags):
    if flags & MSP_FLAG_NAV_RTH:
        return "NAV"
    if flags & MSP_FLAG_ANGLE:
        return "STAB"
    return "MANUAL"


def format_human(elapsed, snapshot):
    rc = ",".join(str(value) for value in snapshot["rc"]) or "?"
    servo = ",".join(str(value) for value in snapshot["servo"]) or "?"
    armed = 1 if snapshot["flags"] & MSP_FLAG_ARM else 0
    return (
        f"[{elapsed:9.3f}] ARM={armed} mode={mode_name(snapshot['flags'])} "
        f"RC1..16={rc} SERVO={servo}"
    )


def format_csv(elapsed, snapshot):
    rc = ",".join(str(value) for value in snapshot["rc"])
    servo = ",".join(str(value) for value in snapshot["servo"])
    armed = 1 if snapshot["flags"] & MSP_FLAG_ARM else 0
    return f"{elapsed:.3f},{armed},{mode_name(snapshot['flags'])},{rc},{snapshot['rssi']},{servo}"


def csv_header():
    rc = ",".join(f"rc{i}" for i in range(1, 17))
    return f"t_s,arm,mode,{rc},rssi,servo1,servo2,servo3,servo4,servo5"


def open_serial(port, baud):
    import serial

    ser = serial.Serial(
        port, baud, bytesize=serial.EIGHTBITS, parity=serial.PARITY_NONE,
        stopbits=serial.STOPBITS_ONE, timeout=0, write_timeout=0.2,
    )
    try:
        ser.dtr = False
        ser.rts = False
    except (OSError, serial.SerialException):
        pass
    ser.reset_input_buffer()
    return ser


def _check(condition, message, counter):
    if not condition:
        raise AssertionError(message)
    return counter + 1


def self_test():
    checks = 0

    neutral = channels_to_raw(profile_channels("neutral"))
    frame = build_rc_channels(neutral)
    checks = _check(frame == NEUTRAL_FRAME, "neutral 0x16 frame vector", checks)
    checks = _check(len(frame) == 26, "0x16 frame length is 26", checks)
    checks = _check(frame[0] == ADDRESS_FLIGHT_CONTROLLER, "0x16 address", checks)
    checks = _check(frame[1] == 24, "0x16 length field is 24", checks)
    checks = _check(frame[2] == TYPE_RC_CHANNELS, "0x16 frame type", checks)
    checks = _check(crc8(frame[2:-1]) == frame[-1], "0x16 CRC covers type+payload", checks)

    aileron = build_rc_channels(channels_to_raw(profile_channels("aileron-pos")))
    checks = _check(aileron == AILERON_POS_FRAME, "aileron +100% frame vector", checks)
    throttle = build_rc_channels(channels_to_raw(profile_channels("throttle-high")))
    checks = _check(throttle == THROTTLE_HIGH_FRAME, "throttle high frame vector", checks)

    parsed = unpack_channels(frame[3:-1])
    checks = _check(parsed == neutral, "0x16 channel round trip", checks)
    checks = _check(parsed[0] == 992, "neutral channel 1 raw is 992", checks)

    link_stats = build_frame(
        ADDRESS_FLIGHT_CONTROLLER, TYPE_LINK_STATISTICS, LINK_STATS_PAYLOAD
    )
    checks = _check(link_stats == LINK_STATS_FRAME, "0x14 link statistics vector", checks)

    for us, raw in ((1000, 172), (1300, 664), (1500, 992), (1700, 1319),
                    (1800, 1483), (2000, 1811)):
        checks = _check(us_to_raw(us) == raw, f"us_to_raw({us})", checks)
        checks = _check(raw_to_us(raw) == us, f"raw_to_us({raw})", checks)

    corrupt = bytearray(frame)
    corrupt[-1] ^= 0xFF
    checks = _check(corrupt[-1] != crc8(bytes(corrupt[2:-1])), "CRC rejects corruption", checks)

    rc_payload = struct.pack("<16H", *range(1000, 1016)) + bytes((77,))
    replies = MspParser().feed(msp_v1_reply(MSP_RC, rc_payload))
    checks = _check(replies == [(MSP_RC, rc_payload)], "MSPv1 reply round trip", checks)
    status = struct.pack("<HHHIB", 2000, 0, 0, MSP_FLAG_ARM, 0)
    replies = MspParser().feed(msp_v1_reply(MSP_STATUS, status))
    checks = _check(replies[0][1] == status, "MSP_STATUS reply round trip", checks)
    checks = _check(
        msp_v1_request(MSP_RC) == bytes.fromhex("244d3c006969"),
        "MSP_RC request vector",
        checks,
    )

    print(f"crsf_inject self-test: ok ({checks} checks)")
    return 0


def build_argument_parser():
    parser = argparse.ArgumentParser(
        description="Inject CRSF RC frames and observe MSP_RC/MSP_SERVO.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""\
examples:
  %(prog)s --self-test
      verify frame bytes, CRC, channel mapping and MSP parsing, no hardware
  %(prog)s --list-profiles
  %(prog)s --port /dev/ttyUSB0 --msp-port /dev/ttyACM0
      neutral profile at 50 Hz, MSP snapshot at 10 Hz, Ctrl-C to failsafe
  %(prog)s --port /dev/ttyUSB0 --msp-port /dev/ttyACM0 \\
      --sequence neutral,aileron-pos,aileron-neg,neutral --step-seconds 2
  %(prog)s --port /dev/ttyUSB0 --profile armed --set 3=1800 --duration 5
  %(prog)s --msp-port /dev/ttyACM0 --no-send --duration 5 --csv
      observe the FC without transmitting (link must be up for RC values)

profiles:
  """ + ", ".join(PROFILE_NAMES) + """

channel map (FC_C6_GY87): 1 roll, 2 pitch, 3 throttle, 4 yaw, 5 ARM,
  6 aux/PWM4, 7 mode switch (MANUAL < 1300 <= STAB < 1700 <= NAV)

exit codes:
  0  completed (or self-test passed)
  1  self-test failed
  2  serial port or argument failure
""",
    )
    parser.add_argument("--self-test", action="store_true",
                        help="run byte/CRC/MSP checks without hardware")
    parser.add_argument("--list-profiles", action="store_true",
                        help="print the profile names and exit")
    parser.add_argument("--port", help="CRSF adapter port, e.g. /dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=DEFAULT_CRSF_BAUD,
                        help="CRSF baud rate (default: %(default)s)")
    parser.add_argument("--profile", help="channel profile (default: neutral)")
    parser.add_argument("--set", action="append", metavar="CHANNEL=US",
                        help="override one channel in microseconds (repeatable)")
    parser.add_argument("--sequence", help="comma-separated profiles to cycle")
    parser.add_argument("--step-seconds", type=float, default=2.0,
                        help="dwell per sequence profile (default: %(default)s)")
    parser.add_argument("--rate-hz", type=float, default=50.0,
                        help="0x16 frame rate (default: %(default)s)")
    parser.add_argument("--duration", type=float, default=0.0,
                        help="stop sending after N seconds; 0 = until Ctrl-C")
    parser.add_argument("--link-stats", action="store_true",
                        help="also send 0x14 link statistics frames")
    parser.add_argument("--link-stats-ms", type=int, default=500,
                        help="0x14 interval (default: %(default)s)")
    parser.add_argument("--msp-port", help="FC console port for MSP, e.g. /dev/ttyACM0")
    parser.add_argument("--msp-baud", type=int, default=DEFAULT_MSP_BAUD,
                        help="MSP console baud (default: %(default)s; USB ignores it)")
    parser.add_argument("--msp-interval-ms", type=int, default=100,
                        help="MSP snapshot interval (default: %(default)s)")
    parser.add_argument("--msp-timeout-ms", type=int, default=150,
                        help="per-command MSP reply timeout (default: %(default)s)")
    parser.add_argument("--hold-after-ms", type=int, default=1500,
                        help="MSP observation window after frames stop (default: %(default)s)")
    parser.add_argument("--no-send", action="store_true",
                        help="do not transmit CRSF frames (MSP observer only)")
    parser.add_argument("--csv", action="store_true", help="print CSV snapshot rows")
    return parser


def run(args):
    overrides = parse_overrides(args.set)
    if args.sequence:
        if args.profile:
            print("--profile and --sequence are mutually exclusive", file=sys.stderr)
            return 2
        names = [name.strip() for name in args.sequence.split(",") if name.strip()]
    else:
        names = [args.profile or "neutral"]
    for name in names:
        if name not in PROFILE_NAMES:
            print(f"unknown profile {name!r}; known: {', '.join(PROFILE_NAMES)}",
                  file=sys.stderr)
            return 2
    if args.rate_hz <= 0:
        print("--rate-hz must be positive", file=sys.stderr)
        return 2
    if args.step_seconds <= 0:
        print("--step-seconds must be positive", file=sys.stderr)
        return 2
    if not args.no_send and not args.port:
        print("--port is required unless --no-send or --self-test is used",
              file=sys.stderr)
        return 2

    injector = None
    msp = None
    try:
        if not args.no_send:
            injector = open_serial(args.port, args.baud)
        if args.msp_port:
            try:
                msp = MspClient(args.msp_port, args.msp_baud,
                                args.msp_timeout_ms / 1000.0)
            except Exception as exc:
                print(f"open MSP port {args.msp_port} failed: {exc}", file=sys.stderr)
                return 2
    except Exception as exc:
        print(f"open {args.port} failed: {exc}", file=sys.stderr)
        if injector is not None:
            close_serial(injector)
        return 2

    print(
        f"crsf_inject: port={args.port or '-'} baud={args.baud} "
        f"rate={args.rate_hz:g}Hz sequence={','.join(names)} "
        f"msp_port={args.msp_port or '-'}",
        file=sys.stderr,
    )
    if msp:
        print("if MSP does not answer, confirm the FC firmware is flashed and no "
              "other program holds the console", file=sys.stderr)

    observer = None
    if msp is not None:
        observer = MspObserver(msp, args.msp_interval_ms / 1000.0,
                               args.msp_timeout_ms / 1000.0)

    start = time.monotonic()
    next_send = start
    next_stats = start
    rc_sent = 0
    stats_sent = 0
    snapshots = 0
    csv_started = False
    sending = not args.no_send
    stop_reason = None
    stop_time = None
    running = True

    def stop_sending(reason):
        nonlocal sending, stop_reason, stop_time
        if not sending:
            return
        sending = False
        stop_reason = reason
        stop_time = time.monotonic()
        print(
            f"\n[{stop_time - start:9.3f}] stopped sending ({reason}); "
            "failsafe expected within 100 ms"
            + (f", observing MSP for {args.hold_after_ms} ms"
               if observer is not None else ""),
            file=sys.stderr,
            flush=True,
        )

    try:
        while running:
            try:
                now = time.monotonic()

                if sending and injector is not None:
                    if args.duration and now - start >= args.duration:
                        stop_sending(f"duration {args.duration:g} s")
                    else:
                        if now >= next_send:
                            if args.sequence:
                                index = int((now - start) / args.step_seconds) % len(names)
                            else:
                                index = 0
                            channels = channels_to_raw(
                                profile_channels(names[index], overrides)
                            )
                            try:
                                injector.write(build_rc_channels(channels))
                            except Exception as exc:
                                print(f"\n[{now - start:9.3f}] CRSF write failed: {exc}",
                                      file=sys.stderr, flush=True)
                                stop_sending("write failure")
                            else:
                                rc_sent += 1
                            next_send += 1.0 / args.rate_hz
                            if next_send < now:
                                next_send = now + 1.0 / args.rate_hz
                        if sending and args.link_stats and now >= next_stats:
                            try:
                                injector.write(build_frame(
                                    ADDRESS_FLIGHT_CONTROLLER,
                                    TYPE_LINK_STATISTICS,
                                    LINK_STATS_PAYLOAD,
                                ))
                            except Exception as exc:
                                print(f"\n[{now - start:9.3f}] link-stats write failed: {exc}",
                                      file=sys.stderr, flush=True)
                                stop_sending("write failure")
                            else:
                                stats_sent += 1
                            next_stats = now + args.link_stats_ms / 1000.0

                if observer is not None:
                    snapshot = observer.poll(now)
                    if observer.consecutive_failures >= 3:
                        print(
                            f"\n[{now - start:9.3f}] MSP did not answer; "
                            "stopping the observer (frame injection continues)",
                            file=sys.stderr,
                            flush=True,
                        )
                        observer = None
                    elif snapshot is not None:
                        snapshots += 1
                        elapsed = now - start
                        if args.csv:
                            if not csv_started:
                                print(csv_header(), flush=True)
                                csv_started = True
                            print(format_csv(elapsed, snapshot), flush=True)
                        else:
                            print(format_human(elapsed, snapshot), flush=True)

                if not sending:
                    if args.no_send:
                        if args.duration and now - start >= args.duration:
                            stop_reason = f"duration {args.duration:g} s"
                            running = False
                    elif stop_time is not None:
                        if observer is not None:
                            if now - stop_time >= args.hold_after_ms / 1000.0:
                                running = False
                        else:
                            running = False

                time.sleep(0.001)
            except KeyboardInterrupt:
                if sending:
                    stop_sending("Ctrl-C")
                elif stop_reason is None:
                    stop_reason = "Ctrl-C"
                    running = False
                else:
                    print("\nsecond interrupt, exiting", file=sys.stderr, flush=True)
                    running = False
    finally:
        if injector is not None:
            close_serial(injector)
        if msp is not None:
            msp.close()

    print(
        f"stats: rc_frames={rc_sent} link_stats={stats_sent} "
        f"msp_snapshots={snapshots} stop={stop_reason or 'none'}",
        file=sys.stderr,
    )
    return 0


def main():
    args = build_argument_parser().parse_args()
    if args.self_test:
        try:
            return self_test()
        except AssertionError as exc:
            print(f"crsf_inject self-test: FAIL: {exc}", file=sys.stderr)
            return 1
    if args.list_profiles:
        for name in PROFILE_NAMES:
            print(name)
        return 0
    return run(args)


if __name__ == "__main__":
    sys.exit(main())
