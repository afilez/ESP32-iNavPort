#!/usr/bin/env python3
"""MSP / CLI probe for the sensor_converter FC bench board.

Why this file exists: the previous round rebuilt equivalent throwaway scripts
outside the tree on every turn, which left no artifact and made page-level conformance
unrepeatable. Keep it in the tree, extend it instead of rewriting it.

Board: /dev/ttyACM1 is the ESP32-C6FH4 running this firmware.
        /dev/ttyACM2 is an ESP32-S3 for a different project - never flash it.

Usage:
    python3 tools/msp_probe/msp_probe.py cli  <port> "status" "tasks"
    python3 tools/msp_probe/msp_probe.py msp  <port> 103 0x2030 48
    python3 tools/msp_probe/msp_probe.py mspset <port> 0x2061 "64 64 0a 0a 00 00" 0x2060
    python3 tools/msp_probe/msp_probe.py sweep <port>     # every read command

Framing (iNav MSP):
    v1 request  $M< len cmd payload xor
    v1 reply    $M> len cmd payload xor        error: $M!
    v2 request  $X< 0 cmd_lo cmd_hi len_lo len_hi payload crc8_dvb_s2
    v2 reply    $X> ... same shape             error: $X!
    v2 CRC is CRC-8/DVB-S2 (poly 0xD5, init 0), NOT CRC16.
    iNav answers in the request's version, except that payloads over 255 bytes
    must use a v2 frame (the firmware implements that switch).

CLI access needs one '#' byte before the first command.
"""

import re
import sys
import time

import serial

BAUD = 115200


def crc8_xor(data):
    c = 0
    for b in data:
        c ^= b
    return c


def crc8_dvb_s2(data):
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0xD5) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c


def frame_v1(cmd, payload=b""):
    body = bytes([len(payload) & 0xFF, cmd & 0xFF]) + payload
    return b"$M<" + body + bytes([crc8_xor(body)])


def frame_v2(cmd, payload=b""):
    body = bytes([0, cmd & 0xFF, (cmd >> 8) & 0xFF,
                  len(payload) & 0xFF, (len(payload) >> 8) & 0xFF]) + payload
    return b"$X<" + body + bytes([crc8_dvb_s2(body)])


def read_frame(port, timeout=2.0):
    """Return (kind, cmd, payload) or None. kind: 'v1' 'v2' 'err'."""
    deadline = time.time() + timeout
    buf = b""
    while time.time() < deadline:
        buf += port.read(8192)
        for header, kind in ((b"$M>", "v1"), (b"$X>", "v2"),
                             (b"$M!", "err"), (b"$X!", "err")):
            i = buf.find(header)
            if i < 0:
                continue
            b = buf[i + 3:]
            if base := (kind == "v1"):
                if len(b) < 2:
                    continue
                ln = b[0]
                if len(b) < 2 + ln + 1:
                    continue
                return kind, b[1], b[2:2 + ln]
            if len(b) < 5:
                continue
            ln = b[3] | (b[4] << 8)
            if len(b) < 5 + ln + 1:
                continue
            return kind, b[1] | (b[2] << 8), b[5:5 + ln]
    return None


def open_port(path, settle=1.2):
    p = serial.Serial()
    p.port = path
    p.baudrate = BAUD
    p.timeout = 0.1
    p.dtr = False
    p.rts = False
    p.open()
    time.sleep(settle)
    return p


def drain(port, seconds=0.5):
    end = time.time() + seconds
    out = b""
    while time.time() < end:
        out += port.read(8192)
    return out.decode("utf-8", "replace")


def cmd_cli(argv):
    port = open_port(argv[0])
    port.reset_input_buffer()
    port.write(b"#")
    time.sleep(0.5)
    print(drain(port, 0.5).strip())
    for command in argv[1:]:
        port.write((command + "\r\n").encode())
        time.sleep(0.15)
        print("=== " + command)
        print(drain(port, 1.5).rstrip())
    port.close()


def cmd_msp(argv):
    port = open_port(argv[0])
    for token in argv[1:]:
        cmd = int(token, 0)
        port.reset_input_buffer()
        port.write(b"$")
        time.sleep(0.02)
        port.write(frame_v1(cmd) if cmd < 256 else frame_v2(cmd))
        got = read_frame(port)
        if got is None:
            print("%-22s cmd=0x%04X -> NO REPLY" % (token, cmd))
            continue
        kind, rcmd, payload = got
        print("%-22s cmd=0x%04X kind=%s len=%d head=%s"
              % (token, rcmd, kind, len(payload), payload[:16].hex(" ")))
    port.close()


def cmd_mspset(argv):
    """mspset <port> <cmd> <hex payload> [<read cmd> ...]

    Sends one write and then reads the listed commands, so a round trip is one
    invocation.  The payload is hex bytes, e.g. "64 64 0a 0a 00 00".
    """
    port = open_port(argv[0])
    cmd = int(argv[1], 0)
    payload = bytes.fromhex(argv[2]) if len(argv) > 2 else b""
    port.reset_input_buffer()
    port.write(b"$")
    time.sleep(0.02)
    port.write(frame_v2(cmd, payload) if cmd >= 256 else frame_v1(cmd, payload))
    got = read_frame(port)
    if got is None:
        print("write 0x%04X -> NO REPLY" % cmd)
    else:
        kind, rcmd, data = got
        print("write 0x%04X kind=%s len=%d" % (rcmd, kind, len(data)))
    time.sleep(0.1)
    for token in argv[3:]:
        read = int(token, 0)
        port.reset_input_buffer()
        port.write(b"$")
        time.sleep(0.02)
        port.write(frame_v2(read) if read >= 256 else frame_v1(read))
        got = read_frame(port)
        if got is None:
            print("read  0x%04X -> NO REPLY" % read)
            continue
        kind, rcmd, data = got
        print("read  0x%04X kind=%s len=%d data=%s"
              % (rcmd, kind, len(data), data.hex(" ")))
    port.close()
    return 0


def cmd_mspq(argv):
    """mspq <port> <cmd> <hex payload>: one request WITH payload, print reply."""
    port = open_port(argv[0])
    cmd = int(argv[1], 0)
    payload = bytes.fromhex(argv[2]) if len(argv) > 2 else b""
    port.reset_input_buffer()
    port.write(b"$")
    time.sleep(0.02)
    port.write(frame_v2(cmd, payload) if cmd >= 256 else frame_v1(cmd, payload))
    got = read_frame(port)
    if got is None:
        print("0x%04X -> NO REPLY" % cmd)
    else:
        kind, rcmd, data = got
        print("0x%04X kind=%s len=%d data=%s"
              % (rcmd, kind, len(data), data.hex(" ")))
    port.close()
    return 0


def cmd_sweep(argv):
    src = open("main/protocol/msp/msp_fc.c").read()
    defs = {}
    for path in ("main/protocol/msp/msp_fc.h", "main/protocol/msp/msp_fc.c",
                 "main/protocol/msp/msp_protocol.h"):
        for line in open(path):
            m = re.match(r"#define\s+(MSP[\w0-9_]*)\s+([0-9xA-Fa-f]+)\b", line)
            if m:
                defs.setdefault(m.group(1), int(m.group(2), 0))
    rows = re.findall(
        r"\{(MSP[\w0-9_]*|0x[0-9A-Fa-f]+),\s*\"([^\"]+)\",\s*([^,]+),\s*"
        r"([^,]+),\s*([^,]+),\s*([^}]+)\}", src)
    port = open_port(argv[0])
    failures = 0
    for cmd_tok, name, size, _size_fn, fill, _req in rows:
        if fill.strip() == "NULL":
            continue
        cmd = defs.get(cmd_tok)
        if cmd is None:
            try:
                cmd = int(cmd_tok, 0)
            except ValueError:
                print("%-28s UNRESOLVED" % name)
                continue
        port.reset_input_buffer()
        port.write(b"$")
        time.sleep(0.02)
        port.write(frame_v1(cmd) if cmd < 256 else frame_v2(cmd))
        got = read_frame(port, 1.0)
        if got is None:
            print("%-28s 0x%04X NO REPLY" % (name, cmd))
            failures += 1
            continue
        kind, _rcmd, payload = got
        flag = ""
        if kind == "err":
            failures += 1
            flag = "  <-- error frame"
        print("%-28s 0x%04X %-4s len=%-4d declared=%s%s"
              % (name, cmd, kind, len(payload), size.strip(), flag))
    port.close()
    print("\nfailures: %d" % failures)
    return 1 if failures else 0


def main(argv):
    if len(argv) < 3 or argv[1] not in ("cli", "msp", "mspq", "mspset", "sweep"):
        print(__doc__)
        return 2
    return {"cli": cmd_cli, "msp": cmd_msp, "mspq": cmd_mspq,
            "mspset": cmd_mspset, "sweep": cmd_sweep}[argv[1]](argv[2:])


if __name__ == "__main__":
    sys.exit(main(sys.argv))
