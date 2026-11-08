#!/usr/bin/env python3
"""UDP <-> serial bridge.

Bytes received on the serial port are sent to the last UDP peer that talked to
us (or to --peer), and UDP datagrams are written to the serial port unchanged.
This is a transport only: it does not translate protocol.  X-Plane's HIL uses
RREF/DREF, not MSP, so a translation layer is still required before the flight
controller can consume it.
"""
import argparse
import select
import socket
import sys
import time

import serial


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--device", required=True)
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--udp-port", type=int, default=5670)
    ap.add_argument("--peer", default=None, help="ip:port, learned when omitted")
    ap.add_argument("--log", default=None)
    args = ap.parse_args(argv)

    ser = serial.Serial(args.device, args.baud, timeout=0, dsrdtr=False,
                        rtscts=False)
    # HDLC device: DTR asserted is the host-ready signal for a USB-Serial/JTAG
    # CDC port; RTS stays low so opening never drives the reset sequence.
    ser.dtr = True
    ser.rts = False
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", args.udp_port))
    sock.setblocking(False)

    peer = None
    if args.peer:
        host, port = args.peer.rsplit(":", 1)
        peer = (host, int(port))

    log = open(args.log, "a", buffering=1) if args.log else None

    def note(text):
        line = time.strftime("%Y-%m-%d %H:%M:%S ") + text
        print(line)
        if log:
            log.write(line + "\n")

    note("udp bridge: %s @%d <-> udp :%d%s"
         % (args.device, args.baud, args.udp_port,
            " peer %s:%d" % peer if peer else " (peer learned)"))

    while True:
        readable, _, _ = select.select([ser, sock], [], [], 0.5)
        for src in readable:
            if src is ser:
                data = ser.read(4096)
                if data and peer:
                    sock.sendto(data, peer)
                elif data:
                    note("serial bytes with no UDP peer yet (%d B)" % len(data))
            else:
                try:
                    data, addr = sock.recvfrom(4096)
                except BlockingIOError:
                    continue
                if peer is None or addr != peer:
                    peer = addr
                    note("udp peer -> %s:%d" % addr)
                ser.write(data)


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
