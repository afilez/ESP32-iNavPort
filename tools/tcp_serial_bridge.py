#!/usr/bin/env python3
"""TCP <-> serial bridge that holds a single serial handle for its lifetime.

The ESP32-C6 in this repository exposes its console (CLI + MSP) on the
USB-Serial/JTAG CDC-ACM device /dev/ttyACM0.  Opening that device asserts and
then deasserts DTR/RTS, which the chip interprets as a reset request, so every
open costs one reboot.  A bridge that opens the port per TCP client therefore
turns each Configurator reconnect into a board reset (disconnect loop).  This
bridge opens the port exactly once, with DTR/RTS deasserted, and multiplexes
all TCP clients onto that handle.

Usage:
    python3 tools/tcp_serial_bridge.py
    python3 tools/tcp_serial_bridge.py --listen-port 3001 \
        --device /dev/ttyACM0 --baud 115200 --log /tmp/msp_bridge.log
"""

import argparse
import datetime
import signal
import socket
import sys
import threading
import time

import serial


class MspLogDecoder:
    """Reassemble MSP frames only for readable --verbose summaries."""

    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        self.buffer.extend(data)
        summaries = []
        while True:
            start = self.buffer.find(b'$')
            if start < 0:
                self.buffer.clear()
                break
            if start:
                del self.buffer[:start]
            if len(self.buffer) < 3:
                break
            if self.buffer[1:3] in (b'M<', b'M>'):
                if len(self.buffer) < 5:
                    break
                size = self.buffer[3]
                total = 6 + size
                if len(self.buffer) < total:
                    break
                summaries.append('msp v1 cmd=0x%02X len=%d dir=%s'
                                 % (self.buffer[4], size,
                                    'host' if self.buffer[2:3] == b'<' else 'fc'))
                del self.buffer[:total]
            elif self.buffer[1:2] == b'X' and self.buffer[2:3] in (b'<', b'>'):
                if len(self.buffer) < 8:
                    break
                cmd = self.buffer[4] | (self.buffer[5] << 8)
                size = self.buffer[6] | (self.buffer[7] << 8)
                total = 9 + size
                if len(self.buffer) < total:
                    break
                summaries.append('msp v2 cmd=0x%04X len=%d dir=%s'
                                 % (cmd, size,
                                    'host' if self.buffer[2:3] == b'<' else 'fc'))
                del self.buffer[:total]
            else:
                del self.buffer[0]
        return summaries


class Client:
    """One accepted TCP connection with its own send lock."""

    def __init__(self, conn, addr):
        self.conn = conn
        self.addr = addr
        self.lock = threading.Lock()
        self.closed = False

    def send(self, data):
        with self.lock:
            if self.closed:
                return False
            try:
                self.conn.sendall(data)
                return True
            except OSError:
                self.closed = True
                return False

    def close(self):
        with self.lock:
            if self.closed:
                return
            self.closed = True
            try:
                self.conn.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                self.conn.close()
            except OSError:
                pass


class Bridge:
    def __init__(self, args):
        self.args = args
        self.stop = threading.Event()
        self.write_lock = threading.Lock()
        self.clients_lock = threading.Lock()
        self.clients = []
        self.log_lock = threading.Lock()
        self.decoders = {'->': MspLogDecoder(), '<-': MspLogDecoder()}
        self.log = open(args.log, 'a', encoding='ascii', buffering=1)
        self.serial = None
        self.server = None
        self.threads = []
        self.client_seq = 0

    # -- logging ---------------------------------------------------------
    def log_frame(self, direction, data):
        stamp = datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]
        preview = ''.join(chr(byte) if 32 <= byte < 127 else '.'
                          for byte in data[:48])
        if len(data) > 48:
            preview += '...'
        line = ('%s %s %4dB %s |%s|\n'
                % (stamp, direction, len(data), data.hex(' '), preview))
        with self.log_lock:
            self.log.write(line)
            self.log.flush()
        if self.args.verbose:
            print(line, end='', flush=True)
            for summary in self.decoders[direction].feed(data):
                print('%s %s %s' % (stamp, direction, summary), flush=True)

    def log_event(self, message):
        print(message, flush=True)

    # -- client registry -------------------------------------------------
    def add_client(self, client):
        with self.clients_lock:
            self.clients.append(client)
            self.client_seq += 1
            count = len(self.clients)
            seq = self.client_seq
        self.log_event('client %d connected from %s:%d (%d attached)'
                       % (seq, client.addr[0], client.addr[1], count))

    def remove_client(self, client):
        client.close()
        with self.clients_lock:
            if client in self.clients:
                self.clients.remove(client)
            count = len(self.clients)
        self.log_event('client from %s:%d disconnected (%d attached)'
                       % (client.addr[0], client.addr[1], count))

    def snapshot_clients(self):
        with self.clients_lock:
            return list(self.clients)

    def close_all_clients(self):
        for client in self.snapshot_clients():
            self.remove_client(client)

    def broadcast(self, data):
        for client in self.snapshot_clients():
            if not client.send(data):
                self.remove_client(client)

    # -- serial ----------------------------------------------------------
    def open_serial(self):
        ser = serial.Serial(
            self.args.device,
            self.args.baud,
            timeout=0.1,
            dsrdtr=False,
            rtscts=False,
        )
        # pyserial already drops DTR/RTS when dsrdtr/rtscts are false; set them
        # explicitly so the state is obvious and does not depend on the driver
        # default.  It is set after open because the lines only exist then.
        # Pseudo-terminals reject the modem ioctls, so a virtual port must not
        # turn this into a startup failure.
        try:
            ser.dtr = False
        except OSError as exc:
            self.log_event('cannot deassert DTR on %s: %s' % (self.args.device, exc))
        try:
            ser.rts = False
        except OSError as exc:
            self.log_event('cannot deassert RTS on %s: %s' % (self.args.device, exc))
        self.log_event('serial %s opened once at %d baud (dtr=%s rts=%s)'
                       % (self.args.device, self.args.baud, ser.dtr, ser.rts))
        return ser

    def reader_loop(self):
        ser = self.serial
        if ser is None:
            return
        while not self.stop.is_set():
            try:
                waiting = ser.in_waiting
            except (OSError, serial.SerialException):
                waiting = 0
            try:
                data = ser.read(waiting or 1)
            except (OSError, serial.SerialException) as exc:
                # A read error must not kill the process: detach every client
                # (their sockets are bound to a dead handle) and retry slowly.
                self.log_event('serial read error: %s; closing clients' % exc)
                self.close_all_clients()
                if self.stop.wait(1.0):
                    break
                continue
            if data:
                self.log_frame('<-', data)
                self.broadcast(data)

    def client_loop(self, client):
        ser = self.serial
        if ser is None:
            self.remove_client(client)
            return
        client.conn.settimeout(0.5)
        try:
            while not self.stop.is_set():
                try:
                    data = client.conn.recv(4096)
                except socket.timeout:
                    continue
                except OSError:
                    break
                if not data:
                    break
                self.log_frame('->', data)
                try:
                    with self.write_lock:
                        ser.write(data)
                        ser.flush()
                except (OSError, serial.SerialException) as exc:
                    self.log_event('serial write error: %s' % exc)
                    break
        finally:
            self.remove_client(client)

    # -- lifecycle -------------------------------------------------------
    def run(self):
        self.serial = self.open_serial()

        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind((self.args.bind, self.args.listen_port))
        server.listen(8)
        server.settimeout(0.5)
        self.server = server
        self.log_event('listening on %s:%d -> %s %d baud, log %s'
                       % (self.args.bind, self.args.listen_port,
                          self.args.device, self.args.baud, self.args.log))

        reader = threading.Thread(target=self.reader_loop,
                                  name='serial-reader', daemon=True)
        reader.start()
        self.threads.append(reader)

        while not self.stop.is_set():
            try:
                conn, addr = server.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            client = Client(conn, addr)
            self.add_client(client)
            thread = threading.Thread(target=self.client_loop, args=(client,),
                                      name='client-%s' % (addr,), daemon=True)
            thread.start()
            self.threads.append(thread)

    def shutdown(self):
        self.stop.set()
        if self.server is not None:
            try:
                self.server.close()
            except OSError:
                pass
            self.server = None
        self.close_all_clients()
        for thread in self.threads:
            thread.join(timeout=2.0)
        if self.serial is not None:
            try:
                self.serial.close()
            except (OSError, serial.SerialException):
                pass
            self.serial = None
        self.log_event('shutdown complete')
        self.log.close()


def parse_args(argv):
    parser = argparse.ArgumentParser(
        description='Single-handle TCP <-> serial bridge for the ESP32-C6 '
                    'USB-Serial/JTAG console.')
    parser.add_argument('--listen-port', type=int, default=3001,
                        help='TCP port to listen on (default: 3001)')
    parser.add_argument('--bind', default='0.0.0.0',
                        help='listen address (default: 0.0.0.0)')
    parser.add_argument('--device', default='/dev/ttyACM0',
                        help='serial device (default: /dev/ttyACM0)')
    parser.add_argument('--baud', type=int, default=115200,
                        help='serial baud rate (default: 115200)')
    parser.add_argument('--log', default='/tmp/msp_bridge.log',
                        help='append-only hex log path '
                             '(default: /tmp/msp_bridge.log)')
    parser.add_argument('--verbose', action='store_true',
                        help='also print every serial/TCP frame to stdout')
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(sys.argv[1:] if argv is None else argv)
    bridge = Bridge(args)

    def on_signal(signum, _frame):
        bridge.log_event('signal %d received, shutting down' % signum)
        bridge.stop.set()

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    try:
        bridge.run()
    except serial.SerialException as exc:
        bridge.log_event('cannot open %s: %s' % (args.device, exc))
        return 1
    except OSError as exc:
        bridge.log_event('socket error: %s' % exc)
        return 1
    finally:
        bridge.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
