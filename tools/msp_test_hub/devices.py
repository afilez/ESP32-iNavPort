#!/usr/bin/env python3
"""Serial port wrapper — read/write in background thread.
Simple blocking API: open(port, baud), read(), write(bytes)."""

import serial
import threading
import time

class SerialDevice:
    def __init__(self):
        self._port = None
        self._buf = bytearray()
        self._lock = threading.Lock()
        self._running = False
        self._read_thread = None

    def open(self, port, baud):
        self._port = serial.Serial(port, baud, timeout=0)
        self._buf.clear()
        self._running = True
        self._read_thread = threading.Thread(target=self._read_loop, daemon=True)
        self._read_thread.start()

    def close(self):
        self._running = False
        if self._read_thread:
            self._read_thread.join(timeout=2)
        if self._port:
            self._port.close()
            self._port = None

    def write(self, data):
        if self._port:
            self._port.write(data)

    def read_all(self):
        with self._lock:
            data = bytes(self._buf)
            self._buf.clear()
            return data

    def peek(self):
        with self._lock:
            return bytes(self._buf)

    def _read_loop(self):
        while self._running and self._port:
            try:
                data = self._port.read(self._port.in_waiting or 256)
                if data:
                    with self._lock:
                        self._buf.extend(data)
            except serial.SerialException:
                self._running = False