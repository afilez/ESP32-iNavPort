"""iBUS master state machine: scan the bus and poll measurements."""

from dataclasses import dataclass
import time

import serial

from ibus_protocol import (
    CMD_DISCOVER,
    CMD_MEASUREMENT,
    CMD_SENSOR_TYPE,
    DISCOVER_LEN,
    TYPE_LEN,
    Frame,
    FrameParser,
    build_request,
)


@dataclass
class Stats:
    sent: int = 0
    received: int = 0
    timeouts: int = 0
    unsolicited: int = 0
    invalid: int = 0


class IbusMaster:
    def __init__(self, port: str, baud: int = 115200, timeout_ms: int = 30) -> None:
        self.ser = serial.Serial(port, baud, timeout=0)
        try:
            self.ser.dtr = False
            self.ser.rts = False
        except (OSError, serial.SerialException):
            pass
        self.timeout_ms = timeout_ms
        self.parser = FrameParser()
        self.stats = Stats()
        self.ser.reset_input_buffer()

    def close(self) -> None:
        self.ser.close()

    def _wait_for(self, predicate) -> Frame | None:
        deadline = time.monotonic() + self.timeout_ms / 1000.0
        while True:
            chunk = self.ser.read(self.ser.in_waiting or 1)
            if chunk:
                for frame in self.parser.feed(chunk):
                    if predicate(frame):
                        self.stats.received += 1
                        return frame
                    self.stats.unsolicited += 1
            elif time.monotonic() >= deadline:
                self.stats.timeouts += 1
                return None
            else:
                time.sleep(0.001)

    def _request(self, address: int, command: int, predicate) -> Frame | None:
        self.ser.write(build_request(address, command))
        self.stats.sent += 1
        return self._wait_for(predicate)

    def discover(self, address: int) -> Frame | None:
        return self._request(
            address,
            CMD_DISCOVER,
            lambda f: f.command == CMD_DISCOVER
            and f.address == address
            and f.length == DISCOVER_LEN,
        )

    def sensor_type(self, address: int) -> Frame | None:
        return self._request(
            address,
            CMD_SENSOR_TYPE,
            lambda f: f.command == CMD_SENSOR_TYPE
            and f.address == address
            and f.length == TYPE_LEN,
        )

    def measure(self, address: int) -> Frame | None:
        return self._request(
            address,
            CMD_MEASUREMENT,
            lambda f: f.command == CMD_MEASUREMENT
            and f.address == address
            and f.length >= 6,
        )

    def scan(self, addresses, stop_on_miss: bool = False) -> dict:
        found = {}
        for address in addresses:
            if self.discover(address) is None:
                if stop_on_miss:
                    break
                continue
            type_frame = self.sensor_type(address)
            if type_frame is None:
                found[address] = (None, None)
            else:
                found[address] = (type_frame.payload[0], type_frame.payload[1])
        self.stats.invalid = self.parser.invalid
        return found
