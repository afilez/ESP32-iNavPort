"""CRSF host: act as a receiver and read airspeed telemetry from the bridge."""

from dataclasses import dataclass
from typing import List, Optional

import serial

from crsf_protocol import (
    CHANNEL_CENTER,
    Frame,
    FrameParser,
    build_rc_channels,
)


@dataclass
class Stats:
    rc_sent: int = 0
    frames: int = 0
    airspeed_frames: int = 0
    invalid: int = 0
    crc_errors: int = 0


class CrsfHost:
    def __init__(self, port: str, baud: int = 420000) -> None:
        self.ser = serial.Serial(port, baud, timeout=0)
        try:
            self.ser.dtr = False
            self.ser.rts = False
        except (OSError, serial.SerialException):
            pass
        self.parser = FrameParser()
        self.stats = Stats()
        self.ser.reset_input_buffer()

    def close(self) -> None:
        self.stats.invalid = self.parser.invalid
        self.stats.crc_errors = self.parser.crc_errors
        self.ser.close()

    def send_rc(self, channels: Optional[List[int]] = None) -> None:
        if channels is None:
            channels = [CHANNEL_CENTER] * 16
        self.ser.write(build_rc_channels(channels))
        self.stats.rc_sent += 1

    def poll(self) -> List[Frame]:
        data = self.ser.read(self.ser.in_waiting or 1)
        if not data:
            return []
        frames = self.parser.feed(data)
        self.stats.frames += len(frames)
        return frames

    def drain(self) -> None:
        self.ser.reset_input_buffer()
