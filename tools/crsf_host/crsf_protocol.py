"""CRSF framing for the host tool.

Frame layout: address, length, type, payload, CRC.
Length counts type + payload + CRC; CRC8/DVB-S2 covers type + payload.
"""

import struct
from dataclasses import dataclass
from typing import Iterable, List

ADDRESS_FLIGHT_CONTROLLER = 0xC8
FRAME_SIZE_MAX = 64
PAYLOAD_SIZE_MAX = FRAME_SIZE_MAX - 4
CHANNEL_COUNT = 16
CHANNEL_MIN = 172
CHANNEL_MAX = 1811
CHANNEL_CENTER = 992

TYPE_AIRSPEED = 0x0A
TYPE_GPS = 0x02
TYPE_ATTITUDE = 0x1E
TYPE_RPM = 0x0C
TYPE_TEMPERATURE = 0x0D
TYPE_LINK_STATISTICS = 0x14
TYPE_RC_CHANNELS = 0x16
TYPE_DEVICE_PING = 0x28
TYPE_DEVICE_INFO = 0x29


def crc8(data: bytes) -> int:
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0xD5) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def build_frame(address: int, frame_type: int, payload: bytes) -> bytes:
    if len(payload) > PAYLOAD_SIZE_MAX:
        raise ValueError("payload too large")
    body = bytes([frame_type]) + payload
    return bytes([address, len(body) + 1]) + body + bytes([crc8(body)])


def pack_channels(channels: Iterable[int]) -> bytes:
    values = list(channels)[:CHANNEL_COUNT]
    values += [CHANNEL_CENTER] * (CHANNEL_COUNT - len(values))
    acc = 0
    bits = 0
    out = bytearray()
    for value in values:
        value = max(CHANNEL_MIN, min(CHANNEL_MAX, int(value)))
        acc |= value << bits
        bits += 11
        while bits >= 8:
            out.append(acc & 0xFF)
            acc >>= 8
            bits -= 8
    if bits:
        out.append(acc & 0xFF)
    if len(out) != 22:
        raise ValueError("channel payload must be 22 bytes")
    return bytes(out)


def build_rc_channels(channels: Iterable[int] | None = None) -> bytes:
    if channels is None:
        channels = [CHANNEL_CENTER] * CHANNEL_COUNT
    return build_frame(ADDRESS_FLIGHT_CONTROLLER, TYPE_RC_CHANNELS, pack_channels(channels))


def unpack_channels(payload: bytes) -> List[int]:
    acc = 0
    bits = 0
    channels = []
    for byte in payload[:22]:
        acc |= byte << bits
        bits += 8
        while bits >= 11 and len(channels) < CHANNEL_COUNT:
            channels.append(acc & 0x7FF)
            acc >>= 11
            bits -= 11
    return channels


def decode_airspeed(payload: bytes) -> float:
    if len(payload) < 2:
        raise ValueError("airspeed payload must be 2 bytes")
    return int.from_bytes(payload[:2], "big") / 10.0


def build_airspeed(kmh: float) -> bytes:
    value = max(0, min(0xFFFF, int(round(kmh * 10))))
    return build_frame(ADDRESS_FLIGHT_CONTROLLER, TYPE_AIRSPEED, value.to_bytes(2, "big"))


def decode_attitude(payload: bytes) -> tuple[float, float, float]:
    if len(payload) < 6:
        raise ValueError("attitude payload must be 6 bytes")
    pitch, roll, yaw = struct.unpack(">hhh", payload[:6])
    return (roll / 10000.0, pitch / 10000.0, yaw / 10000.0)


def decode_position(payload: bytes) -> dict:
    if len(payload) < 15:
        raise ValueError("position payload must be 15 bytes")
    lat_e7, lon_e7, speed, course, altitude, satellites = struct.unpack(
        ">iiHHHB", payload[:15]
    )
    return {
        "lat": lat_e7 / 1e7,
        "lon": lon_e7 / 1e7,
        "altitude_m": altitude - 1000,
        "speed_kmh": speed / 10.0,
        "course_deg": course / 100.0,
        "satellites": satellites,
    }


@dataclass
class Frame:
    address: int
    length: int
    frame_type: int
    payload: bytes
    raw: bytes


class FrameParser:
    def __init__(self) -> None:
        self.buffer = bytearray()
        self.invalid = 0
        self.crc_errors = 0

    def feed(self, data: bytes) -> List[Frame]:
        self.buffer.extend(data)
        frames = []
        while len(self.buffer) >= 2:
            if self.buffer[0] != ADDRESS_FLIGHT_CONTROLLER:
                del self.buffer[0]
                self.invalid += 1
                continue
            length = self.buffer[1]
            if length < 2 or length > FRAME_SIZE_MAX - 2:
                del self.buffer[0]
                self.invalid += 1
                continue
            total = length + 2
            if len(self.buffer) < total:
                break
            raw = bytes(self.buffer[:total])
            del self.buffer[:total]
            body = raw[2:-1]
            if crc8(body) != raw[-1]:
                self.crc_errors += 1
                continue
            frames.append(Frame(raw[0], raw[1], raw[2], raw[3:-1], raw))
        return frames
