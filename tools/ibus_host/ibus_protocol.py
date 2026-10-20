"""FlySky iBUS telemetry sensor-bus protocol, master side.

Wire format (115200 8N1, little endian), reverse-engineered by the Cleanflight
/ Betaflight projects and used by FlySky receivers and EdgeTX:

    master request, 4 bytes:
        [0x04, command|address, chk_lo, chk_hi]
        chk = 0xFFFF - (0x04 + command|address)

    sensor responses:
        discover    [0x04, 0x80|addr, chk_lo, chk_hi]          (echo)
        sensor type [0x06, 0x90|addr, type, size, chk_lo, chk_hi]
        measurement [len,  0xA0|addr, data..., chk_lo, chk_hi]

Address 0 is reserved for the receiver's internal voltage; the first sensor in
the chain answers address 1. Sensor type codes follow Betaflight
src/main/telemetry/ibus_shared.h and EdgeTX flysky_ibus.cpp.
"""

from dataclasses import dataclass

IBUS_BAUDRATE = 115200

CMD_DISCOVER = 0x80
CMD_SENSOR_TYPE = 0x90
CMD_MEASUREMENT = 0xA0

MAX_FRAME_LEN = 32
DISCOVER_LEN = 4
TYPE_LEN = 6


def checksum(data: bytes) -> int:
    return (0xFFFF - sum(data)) & 0xFFFF


def build_request(address: int, command: int) -> bytes:
    if not 0 <= address <= 0x0F:
        raise ValueError("iBUS address must be 0..15")
    body = bytes((0x04, command | address))
    chk = checksum(body)
    return body + bytes((chk & 0xFF, chk >> 8))


@dataclass(frozen=True)
class Frame:
    raw: bytes

    @property
    def length(self) -> int:
        return self.raw[0]

    @property
    def command(self) -> int:
        return self.raw[1] & 0xF0

    @property
    def address(self) -> int:
        return self.raw[1] & 0x0F

    @property
    def payload(self) -> bytes:
        return self.raw[2:-2]


class FrameParser:
    def __init__(self) -> None:
        self._buf = bytearray()
        self.invalid = 0

    def feed(self, data: bytes) -> list[Frame]:
        self._buf.extend(data)
        frames: list[Frame] = []
        while self._buf:
            length = self._buf[0]
            if length < 4 or length > MAX_FRAME_LEN:
                del self._buf[0]
                self.invalid += 1
                continue
            if len(self._buf) < length:
                break
            raw = bytes(self._buf[:length])
            rx_chk = raw[-2] | (raw[-1] << 8)
            if rx_chk == checksum(raw[:-2]):
                frames.append(Frame(raw))
                del self._buf[:length]
            else:
                del self._buf[0]
                self.invalid += 1
        return frames


def _u16(data: bytes) -> int:
    return data[0] | (data[1] << 8)


def _s16(data: bytes) -> int:
    value = _u16(data)
    return value - 0x10000 if value & 0x8000 else value


def _s32(data: bytes) -> int:
    value = int.from_bytes(data[:4], "little")
    return value - 0x100000000 if value & 0x80000000 else value


TYPE_NAMES = {
    0x00: "INTV",
    0x01: "TEM",
    0x02: "RPM_FLYSKY",
    0x03: "EXTV",
    0x04: "CELL",
    0x05: "BAT_CURR",
    0x06: "FUEL",
    0x07: "RPM",
    0x08: "CMP_HEAD",
    0x09: "CLIMB_RATE",
    0x0A: "COG",
    0x0B: "GPS_STATUS",
    0x0C: "ACC_X",
    0x0D: "ACC_Y",
    0x0E: "ACC_Z",
    0x0F: "ROLL",
    0x10: "PITCH",
    0x11: "YAW",
    0x12: "VERTICAL_SPEED",
    0x13: "GROUND_SPEED",
    0x14: "GPS_DIST",
    0x15: "ARMED",
    0x16: "FLIGHT_MODE",
    0x41: "PRES",
    0x7C: "ODO1",
    0x7D: "ODO2",
    0x7E: "SPE",
    0x80: "GPS_LAT",
    0x81: "GPS_LON",
    0x82: "GPS_ALT",
    0x83: "ALT",
    0x84: "ALT_MAX",
    0xF9: "ALT_FLYSKY",
    0xFD: "GPS_FULL",
    0xF0: "VOLT_FULL",
    0xEF: "ACC_FULL",
}


def type_name(type_id: int | None) -> str:
    if type_id is None:
        return "UNKNOWN"
    return TYPE_NAMES.get(type_id, f"0x{type_id:02X}")


def decode(type_id: int, payload: bytes) -> tuple[str, str, str]:
    """Return (name, value text, unit) for a measurement payload."""
    name = type_name(type_id)
    size = len(payload)

    if type_id == 0x01 and size >= 2:
        return name, f"{_u16(payload) / 10.0 - 40.0:.1f}", "C"
    if type_id in (0x00, 0x03, 0x04) and size >= 2:
        return name, f"{_u16(payload) / 100.0:.2f}", "V"
    if type_id == 0x05 and size >= 2:
        return name, f"{_u16(payload) / 100.0:.2f}", "A"
    if type_id == 0x08 and size >= 2:
        return name, f"{_u16(payload)}", "deg"
    if type_id in (0x09, 0x12) and size >= 2:
        return name, f"{_s16(payload) / 100.0:.2f}", "m/s"
    if type_id == 0x13 and size >= 2:
        return name, f"{_u16(payload) / 100.0:.2f}", "m/s"
    if type_id == 0x0A and size >= 2:
        return name, f"{_u16(payload) / 100.0:.2f}", "deg"
    if type_id in (0x0C, 0x0D, 0x0E) and size >= 2:
        return name, f"{_s16(payload) / 100.0:.2f}", "m/s2"
    if type_id in (0x0F, 0x10, 0x11) and size >= 2:
        return name, f"{_s16(payload) / 100.0:.2f}", "deg"
    if type_id == 0x14 and size >= 2:
        return name, f"{_u16(payload)}", "m"
    if type_id == 0x7E and size >= 2:
        return name, f"{_u16(payload)}", "km/h"
    if type_id in (0x80, 0x81) and size >= 4:
        return name, f"{_s32(payload) / 1e7:.7f}", "deg"
    if type_id in (0x82, 0x83, 0x84) and size >= 4:
        return name, f"{_s32(payload) / 100.0:.2f}", "m"
    if type_id == 0xF9 and size >= 2:
        return name, f"{_s16(payload)}", "m"
    if size >= 2:
        return name, f"0x{int.from_bytes(payload, 'little'):0{2 * size}X}", "raw"
    return name, payload.hex().upper(), "hex"
