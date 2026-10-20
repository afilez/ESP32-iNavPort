#!/usr/bin/env python3
"""
Protocol frame encoding/decoding for MSP, CRSF, IBUS.
Mirror of embedded device code for bidirectional testing.
"""

import struct
from typing import List, Dict, Any, Optional


# ============================================================
# MSP Protocol (v1 + v2 native, v2-over-v1)
# ============================================================

MSP2_SENSOR_BAROMETER = 0x1F05
MSP2_SENSOR_AIRSPEED = 0x1F06  # v2 cmd 0x06, ext 0x1F

MSP_V2_START = 0x24            # '$'
MSP_V2_ID = 0x58               # 'X'
MSP_DIR_TO_DEVICE = 0x3C       # '<'
MSP_DIR_FROM_DEVICE = 0x3E     # '>'
MSP_V2_MAX_PAYLOAD = 64


def msp_v2_frame_length(data) -> int:
    """Length of the MSPv2 native frame at the start of `data`.

    Returns 0 when the frame is still incomplete, -1 when no frame starts here.
    """
    avail = len(data)
    if avail < 1:
        return 0
    if data[0] != MSP_V2_START:
        return -1
    if avail < 3:
        return 0
    if data[1] != MSP_V2_ID or data[2] not in (MSP_DIR_TO_DEVICE, MSP_DIR_FROM_DEVICE):
        return -1
    if avail < 8:
        return 0
    payload_size = data[6] | (data[7] << 8)
    if payload_size > MSP_V2_MAX_PAYLOAD:
        return -1
    total = 8 + payload_size + 1
    return total if avail >= total else 0


def msp_v2_drain(data) -> list:
    """Split a byte buffer into complete MSPv2 frames, dropping noise bytes.

    `data` is modified in place; the incomplete tail (if any) is kept.
    """
    frames = []
    while data:
        length = msp_v2_frame_length(data)
        if length == 0:
            break
        if length < 0:
            del data[0]
            continue
        frames.append(bytes(data[:length]))
        del data[:length]
    return frames


def msp_crc8_dvbs2(crc: int, data: bytes) -> int:
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 0x80:
                crc = (crc << 1) ^ 0xD5
            else:
                crc <<= 1
    return crc & 0xFF


def msp_crc8_xor(data: bytes) -> int:
    crc = 0
    for b in data:
        crc ^= b
    return crc


def msp_build_v1_request(cmd: int) -> bytes:
    low = cmd & 0xFF
    high = (cmd >> 8) & 0xFF
    header = struct.pack('BB', 2, cmd)
    crc = msp_crc8_xor(bytes([low, high]))
    return b'$M<' + header + struct.pack('BB', low, high) + bytes([crc])


def msp_build_v2_response_airspeed(diff_pressure: int, temp: int) -> bytes:
    """Build MSPv2 native response for airspeed CMD=0x061F."""
    payload = struct.pack('<ii', diff_pressure, temp)  # 8 bytes
    flags = 0
    hdr = bytes([
        flags,
        MSP2_SENSOR_AIRSPEED & 0xFF, (MSP2_SENSOR_AIRSPEED >> 8) & 0xFF,
        len(payload) & 0xFF, (len(payload) >> 8) & 0xFF,
    ])
    crc = msp_crc8_dvbs2(0, hdr + payload)
    return bytes([MSP_V2_START, MSP_V2_ID, MSP_DIR_FROM_DEVICE]) + hdr + payload + bytes([crc])


def msp_decode_v1_response(data: bytes) -> Optional[Dict[str, Any]]:
    if len(data) < 6 or not data.startswith(b'$M<'):
        return None

    cmd_low, cmd_high = data[4], data[5]
    payload_size = max(0, len(data) - 6)
    payload = data[6:6 + payload_size]

    received_crc = data[-1]
    actual_crc = msp_crc8_xor(data[3:-1])
    crc_ok = received_crc == actual_crc

    result = {
        'protocol': 'msp',
        'v': 1,
        'cmd': cmd_low | (cmd_high << 8),
        'payload_size': payload_size,
        'payload': payload,
        'crc_ok': crc_ok,
        'raw': data,
    }

    if cmd_low | (cmd_high << 8) == MSP2_SENSOR_AIRSPEED:
        if len(payload) >= 8:
            dp, temp = struct.unpack('<ii', payload[:8])
            result['diff_pressure_pa'] = dp
            result['temperature_k'] = temp
            result['airspeed_kmh'] = _calc_airspeed(dp)
            result['airspeed_mps'] = result['airspeed_kmh'] / 3.6

    return result


def msp_decode_v2_response(data: bytes) -> Optional[Dict[str, Any]]:
    if len(data) < 9 or data[0] != MSP_V2_START or data[1] != MSP_V2_ID:
        return None

    direction = data[2]
    if direction not in (MSP_DIR_TO_DEVICE, MSP_DIR_FROM_DEVICE):
        return None

    flags = data[3]
    cmd = data[4] | (data[5] << 8)
    payload_size = data[6] | (data[7] << 8)
    if 9 + payload_size > len(data):
        return None
    payload = data[8:8 + payload_size]

    crc_ok = data[8 + payload_size] == msp_crc8_dvbs2(0, data[3:8 + payload_size])

    result = {
        'protocol': 'msp',
        'v': 2,
        'direction': '<' if direction == MSP_DIR_TO_DEVICE else '>',
        'flags': flags,
        'cmd': cmd,
        'payload_size': payload_size,
        'payload': payload,
        'crc_ok': crc_ok,
        'raw': data[:9 + payload_size],
    }

    if len(payload) >= 11:
        result['instance'] = payload[0]
        result['timestamp_ms'] = struct.unpack('<I', payload[1:5])[0]
        result['value'] = struct.unpack('<f', payload[5:9])[0]
        result['temperature_c'] = struct.unpack('<h', payload[9:11])[0] / 100.0
        if cmd == MSP2_SENSOR_BAROMETER:
            result['pressure_pa'] = result['value']
        elif cmd == MSP2_SENSOR_AIRSPEED:
            result['diff_pressure_pa'] = result['value']
            result['airspeed_kmh'] = _calc_airspeed(result['value'])
            result['airspeed_mps'] = result['airspeed_kmh'] / 3.6
    elif len(payload) >= 8 and cmd == MSP2_SENSOR_AIRSPEED:
        dp, temp = struct.unpack('<ii', payload[:8])
        result['diff_pressure_pa'] = dp
        result['temperature_k'] = temp
        result['airspeed_kmh'] = _calc_airspeed(dp)
        result['airspeed_mps'] = result['airspeed_kmh'] / 3.6

    return result


# ============================================================
# CRSF Protocol
# ============================================================

CRSF_SYNC = 0xC8
CRSF_ADDR_FLIGHT_CONTROLLER = 0xC8
CRSF_FRAMETYPE_RC_CHANNELS = 0x21
CRSF_FRAMETYPE_VARIO = 0x2A
CRSF_MAX_CHANNEL = 16
CRSF_CHANNEL_MIN = 988
CRSF_CHANNEL_MAX = 2012
CRSF_CHANNEL_CENTER = 1500


def crsf_crc8(buf: bytes) -> int:
    return msp_crc8_dvbs2(0, buf)


def crsf_build_frame(addr, frame_type, payload):
    hd = bytes([addr, frame_type]) + payload
    crc = crsf_crc8(hd)
    return bytes([CRSF_SYNC]) + hd + bytes([crc])


def crsf_build_rc_channels(channels):
    packed = bytearray()
    for i in range(0, len(channels), 2):
        c0 = channels[i]
        c1 = channels[i + 1] if i + 1 < len(channels) else CRSF_CHANNEL_CENTER
        val = (c0 & 0x7FF) | ((c1 & 0x7FF) << 11)
        packed.extend([val & 0xFF, (val >> 8) & 0xFF, (val >> 16) & 0x07])
    return crsf_build_frame(CRSF_ADDR_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_RC_CHANNELS, bytes(packed))


def crsf_build_airspeed(airspeed_cmss, heading_cm=0):
    payload = struct.pack('<HHh', airspeed_cmss & 0xFFFF, heading_cm & 0xFFFF, 0)
    return crsf_build_frame(CRSF_ADDR_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_VARIO, payload)


def crsf_decode_frame(data):
    if len(data) < 4 or data[0] != CRSF_SYNC:
        return None

    addr, frame_type = data[1], data[2]
    payload_size = max(0, len(data) - 4)  # skip sync(1) + addr(1) + type(1) + crc(1)
    payload = data[3:3 + payload_size]
    crc_ok = data[-1] == crsf_crc8(data[1:-1])

    result = {
        'protocol': 'crsf',
        'addr': addr,
        'frame_type': frame_type,
        'payload': payload,
        'crc_ok': crc_ok,
        'raw': data,
    }

    if frame_type == CRSF_FRAMETYPE_RC_CHANNELS:
        channel_data = []
        for i in range(0, len(payload), 3):
            if i + 2 < len(payload):
                val = payload[i] | (payload[i + 1] << 8) | (payload[i + 2] << 16)
                ch0 = val & 0x7FF
                ch1 = (val >> 11) & 0x7FF
                if ch0 <= CRSF_CHANNEL_MAX:
                    channel_data.append(ch0)
                if len(channel_data) < 18 and ch1 <= CRSF_CHANNEL_MAX:
                    channel_data.append(ch1)
        result['channels'] = channel_data[:min(len(channel_data), 18)]

    return result


# ============================================================
# IBUS Protocol (Futaba)
# ============================================================

IBUS_MEASUREMENT = 0x80


def ibus_checksum(data):
    return (0xFFFF - sum(data)) & 0xFFFF


def ibus_build_airspeed(airspeed_0_1, channels=None):
    if channels is None:
        channels = [CRSF_CHANNEL_CENTER] * CRSF_MAX_CHANNEL

    # Frame (IBM protocol.c): [4][mode|addr][val_lo][val_hi][chk_lo][chk_hi]
    addr_mode = 0x0F | IBUS_MEASUREMENT  # 0x8F
    val_lo = airspeed_0_1 & 0xFF
    val_hi = (airspeed_0_1 >> 8) & 0xFF
    chk = ibus_checksum(bytes([addr_mode, val_lo, val_hi]))
    return bytes([4]) + bytes([addr_mode, val_lo, val_hi, chk & 0xFF, (chk >> 8) & 0xFF])


def ibus_decode_frame(data):
    if len(data) < 6 or data[0] != 4:
        return None

    addr_mode = data[1]
    val_lo, val_hi = data[2], data[3]
    chk_lo, chk_hi = data[4], data[5]

    received_chk = chk_lo | (chk_hi << 8)
    actual_chk = ibus_checksum(bytes([addr_mode, val_lo, val_hi]))
    crc_ok = received_chk == actual_chk

    val = (val_hi << 8) | val_lo

    result = {
        'protocol': 'ibus',
        'addr_type': addr_mode,
        'value': val,
        'crc_ok': crc_ok,
        'raw': data[:6],
    }

    if addr_mode & 0x80 == IBUS_MEASUREMENT and addr_mode & 0x0F == 0x0F:
        result['speed_0_1'] = val
        result['airspeed_kmh'] = val / 10.0

    return result


def _calc_airspeed(diff_pressure_pa):
    if diff_pressure_pa <= 0:
        return 0.0
    speed_mps = (2.0 * diff_pressure_pa / 1.225) ** 0.5
    return speed_mps * 3.6


def _format_timestamp():
    import datetime
    return datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')


def print_frame(result, direction=''):
    ts = _format_timestamp()
    proto = result.get('protocol', '?')
    fmt = f'[{ts}] {direction.upper()} {proto.upper()}'

    if 'cmd' in result:
        fmt += f' CMD=0x{result["cmd"]:04X} v{result.get("v",1)}'
        if 'direction' in result:
            fmt += f' {result["direction"]}'
        if 'pressure_pa' in result:
            fmt += f' P={result["pressure_pa"]:.2f} Pa'
        if 'diff_pressure_pa' in result:
            fmt += f' DP={result["diff_pressure_pa"]:.2f} Pa'
        if 'timestamp_ms' in result:
            fmt += f' ts={result["timestamp_ms"]}ms'
        if 'temperature_c' in result:
            fmt += f' T={result["temperature_c"]:.2f} C'
        if 'airspeed_kmh' in result:
            fmt += f' {result["airspeed_kmh"]:.1f} km/h'
    elif 'channels' in result:
        fmt += f' CH=' + ' '.join(str(c) for c in result['channels'][:8])
    elif 'speed_0_1' in result:
        fmt += f' VAL={result["speed_0_1"]} km=h'
    else:
        fmt += f' LEN={len(result.get("raw", b""))}'

    if 'crc_ok' in result:
        fmt += f' CRC={"OK" if result["crc_ok"] else "FAIL"}'

    if 'airspeed_cms' in result:
        fmt += f' {result["airspeed_mps"]:.2f} m/s {result["airspeed_cms"]:.2f} cm/s'

    print(fmt, flush=True)


def print_hex(data, label=''):
    if label:
        print(f'  {label}: ', end='', flush=True)
    for i in range(0, min(len(data), 16)):
        chunk = data[i:i+16]
        hexstr = ' '.join(f'{b:02X}' for b in chunk)
        print(f'[{i:4d}] {hexstr}', flush=True)

