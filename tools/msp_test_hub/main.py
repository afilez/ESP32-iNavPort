#!/usr/bin/env python3
"""CLI MSP/CRSF/IBUS test hub.

Usage examples:
  MSP simulator (fixed airspeed):
    python main.py --mode msp-sim --port /dev/ttyUSB0 --baud 115200 --airspeed 50

  MSP monitor (parses frames from sensor):
    python main.py --mode msp-mon --port /dev/ttyUSB0 --baud 115200

  CRSF sender (RC channels):
    python main.py --mode crsf-send --port /dev/ttyUSB1 --baud 420000 \
      --channel 0 1500 --channel 1 1500 --channel 2 1800 --channel 3 1500

  CRSF monitor (parses frames from device):
    python main.py --mode crsf-mon --port /dev/ttyUSB1 --baud 420000

  IBUS sender (airspeed + channels):
    python main.py --mode ibus-sent --port /dev/ttyUSB1 --baud 115200 \
      --airspeed 45 --channel 0 1500 --channel 2 1800

  IBUS monitor (parses frames from Futaba receiver):
    python main.py --mode ibus-mon --port /dev/ttyUSB1 --baud 115200

  Multi-port hybrid (MSP sim → device, CRSF/IBUS mon → device):
    python main.py --mode hybrid --msp-port /dev/ttyUSB0 --msp-baud 115200 \
      --crsf-port /dev/ttyUSB1 --crsf-baud 420000 --ibus-port /dev/ttyUSB1 --ibus-baud 115200 \
      --airspeed 60 --channel 0 1600 --channel 2 1800
"""

import argparse
import sys
import time

from protocols import (
    msp_build_v2_response_airspeed, msp_decode_v1_response, msp_decode_v2_response,
    msp_v2_drain,
    crsf_build_rc_channels, crsf_build_airspeed, crsf_decode_frame,
    ibus_build_airspeed, ibus_decode_frame,
    print_frame, print_hex, _calc_airspeed,
    CRSF_CHANNEL_CENTER, CRSF_MAX_CHANNEL,
)
from devices import SerialDevice

DEFAULT_CHANNELS = [CRSF_CHANNEL_CENTER] * CRSF_MAX_CHANNEL


def make_channels(args):
    channels = list(DEFAULT_CHANNELS)
    for i in range(0, len(args.channel), 2):
        idx = args.channel[i]
        val = args.channel[i + 1] if i + 1 < len(args.channel) else CRSF_CHANNEL_CENTER
        if isinstance(idx, int) and isinstance(val, int) and idx < 18:
            channels[idx] = val
    return channels


def _build_channels_argparse(parser):
    parser.add_argument('--channel', nargs='+', type=int, default=DEFAULT_CHANNELS)


def mode_msp_sim(dev, args):
    airspeed_0_1 = int(args.airspeed * 10)
    dp = int(1.225 * (airspeed_0_1 / 10.0 / 3.6) ** 2 / 2 * 10000)
    print(f'[*] MSP simulator: DP={dp} Pa → {airspeed_0_1/10} km/h', flush=True)

    while True:
        raw = dev.read_all()
        if raw:
            r1 = msp_decode_v1_response(raw)
            r2 = msp_decode_v2_response(raw)
            if r1:
                print_frame(r1, 'RX')
            elif r2:
                print_frame(r2, 'RX')
            else:
                print(f'  [RX] raw {len(raw)} bytes: {raw.hex(" ")}', flush=True)

        dev.write(msp_build_v2_response_airspeed(dp, 293))
        time.sleep(0.1)


def mode_msp_mon(dev, args):
    print(f'[*] MSP monitor: reading {args.baud} 8N1 on {args.port}', flush=True)

    buf = bytearray()
    while True:
        raw = dev.read_all()
        if raw:
            buf.extend(raw)
            for frame in msp_v2_drain(buf):
                r = msp_decode_v2_response(frame)
                if r:
                    print_frame(r, 'RX')
                else:
                    print(f'  [RX] bad frame {len(frame)} bytes: {frame.hex(" ")}', flush=True)
        time.sleep(0.05)


def mode_crsf_send(dev, args):
    channels = make_channels(args)
    airspeed_0_1 = int(getattr(args, 'airspeed', 0) * 10)

    print(f'[*] CRSF sender: {len(channels)} channels', flush=True)

    while True:
        dev.write(crsf_build_rc_channels(channels))
        if airspeed_0_1 > 0:
            dev.write(crsf_build_airspeed(airspeed_0_1))
        time.sleep(0.02)


def mode_crsf_mon(dev, args):
    print(f'[*] CRSF monitor: reading {args.baud} baud on {args.port}', flush=True)

    while True:
        raw = dev.read_all()
        if raw:
            r = crsf_decode_frame(raw)
            if r:
                print_frame(r, 'RX')
            else:
                print(f'  [RX] raw {len(raw)} bytes: {raw.hex(" ")}', flush=True)


def mode_ibus_send(dev, args):
    airspeed_0_1 = int(getattr(args, 'airspeed', 45) * 10)
    channels = make_channels(args)

    print(f'[*] IBUS sender: airspeed={airspeed_0_1/10} km/h, {len(channels)}ch', flush=True)

    while True:
        dev.write(ibus_build_airspeed(airspeed_0_1, channels))
        time.sleep(0.02)


def mode_ibus_mon(dev, args):
    print(f'[*] IBUS monitor: reading {args.baud} baud on {args.port}', flush=True)

    while True:
        raw = dev.read_all()
        if raw:
            r = ibus_decode_frame(raw)
            if r:
                print_frame(r, 'RX')
            else:
                print(f'  [RX] raw {len(raw)} bytes: {raw.hex(" ")}', flush=True)


def mode_hybrid(dev_multi, args):
    msp_dev, crsf_dev, ibus_dev = dev_multi

    # MSP simulator sending to device MSP port
    airspeed_0_1 = int(args.airspeed * 10)
    dp = int(1.225 * (airspeed_0_1 / 10.0 / 3.6) ** 2 / 2 * 10000)

    channels = make_channels(args)

    print(f'[*] Hybrid: MSP→CRSF→IBUS chain, airspeed={args.airspeed} km/h', flush=True)

    while True:
        # 1. Send MSP response (simulates sensor)
        if msp_dev:
            msp_dev.write(msp_build_v2_response_airspeed(dp, 293))

        # 2. Convert to CRSF telemetry (via CRSF sender)
        if crsf_dev:
            crsf_dev.write(crsf_build_rc_channels(channels))
            airspeed_cms = _calc_airspeed(dp) * 100  # m/s → cm/s
            crsf_dev.write(crsf_build_airspeed(int(airspeed_cms * 100)))

        # 3. Convert to IBUS telemetry
        if ibus_dev:
            ibus_dev.write(ibus_build_airspeed(airspeed_0_1, channels))

        time.sleep(0.02)


def _parse_ports(args):
    """Parse --channel N V N V ... into {N: V, ...}."""
    if hasattr(args, 'channel') and args.channel:
        ch = {}
        i = 0
        while i < len(args.channel):
            if i + 1 < len(args.channel):
                ch[args.channel[i]] = args.channel[i + 1]
                i += 2
            else:
                i += 1
        return ch
    return {}


def _build_channels_from_map(chmap, defaults=DEFAULT_CHANNELS):
    channels = list(defaults)
    for idx, val in chmap.items():
        if 0 <= idx < len(channels):
            channels[idx] = val
    return channels


def _build_argparser():
    parser = argparse.ArgumentParser(
        description='MSP/CRSF/IBUS test tools CLI (bidirectional protocol simulation).'
    )
    parser.add_argument(
        '--mode',
        required=True,
        choices=['msp-sim', 'msp-mon', 'crsf-send', 'crsf-mon', 'ibus-send', 'ibus-mon'],
        help='Test mode: msp-sim (MSP sensor simulation), msp-mon (MSP frame parsing), crsf-send (CRSF telemetry), crsf-mon (CRSF parsing), ibus-send (IBUS telemetry), ibus-mon (IBUS parsing).',
    )
    parser.add_argument('--port', default='/dev/ttyUSB0')
    parser.add_argument('--baud', type=int, default=115200)
    parser.add_argument('--airspeed', type=float, default=50.0,
                        help='Airspeed in km/h (used by sim and send modes).')

    _build_channels_argparse(parser)  # Adds --channel nargs

    parser.add_argument('--multi', action='store_true',
                        help='Multi-port (MSP + CRSF/IBUS) mode.')

    return parser


def main():
    parser = _build_argparser()
    args = parser.parse_args()

    # Create devices
    msp_dev, crsf_dev, ibus_dev = None, None, None

    if hasattr(args, 'multi') and args.multi:
        # Open multiple ports
        msp_dev = SerialDevice()
        crsf_dev = SerialDevice()
        ibus_dev = SerialDevice()

        msp_dev.open(args.msp_port, args.msp_baud)
        crsf_dev.open(args.crsf_port, args.crsf_baud)
        ibus_dev.open(args.ibus_port, args.ibus_baud)

        devices = (msp_dev, crsf_dev, ibus_dev)

        if args.mode == 'msp-sim':
            mode_msp_sim(devices[0], args)
        elif args.mode == 'crsf-send':
            mode_crsf_send(devices[1], args)
        elif args.mode == 'ibus-send':
            mode_ibus_send(devices[2], args)
        else:
            parser.print_help()
            sys.exit(1)
    else:
        # Single port mode
        dev = SerialDevice()
        dev.open(args.port, args.baud)

        if args.mode == 'msp-sim':
            mode_msp_sim(dev, args)
        elif args.mode == 'msp-mon':
            mode_msp_mon(dev, args)
        elif args.mode == 'crsf-send':
            mode_crsf_send(dev, args)
        elif args.mode == 'crsf-mon':
            mode_crsf_mon(dev, args)
        elif args.mode == 'ibus-send':
            mode_ibus_send(dev, args)
        elif args.mode == 'ibus-mon':
            mode_ibus_mon(dev, args)
        else:
            parser.print_help()
            sys.exit(1)


if __name__ == '__main__':
    main()