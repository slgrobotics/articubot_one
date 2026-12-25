#!/usr/bin/env python3
"""
Created by OpenAI GPT-6 (Codex) on 2026-12-22. This code was generated
by AI and likely has not been reviewed by a human.

Capture telemetry radio TX on a Linux UART and identify valid serial frames.

Free the Pi UART from the serial console and connect only RX and common ground.
From the workspace root, sweep eight rates or inspect a saved binary sample.

    python3 src/articubot_one/scripts/u-blox/telemetry_radio_capture.py
    python3 src/articubot_one/scripts/u-blox/telemetry_radio_capture.py --baud 57600
    python3 src/articubot_one/scripts/u-blox/telemetry_radio_capture.py --analyze 57600.bin

The capture directory contains one raw file per rate and a JSON summary.
Only the host UART settings change. The radio and F9Ps receive no commands.
"""

import argparse
from collections import Counter
from contextlib import contextmanager
from datetime import datetime, timezone
import fcntl
import json
import math
import os
from pathlib import Path
import re
import select
import signal
import struct
import sys
import tempfile
import termios
import time
import tty


RATES = (9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600)
# CRC_EXTRA values from mavlink/c_library_v2, common dialect.
MAV_EXTRA = {0: 50, 1: 124, 24: 24, 30: 39, 33: 104, 76: 152, 77: 143,
             109: 185, 111: 34, 123: 250, 147: 154, 233: 35, 253: 83}
try:
    from pymavlink.dialects.v20 import common
except ImportError:
    common = None
else:
    MAV_EXTRA.update({key: msg.crc_extra for key, msg in common.mavlink_map.items()})

PREAMBLE = re.compile(rb'\xd3|\xb5\x62|[$!]|[\xfe\xfd]')
NMEA = re.compile(rb'[$!]([A-Z0-9]{4,8}),[ -~]{0,240}?\*([0-9a-fA-F]{2})')


def crc24q(data):
    crc = 0
    for byte in data:
        crc ^= byte << 16
        for _ in range(8):
            crc <<= 1
            if crc & 0x1000000:
                crc ^= 0x1864cfb
    return crc


def mav_crc(data):
    crc = 0xffff
    for byte in data:
        tmp = byte ^ (crc & 255)
        tmp ^= (tmp << 4) & 255
        crc = (crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)
    return crc


def decode(data, i):
    """Return (end, protocol, message, station) for a checksum-valid frame."""
    start = data[i]
    if start == 0xd3:
        if i + 3 > len(data) or data[i+1] & 0xfc:
            return
        size = int.from_bytes(data[i+1:i+3], 'big')
        end = i + 6 + size
        if size < 2 or end > len(data):
            return
        if crc24q(data[i:end-3]) != int.from_bytes(data[end-3:end], 'big'):
            return
        msg = int.from_bytes(data[i+3:i+5], 'big') >> 4
        station = None
        # Only interpret the next 12 bits on messages with this layout.
        if size >= 3 and (1001 <= msg <= 1013 or msg in (1033, 1230)
                          or (107 <= msg // 10 <= 113 and 1 <= msg % 10 <= 7)):
            station = int.from_bytes(data[i+4:i+6], 'big') & 0xfff
        if msg == 4072 and size >= 3:
            msg = f'4072.{int.from_bytes(data[i+4:i+6], "big") & 0xfff}'
        return end, 'RTCM3', str(msg), station

    if start == 0xb5:
        end = i + 8 + int.from_bytes(data[i+4:i+6], 'little')
        if end > len(data):
            return
        a = b = 0
        for byte in data[i+2:end-2]:
            a = (a + byte) & 255
            b = (b + a) & 255
        if data[end-2:end] == bytes((a, b)):
            return end, 'UBX', data[i+2:i+4].hex('-'), None
        return

    if start in (36, 33):
        match = NMEA.match(data, i)
        if match:
            check = 0
            for byte in data[i+1:match.end()-3]:
                check ^= byte
            if check == int(match[2], 16):
                return match.end(), 'NMEA', match[1].decode(), None
        return

    v2 = start == 0xfd
    header = 10 if v2 else 6
    if i + header > len(data) or (v2 and data[i+2] & ~1):
        return
    msg = int.from_bytes(data[i+7:i+10], 'little') if v2 else data[i+5]
    if msg not in MAV_EXTRA:
        return
    check = i + header + data[i+1]
    end = check + 2 + (13 if v2 and data[i+2] & 1 else 0)
    if end > len(data):
        return
    if mav_crc(data[i+1:check] + bytes([MAV_EXTRA[msg]])) == struct.unpack_from('<H', data, check)[0]:
        return end, 'MAVLink2' if v2 else 'MAVLink1', str(msg), None


def analyze(data):
    frames, messages, stations = Counter(), Counter(), Counter()
    pos = 0
    while (match := PREAMBLE.search(data, pos)):
        result = decode(data, match.start())
        if not result:
            pos = match.start() + 1
            continue
        pos, protocol, msg, station = result
        frames[protocol] += 1
        messages[f'{protocol}/{msg}'] += 1
        if station is not None:
            stations[station] += 1
    return dict(bytes=len(data), first_bytes=data[:32].hex(' '), frames=dict(frames),
                messages=dict(messages), rtcm_stations=dict(stations))


@contextmanager
def receiver(device):
    name = device.resolve(strict=True).name
    active = Path('/sys/class/tty/console/active').read_text().split()
    if name in active:
        raise RuntimeError(f'{device} is an active Linux console. Free it before capturing.')
    fd = os.open(device, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        old = termios.tcgetattr(fd)
        try:
            tty.setraw(fd, termios.TCSANOW)
            yield fd
        finally:
            termios.tcsetattr(fd, termios.TCSANOW, old)
    finally:
        os.close(fd)


def capture(fd, rate, seconds, path):
    settings = termios.tcgetattr(fd)
    settings[2] &= ~(termios.CSTOPB | termios.CRTSCTS)
    settings[2] |= termios.CLOCAL | termios.CREAD
    speed = getattr(termios, f'B{rate}')
    settings[4] = settings[5] = speed
    termios.tcsetattr(fd, termios.TCSANOW, settings)
    if termios.tcgetattr(fd)[4:6] != [speed, speed]:
        raise RuntimeError(f'UART did not accept {rate} baud')
    time.sleep(0.25)
    termios.tcflush(fd, termios.TCIFLUSH)
    with path.open('xb') as output:
        deadline = time.monotonic() + seconds
        while (remaining := deadline - time.monotonic()) > 0:
            if select.select([fd], [], [], remaining)[0]:
                chunk = os.read(fd, 65536)
                if not chunk:
                    raise OSError('UART disconnected')
                output.write(chunk)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--baud', type=int, choices=RATES, help='sample one rate instead of all eight')
    mode.add_argument('--analyze', type=Path, help='decode an existing .bin without opening a UART')
    parser.add_argument('--port', type=Path, default=Path('/dev/ttyAMA0'))
    parser.add_argument('--seconds', type=float, default=30, help='seconds per rate (default 30)')
    parser.add_argument('--output', type=Path, default=Path.cwd(), help='parent of a new capture directory')
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error('--seconds must be positive and finite')
    rates = (args.baud,) if args.baud else RATES
    print(f'port={args.port} baud={args.baud} seconds={args.seconds} output={args.output} '
          f'analyze={args.analyze} MAVLink_ids={len(MAV_EXTRA)}', flush=True)
    if args.analyze:
        print(json.dumps(analyze(args.analyze.read_bytes()), indent=2))
        return

    print(f'RX only, 8N1, rates={rates}, settle=0.25s', flush=True)
    with receiver(args.port) as fd:
        args.output.mkdir(parents=True, exist_ok=True)
        prefix = datetime.now(timezone.utc).strftime('telemetry-%Y%m%dT%H%M%SZ-')
        folder = Path(tempfile.mkdtemp(prefix=prefix, dir=args.output))
        print(f'Capture directory: {folder}', flush=True)
        report = dict(port=str(args.port), seconds_per_rate=args.seconds, samples={})
        for rate in rates:
            path = folder / f'{rate}.bin'
            print(f'Capturing {rate} baud ...', flush=True)
            capture(fd, rate, args.seconds, path)
            sample = analyze(path.read_bytes())
            report['samples'][rate] = sample
            print(json.dumps(sample), flush=True)
            (folder / 'summary.json').write_text(json.dumps(report, indent=2) + '\n')


def interrupt(*_):
    raise KeyboardInterrupt


if __name__ == '__main__':
    signal.signal(signal.SIGTERM, interrupt)
    signal.signal(signal.SIGHUP, interrupt)
    try:
        main()
    except KeyboardInterrupt:
        sys.exit('Interrupted. Captured bytes remain in the capture directory.')
    except (OSError, RuntimeError, termios.error) as exc:
        sys.exit(f'Capture failed: {exc}')
