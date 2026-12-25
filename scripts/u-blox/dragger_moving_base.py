#!/usr/bin/env python3
"""Check whether Dragger's secondary F9P emits RTCM 4072.0 on TX2 without ROS.

Stop both GPS drivers. After a configuration reset, allow the secondary
to acquire a 3D fix outdoors. Tap secondary TX2 with Pi GPIO15 (pin 10),
common ground, 3.3 V logic. Leave Pi TX disconnected and free /dev/ttyAMA0.
Keep dragger_usb_serial.py and telemetry_radio_capture.py beside this file.

    python3 src/articubot_one/scripts/u-blox/dragger_moving_base.py
    python3 src/articubot_one/scripts/u-blox/dragger_moving_base.py --run
    python3 src/articubot_one/scripts/u-blox/dragger_moving_base.py --run --hz 5 --radio

Preview only polls USB. --run temporarily sets secondary RAM, captures TX2
for 60 seconds and restores RAM. Default is 1 Hz without radio corrections.
Exit 0 means preview or 4072.0 detected, 1 means absent, 2 means an error.
Detection alone does not establish heading or continuous delivery. Each run
saves 57600.bin, settings.json and summary.json under ~/moving-base-captures.
"""

import argparse
from collections import Counter
import json
from pathlib import Path
import signal
import struct
import subprocess
import sys
import tempfile
import termios
import time

from dragger_usb_serial import DEVICES, GET, SET, Nak, descriptor, exchange, port
from telemetry_radio_capture import capture, decode, receiver

USB = "/dev/ttyGPS_SEC"
RX = Path("/dev/ttyAMA0")
BAUD = 57600
PVT = b"\x01\x07"
KEY4072 = 0x20910300


def profile(hz, radio):
    # Keep the reset constellation and navigation model settings unchanged.
    return {
        0x20030001: 0,  # TMODE disabled (no survey-in or fixed position)
        0x30210001: 1000 // hz, 0x30210002: 1,
        0x10530005: 1, 0x40530001: BAUD,  # UART2 enabled
        0x20530002: 1, 0x20530003: 0, 0x20530004: 0,  # 8N1
        0x10750004: int(radio),  # UART2 RTCM3 input
        0x10760001: 0, 0x10760002: 0, 0x10760004: 1,  # RTCM3 output only
        0x20910360: 1, 0x20910365: 1,  # GPS and GLONASS MSM4
        0x2091036A: 1, 0x2091036F: 1,  # Galileo and BeiDou MSM4
        0x20910305: 1, KEY4072: 1,  # 1230 and 4072.0
    }


def width(key):
    return {1: 1, 2: 1, 3: 2, 4: 4}[key >> 28]


def read_ram(fd, keys):
    request = struct.pack(f"<I{len(keys)}I", 0, *keys)
    data = exchange(fd, GET, request)
    if data[:4] != b"\x01\0\0\0":
        raise ValueError("Unexpected CFG-VALGET response")
    values = {}
    pos = 4
    while pos < len(data):
        key, = struct.unpack_from("<I", data, pos)
        pos += 4
        if key not in keys or key in values or pos + width(key) > len(data):
            raise ValueError(f"Invalid RAM readback at {key:#010x}")
        values[key] = int.from_bytes(data[pos:pos+width(key)], "little")
        pos += width(key)
    if set(values) != set(keys):
        raise ValueError("Incomplete RAM readback")
    return values


def verify(fd, expected):
    actual = read_ram(fd, expected)
    if actual != expected:
        raise RuntimeError("RAM mismatch: " + ", ".join(
            f"{k:#010x} got {actual[k]}, expected {v}"
            for k, v in expected.items() if actual[k] != v))


def configure(fd, values):
    # VALSET v0, layer mask 1 = RAM only. Never save or reboot.
    payload = bytearray([0, 1, 0, 0])
    for key, value in values.items():
        payload.extend(struct.pack("<I", key))
        payload.extend(value.to_bytes(width(key), "little"))
    exchange(fd, SET, bytes(payload))
    verify(fd, values)


def position(fd):
    p = exchange(fd, PVT)
    if len(p) < 24:
        raise ValueError("Short NAV-PVT response")
    return dict(fix_type=p[20], fix_ok=bool(p[21] & 1), satellites=p[23],
                differential=bool(p[21] & 2), carrier=p[21] >> 6)


def analyze(data, seconds, hz):
    counts = Counter()
    pos = valid_bytes = 0
    while (i := data.find(b"\xd3", pos)) >= 0:
        result = decode(data, i)  # checks CRC24Q and decodes the 12-bit subtype
        if result is None:
            pos = i + 1
            continue
        pos, _, message, _ = result
        valid_bytes += pos - i
        counts[message] += 1
    return dict(bytes=len(data), unparsed_bytes=len(data)-valid_bytes,
                valid_frames=sum(counts.values()), messages=dict(counts),
                expected_4072_0=seconds*hz, received_4072_0=counts["4072.0"],
                rate_4072_0_hz=round(counts["4072.0"]/seconds, 3))


def save(path, data):
    path.write_text(json.dumps(data, indent=2) + "\n")


def run(args):
    target = profile(args.hz, args.radio)
    with port(USB) as fd:
        uid = exchange(fd, b"\x27\x03")[4:].hex()
        if uid != DEVICES[USB] or descriptor(fd) != uid:
            raise RuntimeError(f"Secondary chip or USB serial mismatch: {uid}")
        if b"MOD=ZED-F9P" not in exchange(fd, b"\x0a\x04"):
            raise RuntimeError("Expected a ZED-F9P")
        initial = read_ram(fd, target)
        print(f"Secondary {uid}, TX2 {BAUD} 8N1, {args.hz} Hz, RTCM input={args.radio}")
        for key, value in target.items():
            print(f"{key:#010x}  {initial[key]} -> {value}")
        print("Current NAV-PVT:", position(fd))
        if not args.run:
            print("Preview only. Use --run to configure RAM and capture TX2.")
            return 0
        if subprocess.run(["fuser", "-s", str(RX)]).returncode != 1:
            raise RuntimeError(f"{RX} busy or fuser failed")
        args.output.mkdir(parents=True, exist_ok=True)
        folder = Path(tempfile.mkdtemp(prefix="moving-base-", dir=args.output))
        print("Capture directory:", folder, flush=True)
        save(folder/"settings.json", {"chip": uid, "seconds": args.seconds,
             "before": {hex(k): v for k, v in initial.items()},
             "test": {hex(k): v for k, v in target.items()}})
        raw = folder/"57600.bin"
        with receiver(RX) as uart:
            try:
                configure(fd, target)
                print("RAM verified, including 0x20910300=1. Settling for 5 seconds.", flush=True)
                time.sleep(5)
                before = position(fd)
                print("Start NAV-PVT:", before)
                print(f"Capturing GPIO15 for {args.seconds} seconds...", flush=True)
                capture(uart, BAUD, args.seconds, raw)
                after = position(fd)
                verify(fd, target)
                print("End NAV-PVT:", after)
            finally:
                for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
                    signal.signal(sig, signal.SIG_IGN)
                try:
                    configure(fd, initial)
                except Exception:
                    print("RAM restoration unverified. See settings.json. Restart the "
                          "receiver to reload saved settings.", file=sys.stderr)
                    raise
                print("Original RAM settings restored and verified.")
    result = analyze(raw.read_bytes(), args.seconds, args.hz)
    result.update(start_pvt=before, end_pvt=after, seconds=args.seconds,
                  hz=args.hz, radio=args.radio)
    save(folder/"summary.json", result)
    print(json.dumps(result, indent=2))
    if not result["valid_frames"]:
        raise RuntimeError("No valid RTCM frames. Check GPIO15, TX2, common ground and UART setup.")
    if not result["received_4072_0"]:
        print("No CRC-valid 4072.0 found in the captured RTCM stream.")
        return 1
    print(f"4072.0 detected: {result['received_4072_0']} frames, "
          f"about {result['expected_4072_0']} expected.")
    return 0


def interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--run", action="store_true", help="configure RAM and capture (default preview)")
    parser.add_argument("--radio", action="store_true", help="enable external RTCM input on RX2")
    parser.add_argument("--hz", type=int, choices=(1, 5), default=1)
    parser.add_argument("--seconds", type=int, default=60)
    parser.add_argument("--output", type=Path, default=Path.home() / "moving-base-captures")
    args = parser.parse_args()
    if args.seconds < 1:
        parser.error("--seconds must be positive")
    signal.signal(signal.SIGTERM, interrupt)
    signal.signal(signal.SIGHUP, interrupt)
    try:
        return run(args)
    except KeyboardInterrupt:
        print("Interrupted.", file=sys.stderr)
        return 130
    except (OSError, RuntimeError, ValueError, Nak, struct.error, termios.error) as exc:
        print(f"Stopped: {type(exc).__name__}: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
