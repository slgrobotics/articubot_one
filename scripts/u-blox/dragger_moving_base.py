#!/usr/bin/env python3
"""
Created by OpenAI GPT-6 (Codex) on 2026-12-25. This code was generated
by AI and likely has not been reviewed by a human.

Check whether Dragger's secondary F9P emits RTCM 4072.0 on TX2 without ROS.

Stop both GPS drivers. After a configuration reset, allow the secondary
to acquire a 3D fix outdoors. Tap secondary TX2 with Pi GPIO15 (pin 10),
common ground, 3.3 V logic. Leave Pi TX disconnected and free /dev/ttyAMA0.
Keep dragger_usb_serial.py and telemetry_radio_capture.py beside this file.

    python3 src/articubot_one/scripts/u-blox/dragger_moving_base.py
    python3 src/articubot_one/scripts/u-blox/dragger_moving_base.py --run
    python3 src/articubot_one/scripts/u-blox/dragger_moving_base.py --run --hz 5 --gnss gps-glo
    python3 src/articubot_one/scripts/u-blox/dragger_moving_base.py --run --hz 5 --gnss px4 --radio
    python3 src/articubot_one/scripts/u-blox/dragger_moving_base.py --run --hz 4 --gnss gps-only --radio --no-nmea

Preview only polls USB. --run temporarily sets secondary RAM and waits for
a fresh valid 3D fix (up to --fix-timeout, default 120 seconds). The capture
then runs for --seconds (default 60). RAM is restored even on timeout.
Default is 1 Hz without radio corrections.
Use --no-nmea to silence NMEA output on UART1, USB and I2C for this test.
The default profile retains current signals. At 5 Hz, use --no-nmea to
reproduce the successful four-constellation test with --radio.
Exit 0 means preview or 4072.0 detected, 1 means absent, 2 means an error.
Detection alone does not establish heading or continuous delivery. A completed run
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
PERIOD_MS = {1: 1000, 2: 500, 2.5: 400, 4: 250, 5: 200}


# CFG-SIGNAL group enable flags, also read for the unchanged profile.
SYSTEMS = {
    0x1031001F: "GPS", 0x10310020: "SBAS", 0x10310021: "Galileo",
    0x10310022: "BeiDou", 0x10310024: "QZSS", 0x10310025: "GLONASS",
}


def profile(hz, radio, gnss="default", no_nmea=False):
    # Hold the MSM requests constant. PX4 also requests 1094 and 1124
    # with Galileo and BeiDou tracking disabled.
    target = {
        0x20030001: 0,  # TMODE disabled (no survey-in or fixed position)
        0x30210001: PERIOD_MS[hz], 0x30210002: 1,
        0x10530005: 1, 0x40530001: BAUD,  # UART2 enabled
        0x20530002: 1, 0x20530003: 0, 0x20530004: 0,  # 8N1
        0x10750004: int(radio),  # UART2 RTCM3 input
        0x10760001: 0, 0x10760002: 0, 0x10760004: 1,  # RTCM3 output only
        0x20910360: 1, 0x20910365: 1,  # GPS and GLONASS MSM4
        0x2091036A: 1, 0x2091036F: 1,  # Galileo and BeiDou MSM4
        0x20910305: 1, KEY4072: 1,  # 1230 and 4072.0
    }
    if no_nmea:
        target.update({
            0x10740002: 0,  # CFG-UART1OUTPROT-NMEA
            0x10780002: 0,  # CFG-USBOUTPROT-NMEA
            0x10720002: 0,  # CFG-I2COUTPROT-NMEA
        })
    if gnss != "default":
        # PX4 lawnmower mask 19: GPS (also QZSS), SBAS and GLONASS.
        extra = int(gnss in ("px4", "gps-only"))
        target.update({
            0x1031001F: 1, 0x10310001: 1, 0x10310003: 1,  # GPS L1/L2
            # Change only the GLONASS group switch relative to px4.
            0x10310025: int(gnss != "gps-only"),
            0x10310018: 1, 0x1031001A: 1,  # L1/L2 inactive when group is off
            0x10310021: 0, 0x1031000A: 0,  # Galileo, E5b
            0x10310022: 0, 0x1031000E: 0,  # BeiDou, B2I
            0x10310020: extra, 0x10310024: extra,  # SBAS, QZSS
        })
        if extra:
            target.update({
                0x10310005: 1,  # SBAS L1
                0x10310012: 1, 0x10310014: 1, 0x10310015: 1,  # QZSS L1CA/L1S/L2C
            })
    return target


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
    try:
        exchange(fd, SET, bytes(payload))
    except TimeoutError:
        # A lost ACK does not tell us whether the write was applied.
        print("VALSET ACK timed out. Checking actual RAM values.", file=sys.stderr)
    verify(fd, values)


def restore(fd, initial):
    for attempt in range(1, 4):
        try:
            configure(fd, initial)
            print("Original RAM settings restored and verified.")
            return
        except (TimeoutError, RuntimeError) as error:
            if attempt == 3:
                raise
            print(f"Restore attempt {attempt}: {error}. Retrying in 1 s.", file=sys.stderr)
            time.sleep(1)


def position(fd):
    p = exchange(fd, PVT)
    if len(p) < 24:
        raise ValueError("Short NAV-PVT response")
    return dict(itow_ms=struct.unpack_from("<I", p)[0], fix_type=p[20], fix_ok=bool(p[21] & 1), satellites=p[23],
                differential=bool(p[21] & 2), carrier=p[21] >> 6)


def wait_for_fix(fd, timeout, result):
    start = time.monotonic()
    deadline = start + timeout
    next_report = start
    previous = None
    try:
        while time.monotonic() < deadline:
            try:
                sample = position(fd)
            except TimeoutError:
                print("NAV-PVT poll timed out. Waiting for a fresh fix.", flush=True)
                continue
            result["last_wait_pvt"] = sample
            now = time.monotonic()
            # The first reply may still describe the pre-configuration solution.
            fresh = previous is not None and sample["itow_ms"] != previous
            if now <= deadline and fresh and sample["fix_type"] == 3 and sample["fix_ok"]:
                return sample
            previous = sample["itow_ms"]
            if now >= next_report:
                print(f"Waiting for 3D fix ({now-start:.0f}s): {sample}", flush=True)
                next_report = now + 5
            time.sleep(max(0, min(0.5, deadline - now)))
        result["fix_timeout_expired"] = True
        raise TimeoutError(f"No fresh valid 3D fix within {timeout}s. Capture skipped.")
    finally:
        result["fix_wait_seconds"] = round(time.monotonic() - start, 3)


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
                expected_4072_0=round(seconds*hz), received_4072_0=counts["4072.0"],
                rate_4072_0_hz=round(counts["4072.0"]/seconds, 3))


def save(path, data):
    path.write_text(json.dumps(data, indent=2) + "\n")


def run(args):
    target = profile(args.hz, args.radio, args.gnss, args.no_nmea)
    with port(USB) as fd:
        uid = exchange(fd, b"\x27\x03")[4:].hex()
        if uid != DEVICES[USB] or descriptor(fd) != uid:
            raise RuntimeError(f"Secondary chip or USB serial mismatch: {uid}")
        if b"MOD=ZED-F9P" not in exchange(fd, b"\x0a\x04"):
            raise RuntimeError("Expected a ZED-F9P")
        initial = read_ram(fd, target)
        signals = read_ram(fd, SYSTEMS)
        enabled = [name for k, name in SYSTEMS.items() if target.get(k, signals[k])]
        print(f"Secondary {uid}, TX2 {BAUD} 8N1, {args.hz:g} Hz ({PERIOD_MS[args.hz]} ms), RTCM input={args.radio}")
        print(f"GNSS {args.gnss}: {', '.join(enabled)}")
        print("UART1, USB and I2C NMEA output:", "disable during test" if args.no_nmea else "unchanged")
        if args.hz == 5 and not args.no_nmea:
            print("WARNING: NMEA output is unchanged. At 5 Hz Dragger missed 4072.0 "
                  "with factory NMEA settings. Use --no-nmea for the tested profile.",
                  file=sys.stderr)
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
             "gnss": args.gnss, "systems": enabled, "hz": args.hz, "radio": args.radio,
             "no_nmea": args.no_nmea, "fix_timeout": args.fix_timeout,
             "before": {hex(k): v for k, v in initial.items()},
             "test": {hex(k): v for k, v in target.items()}})
        raw = folder/"57600.bin"
        result = dict(gnss=args.gnss, systems=enabled, seconds=args.seconds,
                      fix_timeout=args.fix_timeout, capture_complete=False,
                      hz=args.hz, radio=args.radio, no_nmea=args.no_nmea, restored=False)
        with receiver(RX) as uart:
            try:
                configure(fd, target)
                print(f"RAM verified, including 0x20910300=1. Waiting up to "
                      f"{args.fix_timeout}s for a fresh valid 3D fix.", flush=True)
                before = wait_for_fix(fd, args.fix_timeout, result)
                result["start_pvt"] = before
                print("Start NAV-PVT:", before)
                print(f"Capturing GPIO15 for {args.seconds} seconds...", flush=True)
                capture(uart, BAUD, args.seconds, raw)
                result["capture_complete"] = True
                after = position(fd)
                result["end_pvt"] = after
                verify(fd, target)
                print("End NAV-PVT:", after)
            finally:
                handlers = {sig: signal.signal(sig, signal.SIG_IGN)
                            for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
                try:
                    restore(fd, initial)
                    result["restored"] = True
                except Exception as error:
                    result["restore_error"] = f"{type(error).__name__}: {error}"
                    print("RAM restoration unverified. Check settings.json and run "
                          "dragger_f9p_reset.py secondary --verify before another test.",
                          file=sys.stderr)
                    raise
                finally:
                    for sig, handler in handlers.items():
                        signal.signal(sig, handler)
                    # Preserve completed TX2 measurements even if USB stopped responding.
                    if result.get("capture_complete"):
                        result.update(analyze(raw.read_bytes(), args.seconds, args.hz))
                        print(json.dumps(result, indent=2))
                    save(folder/"summary.json", result)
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
    parser.add_argument("--no-nmea", action="store_true",
                        help="temporarily disable NMEA output on UART1, USB and I2C")
    parser.add_argument("--gnss", choices=("default", "gps-glo", "px4", "gps-only"), default="default",
                        help="default keeps current signals. gps-only keeps GPS, SBAS and QZSS")
    parser.add_argument("--hz", type=float, choices=PERIOD_MS, default=1)
    parser.add_argument("--fix-timeout", type=int, default=120, metavar="SECONDS",
                        help="time allowed for a fresh valid 3D fix before capture (default 120 s)")
    parser.add_argument("--seconds", type=int, default=60, help="capture duration after fix (default 60 s)")
    parser.add_argument("--output", type=Path, default=Path.home() / "moving-base-captures")
    args = parser.parse_args()
    if args.fix_timeout < 1:
        parser.error("--fix-timeout must be positive")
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
