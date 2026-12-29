"""
Created by OpenAI GPT-6 (Codex) on 2026-12-29. This code was generated
by AI and likely has not been reviewed by a human.

Poll both Dragger F9Ps over USB for 60 seconds without changing settings.

Stop GPS drivers and run dragger_usb_rebind.sh before python3 dragger_mon_rf.py

    cd ~/robot_ws

    sudo "src/articubot_one/scripts/u-blox/dragger_usb_rebind.sh"

    python3 -u "src/articubot_one/scripts/u-blox/dragger_mon_rf.py"

"""
from collections import Counter, defaultdict
from contextlib import ExitStack
from statistics import median
import struct
import time

from dragger_usb_serial import DEVICES, Nak, descriptor, exchange, port


def decode(data):
    if len(data) < 4 or data[0] != 0 or len(data) != 4 + 24 * data[1]:
        raise ValueError("Unexpected MON-RF version or length")
    for offset in range(4, len(data), 24):
        noise, gain, cw = struct.unpack_from("<HHB", data, offset + 12)
        yield data[offset], (noise, 100 * gain / 8191, cw), data[offset + 1] & 3


def security(data):
    if len(data) < 4 or data[0] != 2 or len(data) != 4 + 4 * data[3]:
        return "unknown format"
    if not data[1] & 1:
        return "disabled"
    return ("unknown", "clear", "warning", "critical")[(data[1] >> 1) & 3]


def main():
    samples = defaultdict(list)
    flags = defaultdict(Counter)
    states = defaultdict(Counter)
    unavailable = set()
    with ExitStack() as stack:
        ports = {}
        for path, serial in DEVICES.items():
            fd = stack.enter_context(port(path))
            if descriptor(fd) != serial:
                raise RuntimeError(f"Unexpected receiver on {path}")
            ports[path] = fd
        print("Polling MON-RF and SEC-SIG for 60 seconds", flush=True)
        start = time.monotonic()
        for i in range(60):
            if time.monotonic() >= start + 60:
                break
            for path, fd in ports.items():
                try:
                    for block, values, flag in decode(exchange(fd, b"\x0a\x38")):
                        samples[path, block].append(values)
                        flags[path, block][flag] += 1
                except (TimeoutError, Nak, ValueError) as error:
                    print(path, "MON-RF", error)
                    continue
                if path not in unavailable:
                    try:
                        states[path][security(exchange(fd, b"\x27\x09"))] += 1
                    except (TimeoutError, Nak) as error:
                        print(path, "SEC-SIG unavailable", error)
                        unavailable.add(path)
            time.sleep(max(0, start + i + 1 - time.monotonic()))
    for path in DEVICES:
        print(path, "SEC-SIG", dict(states[path]))
    print("RF block, samples, min/median/max for noisePerMS, AGC %, CW, raw flag counts")
    for key, rows in sorted(samples.items()):
        stats = [f"{min(v):.1f}/{median(v):.1f}/{max(v):.1f}" for v in zip(*rows)]
        print(*key, len(rows), *stats, dict(flags[key]))
    if any((path, band) not in samples for path in DEVICES for band in (0, 1)):
        raise SystemExit("Incomplete L1/L2 coverage")


if __name__ == "__main__":
    main()
