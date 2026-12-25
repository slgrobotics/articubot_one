#!/usr/bin/env python3
"""
Created by OpenAI GPT-6 (Codex) on 2026-12-25. This code was generated
by AI and likely has not been reviewed by a human.

Restore Dragger F9P configuration defaults while keeping USB serial numbers.

Stop GPS drivers and release the USB ports first. Run from ~/robot_ws on
Dragger with dragger_usb_serial.py alongside this file. Preview is read-only.

    python3 src/articubot_one/scripts/u-blox/dragger_f9p_reset.py secondary
    python3 src/articubot_one/scripts/u-blox/dragger_f9p_reset.py secondary --apply
    python3 src/articubot_one/scripts/u-blox/dragger_f9p_reset.py secondary --verify

Use main or both instead of secondary as needed. Apply saves a JSON backup,
deletes non-serial BBR and flash overrides, then issues a controlled restart.
This resets configuration, not navigation history or firmware. Wait for USB
to return and verify before starting ROS, which changes the RAM settings.
"""
import argparse
import json
import os
from pathlib import Path
import struct
import sys
import tempfile
import termios
import contextlib
import errno

from dragger_usb_serial import (DELETE, DEVICES, GET, KEYS, Nak, checksum,
                                descriptor, exchange, port)

PATHS = {"main": "/dev/ttyGPS_MAIN", "secondary": "/dev/ttyGPS_SEC"}
LAYERS = {0: "RAM", 1: "BBR", 2: "FLASH", 7: "DEFAULT"}
WIDTH = {1: 1, 2: 1, 3: 2, 4: 4, 5: 8}


def read_layer(fd, layer):
    values = {}
    while True:
        header = struct.pack("<BBH", 0, layer, len(values))
        try:
            data = exchange(fd, GET, header + b"\xff\xff\xff\x0f")
        except Nak:
            # The wildcard poll ends with NAK, including on an empty layer.
            if not values and layer != 1:
                raise
            return values
        if data[:4] != b"\x01" + header[1:]:
            raise ValueError("Unexpected VALGET page")
        if len(data) == 4:
            return values
        i = 4
        while i < len(data):
            key, = struct.unpack_from("<I", data, i)
            i += 4
            size = WIDTH.get(key >> 28)
            if not size or i + size > len(data) or key in values:
                raise ValueError(f"Invalid VALGET entry {key:#010x}")
            values[key] = data[i:i+size]
            i += size


def inspect(fd, path):
    uid = exchange(fd, b"\x27\x03")[4:].hex()
    if uid != DEVICES[path] or descriptor(fd) != uid:
        raise RuntimeError(f"{path}: unexpected chip or Linux USB serial ({uid})")
    if b"MOD=ZED-F9P" not in exchange(fd, b"\x0a\x04"):
        raise RuntimeError("Expected ZED-F9P")
    print(path, uid)
    layers = {n: read_layer(fd, n) for n in LAYERS}
    serial = uid.encode().ljust(32, b"\0")
    for n in (0, 1, 2):
        for i, key in enumerate(KEYS):
            if n == 1 and key not in layers[n]:
                continue
            if layers[n].get(key) != serial[i*8:i*8+8]:
                raise RuntimeError(f"Unexpected USB serial in {LAYERS[n]}")
    return layers


def changes(layers):
    ram, defaults = layers[0], layers[7]
    if not defaults or defaults.keys() != ram.keys():
        raise RuntimeError("Incomplete RAM/default comparison. Check the receiver audit.")
    return sorted(k for k in ram if k not in KEYS and ram[k] != defaults[k])


def reset(fd, path, layers):
    with tempfile.NamedTemporaryFile(mode="w", dir=Path.home(), delete=False,
                                     prefix=f"f9p-{DEVICES[path]}-", suffix=".json") as out:
        json.dump({LAYERS[n]: {f"{k:#010x}": v.hex() for k, v in layer.items()}
                   for n, layer in layers.items()}, out, indent=2)
    print("Pre-reset backup:", out.name, flush=True)
    for n in (1, 2):
        keys = sorted(layers[n].keys() - set(KEYS))
        for i in range(0, len(keys), 64):
            batch = keys[i:i+64]
            payload = struct.pack(f"<BBH{len(batch)}I", 0, 1 << n, 0, *batch)
            exchange(fd, DELETE, payload)
        if keys and read_layer(fd, n) != {k: v for k, v in layers[n].items() if k in KEYS}:
            raise RuntimeError(f"{LAYERS[n]} deletion verification failed")
    # CFG-RST: navBbrMask=0 (retain navigation history), resetMode=1.
    # USB can disconnect before an ACK is returned. Verify on reconnection.
    body = struct.pack("<BBHHBB", 6, 4, 4, 0, 1, 0)
    packet = b"\xb5\x62" + body + checksum(body)
    if os.write(fd, packet) != len(packet):
        raise OSError("Short reset write")
    print("Restart requested. Wait for USB and run --verify before ROS starts.")


@contextlib.contextmanager
def reset_port(path):
    # A restarting USB receiver may disappear before tty settings are restored.
    finished = False
    try:
        with port(path) as fd:
            yield fd
            finished = True
    except termios.error as error:
        if not finished or error.args[0] not in (errno.EIO, errno.ENODEV):
            raise


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("receiver", choices=[*PATHS, "both"])
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--apply", action="store_true", help="delete saved overrides and restart")
    mode.add_argument("--verify", action="store_true", help="check defaults without writing")
    args = parser.parse_args()
    failed = False
    for name, path in PATHS.items():
        if args.receiver not in (name, "both"):
            continue
        with reset_port(path) as fd:
            layers = inspect(fd, path)
            diff = changes(layers)
            print(f"RAM differences from defaults excluding USB serial: {len(diff)}")
            for key in diff:
                print(f"  {key:#010x} {layers[0][key].hex()} -> {layers[7][key].hex()}")
            saved = False
            for n in (1, 2):
                keys = sorted(layers[n].keys() - set(KEYS))
                print(LAYERS[n], "overrides to delete:", len(keys), *(hex(k) for k in keys))
                saved |= bool(keys)
            if args.apply:
                reset(fd, path, layers)
            elif args.verify:
                print("FAIL" if saved or diff else "PASS")
                failed |= saved or bool(diff)
            else:
                print("Preview only. USB serial retained. No changes made.")
    return int(failed)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, ValueError, RuntimeError, Nak, struct.error, termios.error) as exc:
        sys.exit(f"Stopped: {type(exc).__name__}: {exc}")
