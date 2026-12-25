#!/usr/bin/env python3
"""
Created by OpenAI GPT-6 (Codex) on 2026-12-21. This code was generated
by AI and likely has not been reviewed by a human.

Preview, program or verify one ZED-F9P USB serial string.

Stop the GPS driver and select a free Linux USB serial port. Without --serial,
use the receiver's own chip ID. Preview is read-only and is the default.

    python3 dragger_usb_serial.py --port /dev/ttyACM1
    python3 dragger_usb_serial.py program --port /dev/ttyACM1 --serial rover
    python3 dragger_usb_serial.py program --port /dev/ttyACM2 --serial moving_base

Program replaces the selected receiver's saved serial. Power-cycle the board,
check its port again, then use verify with the same target serial.
"""

import argparse
import contextlib
import fcntl
import os
from pathlib import Path
import select
import struct
import subprocess
import termios
import time
import tty

# Used by the Dragger reset and moving-base tools only, not by this CLI.
DEVICES = {"/dev/ttyGPS_MAIN": "d84cb288de", "/dev/ttyGPS_SEC": "bc405281dc"}
KEYS = tuple(range(0x50650015, 0x50650019))
SET = b"\x06\x8a"
DELETE = b"\x06\x8c"
GET = b"\x06\x8b"


class Nak(Exception):
    pass


def checksum(data):
    a = b = 0
    for x in data:
        a = (a+x) & 255
        b = (b+a) & 255
    return bytes([a,b])


def exchange(fd, msg, payload=b""):
    packet = msg + struct.pack("<H", len(payload)) + payload
    wire = b"\xb5\x62" + packet + checksum(packet)
    if os.write(fd, wire) != len(wire):
        raise IOError("Incomplete request")
    end = time.monotonic() + 6
    buf = b""
    while time.monotonic() < end:
        if not select.select([fd], [], [], 0.25)[0]:
            continue
        data = os.read(fd, 8192)
        if not data:
            raise IOError("USB disconnected")
        buf += data
        while True:
            i = buf.find(b"\xb5\x62")
            if i < 0:
                buf = buf[-1:]
                break
            buf = buf[i:]
            if len(buf) < 6:
                break
            n = 8 + int.from_bytes(buf[4:6], "little")
            if len(buf) < n:
                break
            if checksum(buf[2:n-2]) != buf[n-2:n]:
                buf = buf[1:]
                continue
            kind, body, buf = buf[2:4], buf[6:n-2], buf[n:]
            if kind == b"\x05\x00" and body == msg:
                raise Nak(msg.hex())
            if msg in (SET, DELETE):
                if kind == b"\x05\x01" and body == msg:
                    return
            elif kind == msg:
                return body
    raise TimeoutError("No reply for UBX " + msg.hex())


@contextlib.contextmanager
def port(path):
    if subprocess.run(["fuser", "-s", path]).returncode != 1:
        raise RuntimeError(path + " busy or fuser failed")
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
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


def descriptor(fd):
    dev = os.fstat(fd).st_rdev
    node = Path(f"/sys/dev/char/{os.major(dev)}:{os.minor(dev)}").resolve()
    for parent in node.parents:
        if (parent / "idVendor").exists():
            ids = [(parent / key).read_text().strip() for key in ("idVendor", "idProduct")]
            if ids != ["1546", "01a9"]:
                raise RuntimeError("Unexpected USB device " + str(ids))
            serial = parent / "serial"
            return serial.read_text().strip() if serial.exists() else ""
    raise RuntimeError("No USB parent found")


def read_serial(fd, layer):
    request = struct.pack("<BBH4I", 0, layer, 0, *KEYS)
    try:
        data = exchange(fd, GET, request)
    except Nak:
        if layer == 0:
            raise
        return None
    if data[:4] != bytes([1, layer, 0, 0]) or (len(data)-4) % 12:
        raise RuntimeError("Unexpected VALGET response")
    parts = dict(struct.iter_unpack("<I8s", data[4:]))
    if set(parts) != set(KEYS):
        raise RuntimeError("Partial serial string in layer " + str(layer))
    return b"".join(parts[k] for k in KEYS)


def serial_string(value):
    if not 1 <= len(value) <= 32 or not value.isascii() or not value.isprintable():
        raise argparse.ArgumentTypeError("use 1 to 32 printable ASCII characters")
    if value != value.strip():
        raise argparse.ArgumentTypeError("avoid leading or trailing whitespace")
    return value


def run(mode, path, serial=None):
    with port(path) as fd:
        usb = descriptor(fd)
        if b"MOD=ZED-F9P" not in exchange(fd, b"\x0a\x04"):
            raise RuntimeError("Expected a ZED-F9P")
        uid = exchange(fd, b"\x27\x03")
        if len(uid) != 9:
            raise RuntimeError("Invalid SEC-UNIQID response")
        chip = uid[4:].hex()
        expected = chip if serial is None else serial
        target = expected.encode("ascii").ljust(32, b"\0")
        print(f"{path}  chip={chip}  Linux USB serial={usb!r}  target={expected!r}")
        ram, bbr, flash = [read_serial(fd, layer) for layer in range(3)]
        for name, value in (("RAM", ram), ("BBR", bbr), ("FLASH", flash)):
            print(" ", name, "NAK (no value returned)" if value is None else repr(value.rstrip(bytes(1))))
        if mode == "verify":
            if usb != expected or ram != target or flash != target or bbr not in (None, target):
                raise RuntimeError("FAIL: post-boot serial mismatch")
            print("PASS")
            return

        # BBR can be empty after a full power cycle. Avoid rewriting it
        # when flash already contains the desired serial.
        mask = 4 if flash != target else 0
        if bbr != target and (bbr is not None or mask):
            mask |= 2
        if not mask:
            print("Already saved. No write needed.")
            if ram != target or usb != expected:
                print("Power-cycle the receiver and verify.")
            return
        layers = {2: "BBR", 4: "FLASH", 6: "BBR + FLASH"}[mask]
        print(f"Planned serial write: {expected!r} to {layers}")
        if mode == "preview":
            print("Preview only. No changes made.")
            return
        payload = bytes([0, mask, 0, 0]) + b"".join(
            struct.pack("<I8s", key, target[i*8:i*8+8]) for i, key in enumerate(KEYS))
        exchange(fd, SET, payload)
        for layer in (2, 1):
            if read_serial(fd, layer) != target:
                raise RuntimeError(f"Saved serial readback failed in layer {layer}")
        print("FLASH and BBR readback passed. Power-cycle the receiver and verify.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("mode", choices=["preview", "program", "verify"], default="preview", nargs="?")
    parser.add_argument("--port", required=True, help="one receiver, e.g. /dev/ttyGPS_MAIN")
    parser.add_argument("--serial", type=serial_string, help="target USB serial (default: chip ID)")
    args = parser.parse_args()
    try:
        run(args.mode, args.port, args.serial)
    except (OSError, RuntimeError, Nak, ValueError) as exc:
        raise SystemExit(f"Stopped: {type(exc).__name__}: {exc}. Run preview to inspect current state.")
