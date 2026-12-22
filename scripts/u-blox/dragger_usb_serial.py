#!/usr/bin/env python3
"""
Set each Dragger ZED-F9P USB serial string to its unique chip ID.

Stop both GPS drivers and check that /dev/ttyGPS_MAIN and /dev/ttyGPS_SEC
are available. Run from Dragger's ROS workspace root with fuser installed.
Preview is the default and makes no changes.

    python3 src/articubot_one/scripts/u-blox/dragger_usb_serial.py preview

Review the proposed serials. The program command checks both chip IDs against
DEVICES before writing only the USB serial fields in FLASH and battery-backed
RAM (BBR) as needed. It refuses to overwrite an unexpected serial.

    python3 src/articubot_one/scripts/u-blox/dragger_usb_serial.py program

After programming, remove USB and external power from both receivers, then
reconnect them and run the read-only check.

    python3 src/articubot_one/scripts/u-blox/dragger_usb_serial.py verify

Expect PASS for each receiver when Linux, RAM and FLASH match its chip ID.
BBR may return no value after a power cycle. A conflicting value fails verification.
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

DEVICES = {"/dev/ttyGPS_MAIN": "d84cb288de", "/dev/ttyGPS_SEC": "bc405281dc"}
KEYS = tuple(range(0x50650015, 0x50650019))
SET = b"\x06\x8a"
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
            if msg == SET:
                if kind == b"\x05\x01" and body == SET:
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


def run(mode):
    with contextlib.ExitStack() as stack:
        pending = []
        failed = False
        for path, expected in DEVICES.items():
            print(path, flush=True)
            fd = stack.enter_context(port(path))
            uid = exchange(fd, b"\x27\x03")
            if len(uid) != 9 or uid[4:].hex() != expected:
                raise RuntimeError("Unexpected chip ID " + uid[4:].hex())
            target = uid[4:].hex().encode("ascii").ljust(32, b"\0")
            usb = descriptor(fd)
            print(f"  chip={expected}  Linux USB serial={usb!r}")
            values = [read_serial(fd, layer) for layer in range(3)]
            for name, val in zip(("RAM", "BBR", "FLASH"), values):
                print(" ", name, "NAK (no value returned)" if val is None else repr(val.rstrip(bytes(1))))
            if mode == "verify":
                ram, bbr, flash = values
                ok = (usb == expected and ram == flash == target
                      and bbr in (None, target))
                print("  PASS" if ok else "  FAIL")
                failed |= not ok
                continue
            if usb not in ("", expected) or any(v not in (None, bytes(32), target) for v in values):
                raise RuntimeError("Unexpected existing serial. Refusing to overwrite.")
            if values[2] == target and values[1] in (None, target):
                print("  Already saved in FLASH.")
                continue
            mask = (2 if values[1] != target else 0) | (4 if values[2] != target else 0)
            if mask:
                pending.append((path, fd, target, mask))
                print("  Planned serial write:", expected, "layers:", {2:"BBR",4:"FLASH",6:"BBR + FLASH"}[mask])
            else:
                print("  Already saved.")
        if failed:
            raise RuntimeError("Post-boot verification failed")
        if mode != "program":
            return
        for path, fd, target, mask in pending:
            print("Programming", path, flush=True)
            payload = bytes([0, mask, 0, 0]) + b"".join(
                struct.pack("<I8s", k, target[i*8:i*8+8]) for i, k in enumerate(KEYS))
            exchange(fd, SET, payload)
            for layer in (2, 1):
                if read_serial(fd, layer) != target:
                    raise RuntimeError(path + " saved serial readback failed in layer " + str(layer))
            print("  FLASH and BBR readback passed")
        print("Power-cycle both receivers, then run verify.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["preview", "program", "verify"], default="preview", nargs="?")
    try:
        run(parser.parse_args().mode)
    except (OSError, RuntimeError, Nak) as exc:
        raise SystemExit(f"Stopped: {type(exc).__name__}: {exc}. Run preview to inspect current state.")
