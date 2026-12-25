#!/usr/bin/env python3
"""
Created by OpenAI GPT-6 (Codex) on 2026-12-22. This code was generated
by AI and likely has not been reviewed by a human.

Compare Dragger's secondary F9P UART2 RTCM input at eight baud rates.

Stop GPS bringup, keep Dragger stationary and leave the telemetry radio on.
From the ROS workspace root, omit --run for a read-only preflight.

    python3 -u src/articubot_one/scripts/u-blox/dragger_radio_baud.py --run

The RAM-only sweep temporarily disrupts the moving-base link. Look for
parsed RTCM3 messages and verify the original rate before restarting GPS.
"""
import argparse
import contextlib
import fcntl
import os
from pathlib import Path
import select
import signal
import struct
import subprocess
import termios
import time
import tty

DEVICES = {"/dev/ttyGPS_MAIN": "d84cb288de", "/dev/ttyGPS_SEC": "bc405281dc"}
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


PATH = "/dev/ttyGPS_SEC"
BAUD = 0x40530001
RATES = (9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600)
SETTLE_SECONDS = 3
SAMPLE_SECONDS = 30


def read_key(fd, key, size):
    reply = exchange(fd, GET, struct.pack("<II", 0, key))
    if len(reply) != 8 + size or reply[:8] != struct.pack("<II", 1, key):
        raise ValueError("Unexpected RAM readback")
    return int.from_bytes(reply[8:], "little")


def change(fd, baud):
    # VALSET version 0, layer mask 1 (RAM only), one UART2 key.
    exchange(fd, SET, struct.pack("<BBBBII", 0, 1, 0, 0, BAUD, baud))
    if read_key(fd, BAUD, 4) != baud:
        raise RuntimeError(f"UART2 failed readback at {baud}")


def counters(fd):
    p = exchange(fd, b"\x0a\x36")
    if len(p) < 8 or len(p) != 8 + 40*p[1] or 5 not in p[4:8]:
        raise ValueError("Unsupported MON-COMMS layout or RTCM3 counter missing")
    index = p[4:8].index(5)
    for pos in range(8, len(p), 40):
        if struct.unpack_from("<H", p, pos)[0] == 0x0201:
            rx, errors = struct.unpack_from("<I2xH", p, pos+12)
            rtcm = struct.unpack_from("<H", p, pos+20+2*index)[0]
            skipped = struct.unpack_from("<I", p, pos+36)[0]
            return rx, skipped, rtcm, errors
    raise ValueError("Physical UART2 (0x0201) missing")


def delta(start, end):
    values = [(b-a) % (1 << bits) for a,b,bits in zip(start,end,(32,32,16,16))]
    if values[0] > 2000000 or values[1] > 2000000 or values[2] > 30000:
        raise RuntimeError("Counter reset suspected")
    return values


def sweep(fd, original):
    changed = False
    try:
        print("  Baud    RX bytes    Skipped   RTCM3   Overruns")
        for rate in RATES:
            if read_key(fd, BAUD, 4) != rate:
                changed = True
                change(fd, rate)
            time.sleep(SETTLE_SECONDS)
            start = counters(fd)
            time.sleep(SAMPLE_SECONDS)
            rx, skipped, msgs, errors = delta(start, counters(fd))
            print(f"{rate:6} {rx:11} {skipped:10} {msgs:7} {errors:10}")
    finally:
        if changed:
            for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
                signal.signal(sig, signal.SIG_IGN)
            print(f"Restoring UART2 to {original} baud")
            change(fd, original)
            print(f"Verified restored UART2 = {original} baud")


def interrupt(*_):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", action="store_true", help="perform the temporary baud sweep")
    args = parser.parse_args()
    print(f"run={args.run} port={PATH} chip={DEVICES[PATH]} rates={RATES} settle={SETTLE_SECONDS}s sample={SAMPLE_SECONDS}s")
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, interrupt)
    with port(PATH) as fd:
        if descriptor(fd) != DEVICES[PATH] or exchange(fd,b"\x27\x03")[4:].hex() != DEVICES[PATH]:
            raise RuntimeError("Secondary identity mismatch")
        if read_key(fd, 0x10750004, 1) != 1:
            raise RuntimeError("RTCM3 input disabled on UART2")
        original = read_key(fd, BAUD, 4)
        print(f"Verified secondary. UART2 = {original} baud, RTCM3 input enabled")
        print("Initial RX, skipped, RTCM3, overruns:", counters(fd))
        if args.run:
            sweep(fd, original)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit("Interrupted")
    except (OSError, ValueError, RuntimeError, Nak) as exc:
        raise SystemExit(f"Stopped: {exc}. Verify UART2 with a read-only run before resuming.")
