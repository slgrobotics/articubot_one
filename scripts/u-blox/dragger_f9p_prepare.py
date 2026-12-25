#!/usr/bin/env python3
"""
Created by OpenAI GPT-6 (Codex) on 2026-12-25. This code was generated
by AI and likely has not been reviewed by a human.

Disable I2C NMEA in RAM before the two Dragger libusb drivers start.

ublox_dgnss 0.7.5 lacks CFG_I2COUTPROT_NMEA. Use the Linux serial ports
while still bound to cdc_acm and release both before the driver processes
claim USB. The other output protocols are set by dragger.gps.launch.py.
"""
from contextlib import ExitStack
import struct
import sys

from dragger_usb_serial import DEVICES, GET, SET, Nak, descriptor, exchange, port

I2C_NMEA = 0x10720002


def read_nmea(fd):
    reply = exchange(fd, GET, struct.pack("<II", 0, I2C_NMEA))
    if len(reply) != 9 or reply[:8] != struct.pack("<II", 1, I2C_NMEA):
        raise ValueError("Unexpected I2C NMEA RAM readback")
    return reply[8]


def prepare():
    with ExitStack() as stack:
        receivers = {}
        for path, expected in DEVICES.items():
            fd = stack.enter_context(port(path))
            if descriptor(fd) != expected or exchange(fd, b"\x27\x03")[4:].hex() != expected:
                raise RuntimeError(f"{path}: expected Dragger F9P {expected}")
            receivers[path] = fd

        for path, fd in receivers.items():
            if read_nmea(fd):
                try:
                    # CFG-VALSET v0, layer mask 1 (RAM only), logical false.
                    exchange(fd, SET, struct.pack("<BBBBIB", 0, 1, 0, 0, I2C_NMEA, 0))
                except TimeoutError:
                    print(f"{path}: missing VALSET ACK, checking RAM", flush=True)
                if read_nmea(fd):
                    raise RuntimeError(f"{path}: I2C NMEA still enabled")
            print(f"{path}: verified CFG_I2COUTPROT_NMEA=0 in RAM", flush=True)


if __name__ == "__main__":
    try:
        prepare()
    except (OSError, RuntimeError, ValueError, Nak) as exc:
        sys.exit(f"F9P preparation failed: {exc}. Stop other GPS clients. "
                 "If ttyGPS ports are missing, run dragger_usb_rebind.sh before relaunching.")
