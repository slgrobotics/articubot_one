#!/usr/bin/env python3
"""
Created by OpenAI GPT-6 (Codex) on 2026-12-25. This code was generated
by AI and likely has not been reviewed by a human.

Disable I2C NMEA output on both Dragger F9Ps. Default to read-only preview.

Stop GPS drivers before use. After --apply, power-cycle both receivers
and run --verify before starting ROS. Repeat after a factory reset.

sudo src/articubot_one/scripts/u-blox/dragger_usb_rebind.sh
    Checking 1546:01a9 receivers for cdc_acm recovery
    /dev/ttyGPS_MAIN expected serial d84cb288de
    /dev/ttyGPS_SEC expected serial bc405281dc
    d84cb288de on 1-1.1:1.0 (/dev/bus/usb/001/010)
    bc405281dc on 1-1.2:1.0 (/dev/bus/usb/001/011)
    Binding 1-1.1:1.0 to cdc_acm
    Binding 1-1.2:1.0 to cdc_acm
    OK /dev/ttyGPS_MAIN -> /dev/ttyACM1 (d84cb288de)
    OK /dev/ttyGPS_SEC -> /dev/ttyACM2 (bc405281dc)

python3 src/articubot_one/scripts/u-blox/dragger_f9p_prepare.py --preview
    /dev/ttyGPS_MAIN CFG_I2COUTPROT_NMEA RAM=0 BBR=NAK FLASH=NAK
    /dev/ttyGPS_SEC CFG_I2COUTPROT_NMEA RAM=0 BBR=NAK FLASH=NAK
    Preview only. No changes made.

python3 src/articubot_one/scripts/u-blox/dragger_f9p_prepare.py --ram
    /dev/ttyGPS_MAIN CFG_I2COUTPROT_NMEA RAM=0 BBR=NAK FLASH=NAK
    /dev/ttyGPS_SEC CFG_I2COUTPROT_NMEA RAM=0 BBR=NAK FLASH=NAK
    /dev/ttyGPS_MAIN already configured, no write needed
    /dev/ttyGPS_SEC already configured, no write needed
    PASS: RAM only. Saved settings unchanged.

python3 src/articubot_one/scripts/u-blox/dragger_f9p_prepare.py --apply
    /dev/ttyGPS_MAIN CFG_I2COUTPROT_NMEA RAM=0 BBR=NAK FLASH=NAK
    /dev/ttyGPS_SEC CFG_I2COUTPROT_NMEA RAM=0 BBR=NAK FLASH=NAK
    /dev/ttyGPS_MAIN writing zero to BBR FLASH
    /dev/ttyGPS_MAIN CFG_I2COUTPROT_NMEA RAM=0 BBR=0 FLASH=0
    /dev/ttyGPS_SEC writing zero to BBR FLASH
    /dev/ttyGPS_SEC CFG_I2COUTPROT_NMEA RAM=0 BBR=0 FLASH=0
    PASS: RAM, BBR and FLASH. Power-cycle both receivers and run --verify.

python3 src/articubot_one/scripts/u-blox/dragger_f9p_prepare.py --verify
    /dev/ttyGPS_MAIN CFG_I2COUTPROT_NMEA RAM=0 BBR=NAK FLASH=0
    /dev/ttyGPS_SEC CFG_I2COUTPROT_NMEA RAM=0 BBR=NAK FLASH=0
    PASS: RAM and FLASH disabled, no conflicting BBR value.

"""
import argparse
from contextlib import ExitStack
import struct
import sys

from dragger_usb_serial import DEVICES, GET, SET, Nak, descriptor, exchange, port

I2C_NMEA = 0x10720002
LAYERS = ("RAM", "BBR", "FLASH")  # VALGET layer index, VALSET bit position


def read_nmea(fd, layer):
    try:
        reply = exchange(fd, GET, struct.pack("<BBHI", 0, layer, 0, I2C_NMEA))
    except Nak:
        if layer == 0:
            raise
        return None  # No saved value returned for this layer.
    if (len(reply) != 9 or reply[:8] != struct.pack("<BBHI", 1, layer, 0, I2C_NMEA)
            or reply[8] not in (0, 1)):
        raise ValueError(f"Unexpected I2C NMEA {LAYERS[layer]} readback")
    return reply[8]


def inspect_layers(fd, path):
    values = [read_nmea(fd, i) for i in range(len(LAYERS))]
    print(path, "CFG_I2COUTPROT_NMEA", *(
        f"{name}={value if value is not None else 'NAK'}"
        for name, value in zip(LAYERS, values)))
    return values


def prepare(mode):
    with ExitStack() as stack:
        receivers = {}
        # Check both identities and read both configurations before any write.
        for path, expected in DEVICES.items():
            fd = stack.enter_context(port(path))
            if (descriptor(fd) != expected or exchange(fd, b"\x27\x03")[4:].hex() != expected
                    or b"MOD=ZED-F9P" not in exchange(fd, b"\x0a\x04")):
                raise RuntimeError(f"{path}: expected Dragger F9P {expected}")
            receivers[path] = fd, inspect_layers(fd, path)

        failed = []
        for path, (fd, values) in receivers.items():
            if mode == "preview":
                continue
            if mode in ("ram", "apply"):
                layers = range(1 if mode == "ram" else 3)
                mask = sum(1 << i for i in layers if values[i] != 0)
                if mask:
                    print(path, "writing zero to", *(LAYERS[i] for i in layers if mask & (1 << i)))
                    try:
                        exchange(fd, SET, struct.pack("<BBBBIB", 0, mask, 0, 0, I2C_NMEA, 0))
                    except TimeoutError:
                        print(f"{path}: missing VALSET ACK, checking readback")
                    values = inspect_layers(fd, path)
                else:
                    print(path, "already configured, no write needed")

            ram, bbr, flash = values
            # Battery-backed RAM can be empty after a complete power loss.
            allowed_bbr = (0, None) if mode == "verify" else (0,)
            if ram != 0 or (mode != "ram" and (flash != 0 or bbr not in allowed_bbr)):
                failed.append(path)

        if failed:
            raise RuntimeError("I2C NMEA verification failed on " + ", ".join(failed))
        print({"preview": "Preview only. No changes made.",
               "ram": "PASS: RAM only. Saved settings unchanged.",
               "apply": "PASS: RAM, BBR and FLASH. Power-cycle both receivers and run --verify.",
               "verify": "PASS: RAM and FLASH disabled, no conflicting BBR value."}[mode])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    for mode, help_text in (
        ("preview", "read all layers without writing (default)"),
        ("ram", "disable temporarily in RAM only"),
        ("apply", "disable in RAM, BBR and FLASH and check readback"),
        ("verify", "check persistent settings after power cycling without writing"),
    ):
        modes.add_argument("--" + mode, dest="mode", action="store_const", const=mode,
                           help=help_text)
    parser.set_defaults(mode="preview")
    try:
        prepare(parser.parse_args().mode)
    except (OSError, RuntimeError, ValueError, Nak) as exc:
        sys.exit(f"F9P preparation failed: {exc}. Check both receivers with --preview. "
                 "If ttyGPS ports are missing, stop GPS drivers and run dragger_usb_rebind.sh.")
