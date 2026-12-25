"""
Created by OpenAI GPT-6 (Codex) on 2026-12-22. This code was generated
by AI and likely has not been reviewed by a human.

Check frame detection and the full receive-only telemetry sweep on a Linux PTY.

    PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest test/test_telemetry_radio_capture.py

The tests use a virtual UART and temporary files. Expect valid frames to be
counted, damaged frames ignored and the original serial settings restored.
"""

import importlib.util
import json
import os
from pathlib import Path
import pty
import select
import subprocess
import sys
import termios
import threading


SCRIPT = Path(__file__).resolve().parents[1] / 'scripts/u-blox/telemetry_radio_capture.py'
SPEC = importlib.util.spec_from_file_location('telemetry', SCRIPT)
radio = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(radio)


def test_protocols():
    assert radio.crc24q(b'123456789') == 0xcde703
    assert radio.mav_crc(b'123456789') == 0x6f91
    # Short synthetic RTCM payloads exercise message and station bit offsets.
    packets = [bytes.fromhex(s) for s in ('d3000343202a', 'd30003fe8000')]
    packets = [p + radio.crc24q(p).to_bytes(3, 'big') for p in packets]
    packets += [b'$GPGLL,4916.45,N,12311.12,W,225444,A,*1D', bytes.fromhex('b5620a0400000e34')]
    for frame in ('fe0901010100000000000203000403', 'fd090000010101000000000000000203000403'):
        p = bytes.fromhex(frame)
        packets.append(p + radio.mav_crc(p[1:] + bytes([50])).to_bytes(2, 'little'))
    bad = b''.join(p[:-1] + bytes([p[-1] ^ 1]) for p in packets)
    assert not radio.analyze(bad)['frames']
    result = radio.analyze(b'\xd3\x03\xff' + bad + b''.join(packets))
    assert result['frames'] == {'RTCM3': 2, 'NMEA': 1, 'UBX': 1, 'MAVLink1': 1, 'MAVLink2': 1}
    assert result['rtcm_stations'] == {42: 1}
    assert 'RTCM3/4072.0' in result['messages']


def test_uart_sweep(tmp_path):
    master, slave = pty.openpty()
    old = termios.tcgetattr(slave)
    stop = threading.Event()
    packet = bytes.fromhex('b5620a0400000e34')

    def feed():
        while not stop.wait(.005):
            if not termios.tcgetattr(slave)[3] & termios.ECHO:
                os.write(master, packet[:3])
                os.write(master, packet[3:])

    thread = threading.Thread(target=feed)
    thread.start()
    try:
        subprocess.run([sys.executable, str(SCRIPT), '--port', os.ttyname(slave),
                        '--seconds', '0.12', '--output', str(tmp_path)], check=True, timeout=15)
        assert termios.tcgetattr(slave) == old
        assert not select.select([master], [], [], 0)[0]
    finally:
        stop.set()
        thread.join()
        os.close(master)
        os.close(slave)
    folder, = tmp_path.iterdir()
    samples = json.loads((folder / 'summary.json').read_text())['samples']
    assert tuple(map(int, samples)) == radio.RATES
    for baud, sample in samples.items():
        raw = (folder / f'{baud}.bin').read_bytes()
        assert packet in raw
        assert sample['bytes'] == len(raw)
        assert sample['frames']['UBX'] == raw.count(packet)
