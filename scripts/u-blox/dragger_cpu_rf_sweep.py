"""
Created by OpenAI GPT-6 (Codex) on 2026-12-29. This code was generated
by AI and likely has not been reviewed by a human.

Compare both F9Ps across Dragger's ten CPU frequencies with dragger_mon_rf.py.

Stop GPS drivers, rebind USB if needed and keep the antenna setup stationary.
From ~/robot_ws on Dragger, allow about 21 minutes for the sweep.

    sudo python3 -u src/articubot_one/scripts/u-blox/dragger_cpu_rf_sweep.py

Use --shuffle or --reverse to change the ascending order. Requires vcgencmd.
Add --check to exercise the CPU limits and telemetry without accessing either GPS.
Expect two rows per frequency and a verified restoration of the original CPU
limits. The governor stays unchanged. Each run saves raw logs and a comparison
in a new cpu-rf-* directory. Ctrl-C stops the test and restores the limits.
"""
import argparse
import csv
from datetime import datetime, timezone
import random
from statistics import median
from typing import NamedTuple
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import tempfile
import time

POLICY = Path('/sys/devices/system/cpu/cpufreq/policy0')
MONITOR = Path(__file__).resolve().with_name('dragger_mon_rf.py')
RATES = range(1500000, 2400001, 100000)
DEVICES = ('/dev/ttyGPS_MAIN', '/dev/ttyGPS_SEC')
SIGNALS = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)


def read(name):
    return (POLICY / ('scaling_' + name)).read_text().strip()


def limits():
    return int(read('min_freq')), int(read('max_freq'))


def set_limits(low, high):
    # Effective limits can lag a write. Always submit both requests, even
    # during recovery when a previous request may still be pending.
    changes = [('min_freq', low), ('max_freq', high)]
    if low > limits()[1]:
        changes.reverse()
    for name, value in changes:
        (POLICY / ('scaling_' + name)).write_text(f'{value}\n')
        deadline = time.monotonic() + 3
        while int(read(name)) != value and time.monotonic() < deadline:
            time.sleep(0.05)
    actual = limits()
    if actual != (low, high):
        raise RuntimeError(f'CPU limits requested={(low, high)} observed={actual} kHz '
                           f'current={read("cur_freq")} kHz')


class Sample(NamedTuple):
    policy_mhz: float
    arm_mhz: float
    core_mhz: float
    temp_c: float
    throttled: str


def firmware(*command):
    try:
        result = subprocess.run(['vcgencmd', *command], capture_output=True,
                                text=True, timeout=2, check=True)
    except subprocess.SubprocessError as error:
        raise RuntimeError(f'vcgencmd {command} failed: {error}') from error
    key, sep, value = result.stdout.strip().partition('=')
    if not sep:
        raise ValueError(f'Unexpected vcgencmd response: {key}')
    return value


def sample():
    return Sample(int(read('cur_freq')) / 1000,
                  int(firmware('measure_clock', 'arm')) / 1e6,
                  int(firmware('measure_clock', 'core')) / 1e6,
                  float(firmware('measure_temp').split("'")[0]),
                  hex(int(firmware('get_throttled'), 0)))


def clock_row(mhz, samples):
    def triple(values):
        return f'{min(values):.1f}/{median(values):.1f}/{max(values):.1f}'

    masks = ','.join(dict.fromkeys(row.throttled for row in samples))
    return (f'{mhz:4} {len(samples):4} {triple([r.arm_mhz for r in samples]):>22} '
            f'{triple([r.core_mhz for r in samples]):>22} '
            f'{triple([r.temp_c for r in samples]):>16}  {masks}')


def measure(log):
    observed = []
    with log.open('w') as output, log.with_suffix('.csv').open('w', newline='') as data:
        writer = csv.writer(data)
        writer.writerow(['utc', *Sample._fields])
        child = subprocess.Popen([sys.executable, '-u', str(MONITOR)],
                                 stdout=output, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic() + 240
            while child.poll() is None:
                start = time.monotonic()
                stamp = datetime.now(timezone.utc).isoformat()
                observed.append(sample())
                writer.writerow([stamp, *observed[-1]])
                data.flush()
                if time.monotonic() > deadline:
                    raise TimeoutError(f'Monitor timed out. See {log}')
                time.sleep(max(0, start + 1 - time.monotonic()))
            if child.returncode or not observed:
                raise RuntimeError(f'Monitor exited with {child.returncode}. See {log}')
        finally:
            if child.poll() is None:
                child.terminate()
                try:
                    child.wait(5)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()
    return observed


def summary(report, device):
    nav = report.split(device + ': ', 1)[1].split('\n/dev/', 1)[0]
    rf = report.split(device + ' SEC-SIG {', 1)[1]
    jam = re.search(r'Jamming digest: (\d+) warning/critical samples out of (\d+)', rf)
    if not jam:
        raise ValueError('Missing jamming digest')

    def middle(value):
        return '-' if value == 'unavailable' else value.split('/')[1]

    def metric(label):
        return middle(nav.split(label, 1)[1].split()[0])

    bands = []
    for block in (0, 1):
        line = report.split(f'\n{device} {block} ', 1)[1].splitlines()[0]
        bands.append([middle(v) for v in line.split()[1:4]])
    noise, agc, cw = ('/'.join(pair) for pair in zip(*bands))
    cno = metric('All nonzero satellite C/N0 min/median/max (dB-Hz):')
    hacc = metric('hacc min/median/max:')
    warnings = '/'.join(jam.groups()) if int(jam[2]) else 'N/A'
    return f'{device.split("_")[-1]:<5} {cno:>5} {hacc:>6} {noise:>12} {agc:>12} {cw:>12} {warnings:>8}'


def interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='test CPU limits and Pi telemetry without GPS')
    order = parser.add_mutually_exclusive_group()
    order.add_argument('--reverse', action='store_true', help='run from 2400 down to 1500 MHz')
    order.add_argument('--shuffle', action='store_true', help='randomize the ten frequencies')
    args = parser.parse_args()
    rates = list(RATES)
    if args.reverse:
        rates.reverse()
    if args.shuffle:
        random.shuffle(rates)
    print(f'check={args.check} reverse={args.reverse} shuffle={args.shuffle}')
    original = limits()
    governor = read('governor')
    available = set(map(int, read('available_frequencies').split()))
    print(f'policy={POLICY} governor={governor} original_kHz={original}')
    print(f'monitor={MONITOR} rates_MHz={[v // 1000 for v in rates]} settle={0.25 if args.check else 3}s poll=1s')
    if not set(RATES) <= available:
        raise RuntimeError(f'Missing frequencies (kHz) {sorted(set(RATES) - available)}')
    if os.geteuid():
        raise RuntimeError('Run with sudo')
    if not args.check and (not MONITOR.is_file() or not all(Path(d).exists() for d in DEVICES)):
        raise RuntimeError('Run with sudo and check monitor and both ttyGPS device paths')
    print('Initial Pi telemetry', sample(), flush=True)
    folder = None
    if not args.check:
        folder = Path(tempfile.mkdtemp(prefix='cpu-rf-', dir=Path.cwd()))
        print(f'Logs in {folder}', flush=True)
    table = ['Medians. C/N0 in dB-Hz, hAcc in m, RF pairs L1/L2, Jam = warning or critical / assessed',
             ' MHz   CPU MHz range  F9P    C/N0   hAcc        Noise         AGC%           CW      Jam']
    clocks = ['Pi telemetry min/median/max, unique get_throttled masks in first-seen order',
              ' MHz    N                ARM MHz               Core MHz           Temp C  Masks']
    for sig in SIGNALS:
        signal.signal(sig, interrupt)
    try:
        for i, rate in enumerate(rates, 1):
            mhz = rate // 1000
            print(f'[{i}/10] {mhz} MHz', flush=True)
            set_limits(rate, rate)
            if args.check:
                time.sleep(0.25)
                print(f'limits={limits()} {sample()}')
                continue
            time.sleep(3)
            log = folder / f'{mhz}.log'
            samples = measure(log)
            clocks.append(clock_row(mhz, samples))
            print(clocks[1], clocks[-1], sep='\n', flush=True)
            policy = [r.policy_mhz for r in samples]
            actual = f'{min(policy):g}-{max(policy):g}'
            if limits() != (rate, rate):
                raise RuntimeError('CPU limits changed during measurement')
            report = log.read_text()
            try:
                rows = [f'{mhz:4} {actual:>15}  {summary(report, d)}' for d in DEVICES]
            except (IndexError, ValueError) as error:
                raise RuntimeError(f'Cannot parse {log}') from error
            table.extend(rows)
            print(*rows, sep='\n', flush=True)
    except (OSError, RuntimeError, ValueError) as error:
        print(f'Sweep failed at {mhz} MHz: {error}', file=sys.stderr)
        raise
    finally:
        for sig in SIGNALS:
            signal.signal(sig, signal.SIG_IGN)
        try:
            for attempt in range(3):
                try:
                    set_limits(*original)
                    break
                except (RuntimeError, OSError) as error:
                    print(f'Restore attempt {attempt + 1}: {error}', file=sys.stderr)
                    if attempt == 2:
                        raise
                    time.sleep(1)
            if read('governor') != governor:
                raise RuntimeError('Governor changed externally during sweep')
            print(f'CPU restored and verified: {original} kHz, {governor}')
        except Exception:
            print(f'WARNING: check CPU settings! Original {original} kHz, {governor}', file=sys.stderr)
            raise
        finally:
            if folder is not None:
                table.extend(["", *clocks])
                print(*table, sep='\n')
                (folder / 'comparison.txt').write_text('\n'.join(table) + '\n')


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        sys.exit('Sweep interrupted')
    except (OSError, RuntimeError, ValueError) as error:
        sys.exit(f'Stopped: {error}')
