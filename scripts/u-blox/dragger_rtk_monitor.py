#!/usr/bin/env python3
"""
Created by OpenAI GPT-6 (Codex) on 2026-12-25. This code was generated
by AI and likely has not been reviewed by a human.

Passively monitor Dragger's dual F9P ROS 2 topics at 5 Hz.

Source the workspace and start dragger.gps.launch.py separately. Run
python3 dragger_rtk_monitor.py for 30 minutes with five-minute reports,
or use --seconds 60 --interval 15 for a short test. No USB access needed.
Fixed headings include horizontal separation and signed height in meters,
plus receiver estimates of relative position and baseline accuracy in mm.

Earlier field example (before adding component statistics):

python3 src/articubot_one/scripts/u-blox/dragger_rtk_monitor.py --seconds 60 --interval 15
    Monitoring /gps for 60s, reporting every 15s at 5 Hz

    2026-12-25 12:43:50  interval 0-15  15s  expected=75
    main: received=75 (5.000 Hz) fixed=75/75 (100.00%) gaps=0 longest_step_ms=200
    float=0 satellites=32..32 hAcc_mm(median/max)=14/14
    secondary: received=75 (5.000 Hz) fixed=75/75 (100.00%) gaps=0 longest_step_ms=200
    float=0 satellites=32..32 hAcc_mm(median/max)=14/14
    heading: received=75 (5.000 Hz) fixed=75/75 (100.00%) gaps=0 longest_step_ms=200
    heading_valid=75 missing_ref_pos=0 missing_ref_obs=0 fixed_rate=5.000 Hz
    min/median/max heading_deg=2.253/2.330/2.463 accuracy_deg=0.317/0.318/0.318 baseline_m=1.816/1.818/1.822
    RTCM main: notifications=451 crc_failed=0 used={'1074': 75, '1084': 75, '1094': 75, '1124': 75, '1230': 75, '4072.0': 76}
    RTCM secondary: notifications=74 crc_failed=0 used={'1005': 1, '1077': 15, '1087': 14, '1097': 14, '1127': 14, '1230': 1}

"""

import argparse
from collections import Counter, defaultdict
from datetime import datetime
from functools import partial
from math import hypot
from statistics import median
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from ublox_ubx_msgs.msg import UBXNavPVT, UBXNavRelPosNED, UBXRxmRTCM

HZ = 5
WEEK_MS = 604800000
ROLES = ('main', 'secondary')
HEADING = 'heading'


def positive(value):
    number = int(value)
    if number <= 0:
        raise argparse.ArgumentTypeError('expected a positive number of seconds')
    return number


def spread(values):
    return f'{min(values):.3f}/{median(values):.3f}/{max(values):.3f}'


class Report:
    def __init__(self):
        self.counts = defaultdict(Counter)
        self.samples = defaultdict(list)
        self.used = defaultdict(Counter)

    def navigation(self, stream, msg, step):
        c = self.counts[stream]
        c['received'] += 1
        if step is not None:
            c['longest_ms'] = max(c['longest_ms'], step)
            c['gaps'] += step > 1500 / HZ
        if stream != HEADING:
            c['fixed'] += msg.gnss_fix_ok and msg.diff_soln and msg.carr_soln.status == 2
            c['float'] += msg.carr_soln.status == 1
            self.samples[stream, 'sv'].append(msg.num_sv)
            self.samples[stream, 'h_acc'].append(msg.h_acc)
            return

        c['flag'] += msg.rel_pos_heading_valid
        c['miss_pos'] += msg.ref_pos_miss
        c['miss_obs'] += msg.ref_obs_miss
        if (msg.gnss_fix_ok and msg.is_moving and msg.rel_pos_valid
                and msg.rel_pos_heading_valid and msg.carr_soln.status == 2
                and not msg.ref_pos_miss and not msg.ref_obs_miss):
            c['fixed'] += 1
            self.samples['bearing'].append(msg.rel_pos_heading * 1e-5)
            self.samples['accuracy'].append(msg.acc_heading * 1e-5)
            # RELPOSNED gives centimeters plus signed tenths of a millimeter.
            north = msg.rel_pos_n * .01 + msg.rel_pos_hp_n * .0001
            east = msg.rel_pos_e * .01 + msg.rel_pos_hp_e * .0001
            down = msg.rel_pos_d * .01 + msg.rel_pos_hp_d * .0001
            self.samples['horizontal_m'].append(hypot(north, east))
            self.samples['vertical_m'].append(-down)  # Main above secondary is positive.
            self.samples['baseline'].append(msg.rel_pos_length * .01 + msg.rel_pos_hp_length * .0001)
            self.samples['acc_n_mm'].append(msg.acc_n * .1)
            self.samples['acc_e_mm'].append(msg.acc_e * .1)
            self.samples['acc_d_mm'].append(msg.acc_d * .1)
            self.samples['acc_length_mm'].append(msg.acc_length * .1)

    def rtcm(self, role, msg):
        c = self.counts[role]
        c['rtcm'] += 1
        c['crc'] += msg.crc_failed
        if not msg.crc_failed and msg.msg_used == 2:
            key = f'4072.{msg.sub_type}' if msg.msg_type == 4072 else str(msg.msg_type)
            self.used[role][key] += 1

    def show(self, label, seconds):
        expected = max(1, round(seconds * HZ))
        print(f'\n{datetime.now():%F %T}  {label}  {seconds:g}s  expected={expected}')
        for stream in (*ROLES, HEADING):
            c = self.counts[stream]
            n = c['received']
            print(f"{stream}: received={n} ({n / seconds:.3f} Hz) "
                  f"fixed={c['fixed']}/{expected} ({100 * c['fixed'] / expected:.2f}%) "
                  f"gaps={c['gaps']} longest_step_ms={c['longest_ms']}")
            if not n:
                print('  NO DATA')
            elif stream != HEADING:
                sv = self.samples[stream, 'sv']
                acc = self.samples[stream, 'h_acc']
                print(f"  float={c['float']} satellites={min(sv)}..{max(sv)} "
                      f"hAcc_mm(median/max)={median(acc):g}/{max(acc)}")
            else:
                print(f"  heading_valid={c['flag']} missing_ref_pos={c['miss_pos']} "
                      f"missing_ref_obs={c['miss_obs']} fixed_rate={c['fixed'] / seconds:.3f} Hz")
                if c['fixed']:
                    # Unwrap around the first fixed heading for stationary tests near north.
                    angles = self.samples['bearing']
                    ref = angles[0] % 360
                    bearings = [ref + (a - ref + 180) % 360 - 180 for a in angles]
                    print(f"  min/median/max heading_deg={spread(bearings)} "
                          f"accuracy_deg={spread(self.samples['accuracy'])} "
                          f"baseline_m={spread(self.samples['baseline'])}")
                    for fields in (('horizontal_m', 'vertical_m'),
                                   ('acc_n_mm', 'acc_e_mm', 'acc_d_mm', 'acc_length_mm')):
                        print('  min/median/max', *(f'{key}={spread(self.samples[key])}'
                                                   for key in fields))
        for role in ROLES:
            c = self.counts[role]
            print(f"RTCM {role}: notifications={c['rtcm']} crc_failed={c['crc']} "
                  f"used={dict(sorted(self.used[role].items()))}", flush=True)


def monitor(node, args):
    total = Report()
    window = Report()
    last = {}

    def navigation(stream, msg):
        previous = last.get(stream)
        step = None if previous is None else (msg.itow - previous) % WEEK_MS
        if step is not None and (step == 0 or step > WEEK_MS // 2):
            return  # duplicate or out-of-order epoch
        last[stream] = msg.itow
        for report in (window, total):
            report.navigation(stream, msg, step)

    def rtcm(role, msg):
        for report in (window, total):
            report.rtcm(role, msg)

    root = '/' + args.gps_ns.strip('/')
    for role in ROLES:
        node.create_subscription(UBXNavPVT, f'{root}/{role}/ubx_nav_pvt',
                                 partial(navigation, role), qos_profile_sensor_data)
        node.create_subscription(UBXRxmRTCM, f'{root}/{role}/ubx_rxm_rtcm',
                                 partial(rtcm, role), qos_profile_sensor_data)
    node.create_subscription(UBXNavRelPosNED, f'{root}/main/ubx_nav_rel_pos_ned',
                             partial(navigation, HEADING), qos_profile_sensor_data)
    print(f'Monitoring {root} for {args.seconds}s, reporting every {args.interval}s at {HZ} Hz',
          flush=True)
    start = time.monotonic()
    elapsed = 0
    try:
        while elapsed < args.seconds:
            end = min(elapsed + args.interval, args.seconds)
            while (remaining := start + end - time.monotonic()) > 0:
                rclpy.spin_once(node, timeout_sec=min(.25, remaining))
            window.show(f'interval {elapsed}-{end}', end - elapsed)
            window = Report()
            elapsed = end
    except (KeyboardInterrupt, ExternalShutdownException):
        elapsed = time.monotonic() - start
    if elapsed > 0:
        total.show('total', elapsed)
    return 0 if len(last) == 3 else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=positive, default=1800, help='total duration (default 1800)')
    parser.add_argument('--interval', type=positive, default=300, help='report period (default 300)')
    parser.add_argument('--gps-ns', default='/gps', help='GPS topic prefix (default /gps)')
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node('dragger_rtk_monitor')
    try:
        return monitor(node, args)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
