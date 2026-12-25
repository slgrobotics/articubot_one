"""
Created by OpenAI GPT-6 (Codex) on 2026-12-25. This code was generated
by AI and likely has not been reviewed by a human.

Verify RTK yaw conversion, rejection rules and Dragger's global EKF inputs.

From the workspace root with install/setup.bash sourced, run

    python3 -m pytest -q src/articubot_one/test/test_dragger_rtk_heading.py

Expect all cases to pass without hardware, including the simulated IMU fallback.
"""

import math
from pathlib import Path
import runpy
from unittest.mock import Mock

from launch import LaunchContext
from nav_msgs.msg import Odometry
import pytest
import yaml
from ublox_ubx_msgs.msg import UBXNavRelPosNED

from articubot_one.dragger_rtk_heading import DraggerRtkHeading, aligned, heading_imu


@pytest.fixture
def sample():
    msg = UBXNavRelPosNED(gnss_fix_ok=True, diff_soln=True, is_moving=True,
                          rel_pos_valid=True, rel_pos_heading_valid=True,
                          acc_heading=100000, itow=200)
    msg.carr_soln.status = 2
    msg.header.stamp.sec = 10
    return msg


@pytest.mark.parametrize('degrees,yaw', [(0, 90), (90, 0), (180, -90), (270, 180), (-45, 135)])
def test_yaw(sample, degrees, yaw):
    sample.rel_pos_heading = degrees * 100000
    out = heading_imu(sample, 3, 1.5)
    q = out.orientation
    assert math.remainder(2 * math.atan2(q.z, q.w) - math.radians(yaw), math.tau) == pytest.approx(0)
    assert out.header.frame_id == 'base_footprint'
    assert out.header.stamp == sample.header.stamp
    assert out.orientation_covariance[8] == pytest.approx(math.radians(1.5)**2)
    assert out.linear_acceleration_covariance[0] == out.angular_velocity_covariance[0] == -1
    sample.acc_heading = 220000
    assert heading_imu(sample, 3, 1.5).orientation_covariance[8] == pytest.approx(math.radians(2.2)**2)


@pytest.mark.parametrize('key,value', [
    ('gnss_fix_ok', False), ('diff_soln', False), ('is_moving', False),
    ('rel_pos_valid', False), ('rel_pos_heading_valid', False),
    ('ref_obs_miss', True), ('ref_pos_miss', True), ('acc_heading', 0),
    ('acc_heading', 300001), ('carrier', 0), ('carrier', 1),
])
def test_rejected(sample, key, value):
    if key == 'carrier':
        sample.carr_soln.status = value
    else:
        setattr(sample, key, value)
    assert heading_imu(sample, 3, 1.5) is None


def test_alignment_wrap(sample):
    sample.rel_pos_heading = 26950000
    odom = Odometry()
    q = odom.pose.pose.orientation
    assert not aligned(heading_imu(sample, 3, 1.5), odom, 2)
    q.z, q.w = math.sin(math.radians(89.75)), math.cos(math.radians(89.75))
    assert aligned(heading_imu(sample, 3, 1.5), odom, 2)


def test_freshness_and_alignment(sample):
    node = Mock()
    node.last_stamp = 0
    node.last_itow = None
    node.odom = None
    node.settings = dict(max_age_sec=.5, max_accuracy_deg=3, sigma_floor_deg=1.5,
                         alignment_tolerance_deg=2)
    node.fresh = lambda stamp, now: DraggerRtkHeading.fresh(node, stamp, now)
    for now in (11, 9, 10, 10):
        node.get_clock.return_value.now.return_value.nanoseconds = now * 10**9
        DraggerRtkHeading.on_heading(node, sample)
    node.heading.publish.assert_called_once()
    node.alignment.publish.assert_not_called()
    node.odom = Odometry()
    node.odom.pose.pose.orientation = node.heading.publish.call_args.args[0].orientation
    node.odom.header.stamp.sec = 10
    node.get_clock.return_value.now.return_value.nanoseconds += 200000000
    sample.header.stamp.nanosec = 200000000
    DraggerRtkHeading.on_heading(node, sample)
    node.heading.publish.assert_called_once()
    sample.itow += 200
    DraggerRtkHeading.on_heading(node, sample)
    node.alignment.publish.assert_called_once()


def test_global_filter(tmp_path):
    robot = Path(__file__).resolve().parents[1] / 'robots/dragger'
    launch = runpy.run_path(str(robot / 'launch/dragger.localizers.launch.py'))
    config = robot / 'config/ekf_navsat_params.yaml'
    rtk = launch['RtkEkfYaml'](source_file=str(config), param_rewrites={}, out_dir=str(tmp_path))
    section = '/**/ekf_filter_node_navsat'
    original = yaml.safe_load(config.read_text())[section]['ros__parameters']
    assert original['imu0_config'][5] and 'imu1' not in original
    result = Path(rtk.perform(LaunchContext()))
    params = yaml.safe_load(result.read_text())[section]['ros__parameters']
    assert params['imu1'] == 'gps/heading'
    assert [i for i, v in enumerate(params['imu1_config']) if v] == [5]
    assert [i for i, v in enumerate(params['imu0_config']) if v] == [11]
    assert params['odom1_config'] == original['odom1_config']
